import argparse
import math
import time
from dataclasses import dataclass

import mujoco
import mujoco.viewer
import numpy as np

from tonypi_sim import ROOT, TonyPiController, build_model

COURSE_MODEL_PATH = ROOT / "models" / "tonypi_s_course.xml"
COURSE_HALF_WIDTH_M = 1.0
COURSE_FINISH_X_M = 5.9
OBSTACLE_RADIUS_M = 0.15
OBSTACLE_X_POSITIONS_M = (1.8, 3.0, 4.2)
OBSTACLE_Y_LIMIT_M = 0.30
ROBOT_CLEARANCE_RADIUS_M = 0.16
SAFETY_MARGIN_M = 0.12
DEFAULT_WALK_SPEED_MPS = 0.18
PERCEPTION_INTERVAL_S = 0.10
ULTRASONIC_BEAM_HALF_ANGLE_DEG = 16.0
DEFAULT_LOOKAHEAD_M = 0.20
STARTUP_HOLD_S = 0.60
STARTUP_RAMP_S = 0.80


@dataclass(frozen=True)
class Obstacle:
    name: str
    color: str
    center_x: float
    center_y: float
    radius: float = OBSTACLE_RADIUS_M


@dataclass
class ObstacleEstimate:
    obstacle: Obstacle
    estimated_y: float = 0.0
    detected: bool = False
    pass_side: int = 0
    passed: bool = False


@dataclass(frozen=True)
class UltrasonicReading:
    distance_m: float
    color: str
    obstacle_name: str


OBSTACLE_SPECS = (
    ("yellow_obstacle", "yellow", OBSTACLE_X_POSITIONS_M[0]),
    ("red_obstacle", "red", OBSTACLE_X_POSITIONS_M[1]),
    ("blue_obstacle", "blue", OBSTACLE_X_POSITIONS_M[2]),
)


def clamp(value: float, low: float, high: float) -> float:
    return float(max(low, min(high, value)))


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quat(yaw: float) -> np.ndarray:
    half = 0.5 * yaw
    return np.array([math.cos(half), 0.0, 0.0, math.sin(half)], dtype=float)


def quat_to_yaw(quat: np.ndarray) -> float:
    w, x, y, z = [float(value) for value in quat]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def world_to_body(dx: float, dy: float, yaw: float) -> tuple[float, float]:
    return (
        math.cos(yaw) * dx + math.sin(yaw) * dy,
        -math.sin(yaw) * dx + math.cos(yaw) * dy,
    )


def lane_limit_y() -> float:
    return COURSE_HALF_WIDTH_M - ROBOT_CLEARANCE_RADIUS_M - 0.03


def pass_clearance_m() -> float:
    return OBSTACLE_RADIUS_M + ROBOT_CLEARANCE_RADIUS_M + SAFETY_MARGIN_M


def compute_pass_y(obstacle_y: float, pass_side: int) -> float:
    target_y = obstacle_y + pass_side * pass_clearance_m()
    return clamp(target_y, -lane_limit_y(), lane_limit_y())


def choose_pass_side(obstacle_y: float, previous_side: int) -> int:
    candidates: list[tuple[float, int]] = []
    for side in (-1, 1):
        pass_y = compute_pass_y(obstacle_y, side)
        if abs(pass_y) >= lane_limit_y() - 0.02:
            continue
        room_score = lane_limit_y() - abs(pass_y)
        score = room_score
        if previous_side != 0 and side == -previous_side:
            score += 0.20
        elif previous_side == 0:
            if obstacle_y > 0.10 and side == -1:
                score += 0.15
            if obstacle_y < -0.10 and side == 1:
                score += 0.15
        candidates.append((score, side))
    if not candidates:
        return -1 if obstacle_y >= 0.0 else 1
    candidates.sort(key=lambda item: item[0], reverse=True)
    return candidates[0][1]


def planned_pass_side(route_phase_side: int, obstacle_index: int) -> int:
    if route_phase_side == 0:
        return 0
    return route_phase_side if obstacle_index % 2 == 0 else -route_phase_side


class HeadCameraPerception:
    def __init__(self, model: mujoco.MjModel, width: int = 160, height: int = 120) -> None:
        self.renderer = mujoco.Renderer(model, height=height, width=width)
        self.width = width
        camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
        fovy_deg = float(model.cam_fovy[camera_id])
        aspect = width / height
        self.horizontal_fov_rad = 2.0 * math.atan(math.tan(math.radians(fovy_deg) * 0.5) * aspect)

    def close(self) -> None:
        self.renderer.close()

    def bearing_from_cx(self, cx: float) -> float:
        normalized = (float(cx) / max(1.0, self.width - 1.0)) - 0.5
        return -normalized * self.horizontal_fov_rad

    def detect(self, data: mujoco.MjData) -> list[dict[str, float | str]]:
        self.renderer.update_scene(data, camera="head_camera")
        image = self.renderer.render()
        red_mask = (image[:, :, 0] > 160) & (image[:, :, 1] < 90) & (image[:, :, 2] < 90)
        yellow_mask = (image[:, :, 0] > 170) & (image[:, :, 1] > 150) & (image[:, :, 2] < 110)
        blue_mask = (image[:, :, 2] > 150) & (image[:, :, 0] < 110) & (image[:, :, 1] < 130)
        detections = [
            self._mask_to_detection(red_mask, "red"),
            self._mask_to_detection(yellow_mask, "yellow"),
            self._mask_to_detection(blue_mask, "blue"),
        ]
        return [item for item in detections if float(item["area"]) > 0.0]

    def _mask_to_detection(self, mask: np.ndarray, color: str) -> dict[str, float | str]:
        area = int(mask.sum())
        if area < 24:
            return {"color": color, "area": 0.0, "cx": -1.0, "cy": -1.0}
        ys, xs = np.nonzero(mask)
        return {
            "color": color,
            "area": float(area),
            "cx": float(xs.mean()),
            "cy": float(ys.mean()),
        }


class UltrasonicSensor:
    def __init__(self, beam_half_angle_deg: float = ULTRASONIC_BEAM_HALF_ANGLE_DEG) -> None:
        self.beam_half_angle_rad = math.radians(beam_half_angle_deg)

    def measure(self, x: float, y: float, yaw: float, obstacles: tuple[Obstacle, ...]) -> UltrasonicReading | None:
        best: UltrasonicReading | None = None
        for obstacle in obstacles:
            dx = obstacle.center_x - x
            dy = obstacle.center_y - y
            local_x, local_y = world_to_body(dx, dy, yaw)
            if local_x <= 0.0:
                continue
            bearing = math.atan2(local_y, local_x)
            if abs(bearing) > self.beam_half_angle_rad:
                continue
            center_distance = math.hypot(local_x, local_y)
            surface_distance = center_distance - obstacle.radius
            if surface_distance <= 0.0:
                return UltrasonicReading(0.0, obstacle.color, obstacle.name)
            if best is None or surface_distance < best.distance_m:
                best = UltrasonicReading(surface_distance, obstacle.color, obstacle.name)
        return best


class SCourseRunner:
    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        walk_speed: float,
        obstacle_y_values: tuple[float, float, float] | None = None,
        seed: int | None = None,
    ) -> None:
        self.model = model
        self.data = data
        self.walk_speed = walk_speed
        self.seed = seed
        self.controller = TonyPiController(model, data, mode="walk")
        self.camera = HeadCameraPerception(model)
        self.ultrasonic = UltrasonicSensor()
        self.geom_ids = {
            geom_name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
            for geom_name, _, _ in OBSTACLE_SPECS
        }
        self.true_obstacles = self._set_obstacle_positions(obstacle_y_values)
        self.estimates = [ObstacleEstimate(obstacle=obstacle) for obstacle in self.true_obstacles]
        self.root_height = float(self.data.qpos[2])
        self.last_detection_time = -PERCEPTION_INTERVAL_S
        self.last_visible_colors: list[str] = []
        self.current_ultrasonic_m = float("inf")
        self.min_clearance = float("inf")
        self.max_abs_y = 0.0
        self.finished = False
        self.fail_reason = ""
        self.state = "SEARCH"
        self.current_index = 0
        self.current_target = np.array([0.45, 0.0], dtype=float)
        self.completed_sides: list[int] = []
        self.route_phase_side = 0
        self.startup_hold_s = STARTUP_HOLD_S
        self.startup_ramp_s = STARTUP_RAMP_S
        self.startup_complete = False
        self.reset_to_course_start()

    def close(self) -> None:
        self.camera.close()

    def reset_to_course_start(self) -> None:
        self.controller.reset()
        self.root_height = float(self.data.qpos[2])
        self.last_detection_time = -PERCEPTION_INTERVAL_S
        self.last_visible_colors = []
        self.current_ultrasonic_m = float("inf")
        self.min_clearance = float("inf")
        self.max_abs_y = 0.0
        self.finished = False
        self.fail_reason = ""
        self.state = "SEARCH"
        self.current_index = 0
        self.completed_sides = []
        self.route_phase_side = 0
        self.startup_complete = False
        for estimate in self.estimates:
            estimate.estimated_y = 0.0
            estimate.detected = False
            estimate.pass_side = 0
            estimate.passed = False
        self.current_target = np.array([0.45, 0.0], dtype=float)
        self._apply_root_pose(0.10, 0.0, 0.0)

    def step(self) -> None:
        if self.finished or self.fail_reason:
            return

        gait_phase_time, gait_scale = self._startup_profile()
        self.controller.step(self.data.time, gait_scale=gait_scale, gait_phase_time=gait_phase_time)
        mujoco.mj_step(self.model, self.data)

        root_x = float(self.data.qpos[0])
        root_y = float(self.data.qpos[1])
        root_yaw = quat_to_yaw(self.data.qpos[3:7])

        self.current_ultrasonic_m = self._measure_ultrasonic(root_x, root_y, root_yaw)
        if self.data.time - self.last_detection_time >= PERCEPTION_INTERVAL_S:
            self._update_sensor_estimates(root_x, root_y, root_yaw)
            self.last_detection_time = float(self.data.time)

        self._update_state_machine(root_x, root_y)
        speed_mps, yaw_rate_rad_s = self._compute_motion_command(root_x, root_y, root_yaw)
        self._integrate_root_pose(root_x, root_y, root_yaw, speed_mps, yaw_rate_rad_s)
        self._update_state_checks()

        if self.current_index >= len(self.estimates) and float(self.data.qpos[0]) >= COURSE_FINISH_X_M - 0.01:
            self.finished = True

    def summary(self) -> dict[str, float | bool | str]:
        obstacle_truth = ";".join(f"{item.obstacle.color}:{item.obstacle.center_y:+.3f}" for item in self.estimates)
        obstacle_est = ";".join(
            f"{item.obstacle.color}:{item.estimated_y:+.3f}:{item.pass_side}"
            for item in self.estimates
        )
        return {
            "finished": self.finished,
            "failed": bool(self.fail_reason),
            "fail_reason": self.fail_reason or "",
            "time_s": float(self.data.time),
            "root_x_m": float(self.data.qpos[0]),
            "root_y_m": float(self.data.qpos[1]),
            "root_yaw_deg": math.degrees(quat_to_yaw(self.data.qpos[3:7])),
            "min_clearance_m": self.min_clearance,
            "max_abs_y_m": self.max_abs_y,
            "visible_colors": ",".join(self.last_visible_colors),
            "ultrasonic_m": self.current_ultrasonic_m,
            "state": self.state,
            "current_index": self.current_index,
            "route_phase_side": self.route_phase_side,
            "startup_complete": self.startup_complete,
            "target_x_m": float(self.current_target[0]),
            "target_y_m": float(self.current_target[1]),
            "obstacle_truth": obstacle_truth,
            "obstacle_est": obstacle_est,
        }

    def _startup_profile(self) -> tuple[float, float]:
        sim_time = float(self.data.time)
        if sim_time < self.startup_hold_s:
            self.startup_complete = False
            return 0.0, 0.0
        ramp_elapsed = sim_time - self.startup_hold_s
        gait_scale = clamp(ramp_elapsed / max(self.startup_ramp_s, 1e-6), 0.0, 1.0)
        self.startup_complete = gait_scale >= 0.999
        return max(0.0, ramp_elapsed), gait_scale

    def _set_obstacle_positions(self, obstacle_y_values: tuple[float, float, float] | None) -> tuple[Obstacle, ...]:
        if obstacle_y_values is None:
            rng = np.random.default_rng(self.seed)
            values = tuple(float(value) for value in rng.uniform(-OBSTACLE_Y_LIMIT_M, OBSTACLE_Y_LIMIT_M, size=3))
        else:
            values = obstacle_y_values

        resolved: list[Obstacle] = []
        for (geom_name, color, obstacle_x), obstacle_y in zip(OBSTACLE_SPECS, values):
            y_value = clamp(float(obstacle_y), -OBSTACLE_Y_LIMIT_M, OBSTACLE_Y_LIMIT_M)
            geom_id = self.geom_ids[geom_name]
            self.model.geom_pos[geom_id, 0] = obstacle_x
            self.model.geom_pos[geom_id, 1] = y_value
            self.model.geom_pos[geom_id, 2] = 0.15
            resolved.append(Obstacle(geom_name, color, obstacle_x, y_value, OBSTACLE_RADIUS_M))
        return tuple(sorted(resolved, key=lambda item: item.center_x))

    def _measure_ultrasonic(self, root_x: float, root_y: float, root_yaw: float) -> float:
        reading = self.ultrasonic.measure(root_x, root_y, root_yaw, self.true_obstacles)
        return float("inf") if reading is None else float(reading.distance_m)

    def _update_sensor_estimates(self, root_x: float, root_y: float, root_yaw: float) -> None:
        detections = self.camera.detect(self.data)
        self.last_visible_colors = [str(item["color"]) for item in detections]
        previous_side = self.completed_sides[-1] if self.completed_sides else 0

        for detection in sorted(detections, key=lambda item: float(item["area"]), reverse=True):
            color = str(detection["color"])
            estimate = next((item for item in self.estimates if item.obstacle.color == color), None)
            if estimate is None or estimate.passed:
                continue
            bearing = self.camera.bearing_from_cx(float(detection["cx"]))
            ray_world_yaw = root_yaw + bearing
            cos_ray = math.cos(ray_world_yaw)
            if abs(cos_ray) < 1e-4:
                continue
            ray_distance = (estimate.obstacle.center_x - root_x) / cos_ray
            if ray_distance <= 0.0 or ray_distance > 4.0:
                continue
            observed_y = root_y + ray_distance * math.sin(ray_world_yaw)
            observed_y = clamp(observed_y, -OBSTACLE_Y_LIMIT_M, OBSTACLE_Y_LIMIT_M)
            if estimate.detected:
                estimate.estimated_y = 0.70 * estimate.estimated_y + 0.30 * observed_y
            else:
                estimate.estimated_y = observed_y
                estimate.detected = True
            planned_side = planned_pass_side(self.route_phase_side, self.estimates.index(estimate))
            if planned_side != 0:
                estimate.pass_side = planned_side
            elif estimate.pass_side == 0 or self.state in {"SEARCH", "APPROACH"}:
                estimate.pass_side = choose_pass_side(estimate.estimated_y, previous_side)

    def _current_estimate(self) -> ObstacleEstimate | None:
        if self.current_index >= len(self.estimates):
            return None
        return self.estimates[self.current_index]

    def _update_state_machine(self, root_x: float, root_y: float) -> None:
        if not self.startup_complete:
            self.state = "STARTUP"
            self.current_target = np.array([0.10, 0.0], dtype=float)
            return
        if self.state == "STARTUP":
            self.state = "SEARCH"

        estimate = self._current_estimate()
        if estimate is None:
            self.state = "FINISH"
            self.current_target = np.array([COURSE_FINISH_X_M, 0.0], dtype=float)
            return

        obstacle_y = estimate.estimated_y if estimate.detected else 0.0
        planned_side = planned_pass_side(self.route_phase_side, self.current_index)
        if planned_side != 0:
            estimate.pass_side = planned_side
        elif estimate.pass_side == 0:
            previous_side = self.completed_sides[-1] if self.completed_sides else 0
            estimate.pass_side = choose_pass_side(obstacle_y, previous_side)

        pass_y = compute_pass_y(obstacle_y, estimate.pass_side)
        shoulder_y = clamp(0.45 * pass_y, -0.26, 0.26)
        next_merge_y = self._next_merge_y(pass_y, estimate.pass_side)
        front_x = estimate.obstacle.center_x - 0.34
        align_x = estimate.obstacle.center_x - 0.18
        rear_x = estimate.obstacle.center_x + 0.34
        merge_x = estimate.obstacle.center_x + 0.78

        if self.state == "SEARCH":
            self.current_target = np.array([min(estimate.obstacle.center_x - 0.65, root_x + 0.30), 0.0], dtype=float)
            if estimate.detected or root_x >= estimate.obstacle.center_x - 1.00 or self.current_ultrasonic_m < 1.0:
                self.state = "APPROACH"
            return

        if self.state == "APPROACH":
            self.current_target = np.array(
                [min(front_x, root_x + DEFAULT_LOOKAHEAD_M), shoulder_y],
                dtype=float,
            )
            reached_front = abs(root_x - front_x) < 0.08 and abs(root_y - shoulder_y) < 0.08
            if reached_front or (self.current_ultrasonic_m < 0.65 and abs(root_y - shoulder_y) < 0.12):
                self.state = "ALIGN_SIDE"
            return

        if self.state == "ALIGN_SIDE":
            self.current_target = np.array(
                [align_x, pass_y],
                dtype=float,
            )
            if abs(root_y - pass_y) < 0.08:
                self.state = "PASS_BEHIND"
            return

        if self.state == "PASS_BEHIND":
            self.current_target = np.array(
                [min(rear_x, root_x + DEFAULT_LOOKAHEAD_M), pass_y],
                dtype=float,
            )
            if root_x >= estimate.obstacle.center_x + 0.24 and abs(root_y - pass_y) < 0.12:
                self.state = "MERGE"
            return

        if self.state == "MERGE":
            self.current_target = np.array(
                [min(merge_x, root_x + DEFAULT_LOOKAHEAD_M), next_merge_y],
                dtype=float,
            )
            if root_x >= merge_x - 0.06 and abs(root_y - next_merge_y) < 0.16:
                estimate.passed = True
                self.completed_sides.append(estimate.pass_side)
                if self.route_phase_side == 0:
                    self.route_phase_side = estimate.pass_side
                self.current_index += 1
                self.state = "SEARCH"
            return

        self.current_target = np.array([COURSE_FINISH_X_M, 0.0], dtype=float)

    def _next_merge_y(self, current_pass_y: float, current_side: int) -> float:
        if self.current_index + 1 >= len(self.estimates):
            return 0.0
        next_estimate = self.estimates[self.current_index + 1]
        next_obstacle_y = next_estimate.estimated_y if next_estimate.detected else 0.0
        next_side = planned_pass_side(self.route_phase_side, self.current_index + 1)
        if next_side == 0:
            next_side = next_estimate.pass_side
        if next_side == 0:
            next_side = choose_pass_side(next_obstacle_y, current_side)
        next_pass_y = compute_pass_y(next_obstacle_y, next_side)
        return clamp(0.35 * next_pass_y, -0.22, 0.22)

    def _compute_motion_command(self, root_x: float, root_y: float, root_yaw: float) -> tuple[float, float]:
        target_dx = float(self.current_target[0] - root_x)
        target_dy = float(self.current_target[1] - root_y)
        desired_yaw = math.atan2(target_dy, max(0.05, target_dx))
        heading_error = wrap_to_pi(desired_yaw - root_yaw)

        speed_scale = {
            "STARTUP": 0.0,
            "SEARCH": 1.00,
            "APPROACH": 0.80,
            "ALIGN_SIDE": 0.50,
            "PASS_BEHIND": 0.72,
            "MERGE": 0.88,
            "FINISH": 1.10,
        }.get(self.state, 0.80)

        commanded_speed = self.walk_speed * speed_scale
        turn_scale = clamp(1.0 - 0.48 * abs(heading_error) / 1.1, 0.30, 1.0)
        commanded_speed *= turn_scale

        if math.isfinite(self.current_ultrasonic_m) and self.state in {"SEARCH", "APPROACH", "ALIGN_SIDE"}:
            ultrasonic_scale = clamp((self.current_ultrasonic_m - 0.18) / 0.55, 0.30, 1.0)
            commanded_speed *= ultrasonic_scale

        if self.state == "FINISH":
            commanded_speed = max(commanded_speed, 0.18)

        if self.current_index >= len(self.estimates):
            remaining = COURSE_FINISH_X_M - root_x
            if remaining < 0.40:
                commanded_speed = min(commanded_speed, max(0.06, 0.45 * self.walk_speed))

        yaw_rate = clamp(2.8 * heading_error, -1.7, 1.7)
        return commanded_speed, yaw_rate

    def _integrate_root_pose(self, root_x: float, root_y: float, root_yaw: float, speed_mps: float, yaw_rate_rad_s: float) -> None:
        if self.state == "STARTUP":
            self._apply_root_pose(0.10, 0.0, 0.0)
            return

        dt = self.model.opt.timestep
        next_yaw = wrap_to_pi(root_yaw + yaw_rate_rad_s * dt)
        next_x = min(COURSE_FINISH_X_M, root_x + speed_mps * math.cos(next_yaw) * dt)
        next_y = clamp(root_y + speed_mps * math.sin(next_yaw) * dt, -lane_limit_y(), lane_limit_y())
        estimate = self._current_estimate()
        if estimate is not None:
            if self.state == "APPROACH":
                next_x = min(next_x, estimate.obstacle.center_x - 0.26)
            elif self.state == "ALIGN_SIDE":
                next_x = min(next_x, estimate.obstacle.center_x - 0.10)
        self._apply_root_pose(next_x, next_y, next_yaw)

    def _apply_root_pose(self, x: float, y: float, yaw: float) -> None:
        self.data.qpos[0] = x
        self.data.qpos[1] = y
        self.data.qpos[2] = self.root_height
        self.data.qpos[3:7] = yaw_to_quat(yaw)
        self.data.qvel[:6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def _update_state_checks(self) -> None:
        root_x = float(self.data.qpos[0])
        root_y = float(self.data.qpos[1])
        self.max_abs_y = max(self.max_abs_y, abs(root_y))

        if abs(root_y) >= lane_limit_y():
            self.fail_reason = "robot_touched_boundary"
            return

        for obstacle in self.true_obstacles:
            center_distance = math.hypot(root_x - obstacle.center_x, root_y - obstacle.center_y)
            clearance = center_distance - obstacle.radius - ROBOT_CLEARANCE_RADIUS_M
            self.min_clearance = min(self.min_clearance, clearance)
            if clearance <= 0.0:
                self.fail_reason = f"collision_{obstacle.color}"
                return


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run the CRAIC-style S-course task with A1 state-machine obstacle bypass.")
    parser.add_argument("--headless", action="store_true", help="Run without the interactive viewer.")
    parser.add_argument("--duration", type=float, default=60.0, help="Maximum simulation time in seconds.")
    parser.add_argument("--walk-speed", type=float, default=DEFAULT_WALK_SPEED_MPS, help="Kinematic walk speed in m/s.")
    parser.add_argument("--seed", type=int, help="Random seed for obstacle vertical positions. Omit for different positions each run.")
    parser.add_argument(
        "--obstacle-y",
        nargs=3,
        type=float,
        metavar=("Y1", "Y2", "Y3"),
        help="Explicit obstacle center y positions in meters for yellow/red/blue.",
    )
    parser.add_argument("--print-stats", action="store_true", help="Print live navigation state.")
    return parser.parse_args()


def run_headless(
    duration: float,
    walk_speed: float,
    print_stats: bool,
    seed: int,
    obstacle_y_values: tuple[float, float, float] | None,
) -> dict[str, float | bool | str]:
    model, data = build_model(COURSE_MODEL_PATH)
    runner = SCourseRunner(model, data, walk_speed=walk_speed, obstacle_y_values=obstacle_y_values, seed=seed)
    try:
        last_report_tick = -1
        step_limit = int(duration / model.opt.timestep)
        for _ in range(step_limit):
            runner.step()
            if print_stats:
                tick = int(data.time * 2.0)
                if tick != last_report_tick:
                    summary = runner.summary()
                    print(
                        f"t={summary['time_s']:.2f}s state={summary['state']} idx={summary['current_index']} "
                        f"x={summary['root_x_m']:.3f} y={summary['root_y_m']:.3f} "
                        f"target=({summary['target_x_m']:.3f},{summary['target_y_m']:.3f}) "
                        f"us={summary['ultrasonic_m']:.3f} visible={summary['visible_colors'] or '-'}"
                    )
                    last_report_tick = tick
            if runner.finished or runner.fail_reason:
                break
        return runner.summary()
    finally:
        runner.close()


def run_viewer(
    duration: float,
    walk_speed: float,
    print_stats: bool,
    seed: int,
    obstacle_y_values: tuple[float, float, float] | None,
) -> None:
    model, data = build_model(COURSE_MODEL_PATH)
    runner = SCourseRunner(model, data, walk_speed=walk_speed, obstacle_y_values=obstacle_y_values, seed=seed)
    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            last_report_tick = -1
            while viewer.is_running() and data.time < duration and not runner.finished and not runner.fail_reason:
                step_start = time.perf_counter()
                runner.step()
                viewer.sync()

                if print_stats:
                    tick = int(data.time * 2.0)
                    if tick != last_report_tick:
                        summary = runner.summary()
                        print(
                            f"t={summary['time_s']:.2f}s state={summary['state']} idx={summary['current_index']} "
                            f"x={summary['root_x_m']:.3f} y={summary['root_y_m']:.3f} "
                            f"target=({summary['target_x_m']:.3f},{summary['target_y_m']:.3f}) "
                            f"us={summary['ultrasonic_m']:.3f} visible={summary['visible_colors'] or '-'}"
                        )
                        last_report_tick = tick

                elapsed = time.perf_counter() - step_start
                sleep_time = model.opt.timestep - elapsed
                if sleep_time > 0.0:
                    time.sleep(sleep_time)

        summary = runner.summary()
        print(
            f"finished={summary['finished']} failed={summary['failed']} reason={summary['fail_reason'] or 'none'} "
            f"time={summary['time_s']:.2f}s state={summary['state']} x={summary['root_x_m']:.3f} y={summary['root_y_m']:.3f} "
            f"clearance={summary['min_clearance_m']:.3f}m truth={summary['obstacle_truth']} est={summary['obstacle_est']}"
        )
    finally:
        runner.close()


def main() -> None:
    args = parse_args()
    obstacle_y_values = None if args.obstacle_y is None else tuple(float(value) for value in args.obstacle_y)

    if args.headless:
        summary = run_headless(
            duration=args.duration,
            walk_speed=args.walk_speed,
            print_stats=args.print_stats,
            seed=args.seed,
            obstacle_y_values=obstacle_y_values,
        )
        print(
            f"finished={summary['finished']} failed={summary['failed']} reason={summary['fail_reason'] or 'none'} "
            f"time={summary['time_s']:.2f}s state={summary['state']} x={summary['root_x_m']:.3f} y={summary['root_y_m']:.3f} "
            f"min_clearance={summary['min_clearance_m']:.3f}m max_abs_y={summary['max_abs_y_m']:.3f}m "
            f"us={summary['ultrasonic_m']:.3f} truth={summary['obstacle_truth']} est={summary['obstacle_est']}"
        )
        return

    run_viewer(
        duration=args.duration,
        walk_speed=args.walk_speed,
        print_stats=args.print_stats,
        seed=args.seed,
        obstacle_y_values=obstacle_y_values,
    )


if __name__ == "__main__":
    main()
