# TonyPi Joint Mapping

本项目的 MuJoCo 简化模型固定使用 18 DOF 结构，目标不是高精度数字孪生，而是保证动作文件、关节命名、位置控制接口和后续实机迁移流程清晰一致。

## 1. 坐标与命名约定

- 坐标系采用 MuJoCo 常用约定：`X` 前进，`Y` 机器人左侧，`Z` 向上。
- `left` / `right` 一律以机器人自身视角命名，不以观察者正面视角命名。
- 动作文件使用关节名称，不直接使用舵机编号。
- 执行器名称统一使用 `joint_name + "_servo"` 自动生成。

## 2. 18 DOF 关节顺序

1. `head_yaw`
2. `head_pitch`
3. `left_shoulder_pitch`
4. `left_shoulder_roll`
5. `left_elbow_pitch`
6. `right_shoulder_pitch`
7. `right_shoulder_roll`
8. `right_elbow_pitch`
9. `left_hip_roll`
10. `left_hip_pitch`
11. `left_knee_pitch`
12. `left_ankle_pitch`
13. `left_ankle_roll`
14. `right_hip_roll`
15. `right_hip_pitch`
16. `right_knee_pitch`
17. `right_ankle_pitch`
18. `right_ankle_roll`

这个顺序在以下位置保持一致：

- `scripts/tonypi_sim.py`
- `motions/*.json`
- `docs/joint_mapping.json`

## 3. 第一版站姿基线

当前默认站姿按轻微屈膝设置：

- `head_yaw = 0`
- `head_pitch = 0`
- `left_shoulder_pitch = 0`
- `right_shoulder_pitch = 0`
- `left_shoulder_roll = -12`
- `right_shoulder_roll = 12`
- `left_elbow_pitch = -20`
- `right_elbow_pitch = -20`
- `left_hip_roll = 0`
- `right_hip_roll = 0`
- `left_hip_pitch = 8`
- `right_hip_pitch = 8`
- `left_knee_pitch = -20`
- `right_knee_pitch = -20`
- `left_ankle_pitch = 10`
- `right_ankle_pitch = 10`
- `left_ankle_roll = 0`
- `right_ankle_roll = 0`

## 4. 关节到实机舵机的第一版映射

机器人的实机编号目前不是只看截图推断了，还参考了官方 `ActionGroupControl.py` 的回放逻辑：动作组数据库中的 `Servo1..Servo18` 会被直接发送到总线舵机 `ID 1..18`。机器可读版本在 [joint_mapping.json](/D:/TonyPi_MuJoCo/docs/joint_mapping.json:1)。

当前策略：

- 先固定仿真关节命名和动作文件格式。
- 再通过 `joint_mapping.json` 修正实机 `servo_id`、站立参考位和方向。
- 后续如果你提供实机动作组文件，可以直接把该文件里的舵机编号反查到对应关节。

补充说明：

- `official_stand_pulse_by_servo_id` 来自官方 `stand.d6a` 第一帧。
- 当前导出脚本已经优先使用这个官方站立位，而不是对所有舵机一律假设 `500` 为参考姿态。

## 5. 动作文件格式

动作文件使用 JSON，单位默认是度，示例见 [stand.json](/D:/TonyPi_MuJoCo/motions/stand.json:1)。

最小格式：

```json
{
  "name": "stand",
  "units": "degree",
  "frames": [
    {
      "time": 0.0,
      "joints": {
        "left_hip_pitch": 8.0,
        "left_knee_pitch": -20.0,
        "left_ankle_pitch": 10.0
      }
    }
  ]
}
```

说明：

- `time` 单位是秒。
- `joints` 使用关节名称，不直接使用舵机名称。
- 如果某一帧缺少某些关节，加载器会沿用上一帧的值。
- 播放时会自动做线性插值。

## 6. 官方动作导入与实机导出

当前已经支持两条链路：

1. `import_official_action.py`：把官方 `.d6a` 动作组转成 MuJoCo `motions/*.json`
2. `export_servo_angles.py`：把 MuJoCo 动作重新导出为 TonyPi 舵机值

动作迁移到 TonyPi 实机时，建议按下面顺序做：

1. 用 `import_official_action.py` 导入官方动作组。
2. 用 `play_motion.py` 在 MuJoCo 中验证动作。
3. 用 `export_servo_angles.py` 把动作导出成舵机编号和值。
4. 用 `joint_mapping.json` 修正 `servo_id`、参考位和方向。
5. 用单关节扫描动作确认每个关节方向是否正确。
6. 再批量播放完整动作组。

## 7. 当前状态

- 18 DOF 名称与层级已经固定。
- 动作播放接口已经支持 `motions/*.json`。
- `joint_mapping.json` 仍然是第一版，需要实机动作组或控制面板数据再做修正。
