# TonyPi Modeling Notes

## Scope

这个项目面向 TonyPi 比赛动作仿真和动作序列验证，不追求高精度数字孪生。第一版优先保证以下内容稳定：

- 18 DOF 结构明确
- 关节命名固定
- 位置舵机控制接口统一
- 关节范围和动作文件格式可维护
- 动作可以在 MuJoCo 中播放
- 后续可以通过 `joint_mapping.json` 迁移到实机

## Dimensions

主模型 [tonypi_simple.xml](/D:/TonyPi_MuJoCo/models/tonypi_simple.xml:1) 采用的关键近似尺寸如下：

- 目标整机高度：`0.373 m`
- 当前站立高度：约 `0.381 m`
- 躯干几何：`0.07 x 0.09 x 0.11 m`
- 脚掌几何：`0.113 x 0.05 x 0.024 m`

这些尺寸不是严格还原钣金外壳，而是面向动作验证的稳定简化值。

## Mass Distribution

主模型当前总质量约 `1.787 kg`，已经接近 `1.8 kg` 目标。

简化质量分布思路：

- `torso` 承担主体质量
- `head` 保留头部负载和摄像头前伸
- `upper_arm / forearm` 保留摆臂惯性
- `thigh / shank / foot` 保留下肢摆动与接触质量

## Contact

脚底接触几何是第一版最关键部分：

- `left_foot_geom`
- `right_foot_geom`

两者都使用：

- `type="box"`
- `size="0.0565 0.025 0.012"`
- `friction="1.0 0.1 0.01"`
- `condim="3"`

地面同样使用：

- `type="plane"`
- `size="3 3 0.1"`
- `friction="1.0 0.1 0.01"`

## Actuation

第一版所有主动关节都使用 `position actuator`，参数保持在温和范围内：

- `kp` 大致在 `18 ~ 30`
- `joint damping = 0.8`
- `armature = 0.012`

当前没有建模：

- 电流
- 电压下降
- 温升
- 死区
- 齿隙
- 最大速度限制

这些内容可以放到第二版的舵机近似里。

## Standing Pose

第一版默认站姿采用轻微屈膝：

- `hip_pitch = 8 deg`
- `knee_pitch = -20 deg`
- `ankle_pitch = 10 deg`
- `hip_roll = 0 deg`
- `ankle_roll = 0 deg`

上肢默认轻微外展，方便避免与躯干接触。

## Placeholder Sites

为了后续接 IMU、相机和脚底参考点，当前主模型已经添加：

- `imu_site`
- `camera_site`
- `left_foot_site`
- `right_foot_site`

第一版只放 `site`，不放真实相机或 IMU 传感器。

## Motion Pipeline

动作链路固定为：

1. `motions/*.json` 存储关节角目标
2. `play_motion.py` 读取并线性插值
3. `export_servo_angles.py` 通过 `joint_mapping.json` 导出到实机舵机编号
4. 后续再增加实机端格式转换

## Secondary Model

[tonypi_leg_only.xml](/D:/TonyPi_MuJoCo/models/tonypi_leg_only.xml:1) 用于只关注双腿动作、站立和平衡调试：

- 保留 `torso + legs + feet`
- 去掉头部和双臂
- 保留 `imu_site` 和脚底 `site`
