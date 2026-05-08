# TonyPi MuJoCo 项目说明

这是一个面向 `Hiwonder TonyPi` 的简化 MuJoCo 仿真项目。  
当前目标不是做高精度数字孪生，而是优先完成以下能力：

- 建立 `18 DOF` 简化人形模型
- 保持关节命名、动作接口、舵机编号映射清晰一致
- 支持站立、动作序列播放、官方动作组导入
- 为后续实机迁移保留清晰的数据链路

## 一、当前项目能做什么

- 使用 MuJoCo 加载 `TonyPi` 简化模型
- 以 `position actuator` 模拟总线舵机位置控制
- 播放自定义 `motions/*.json` 动作文件
- 导入官方 `TonyPi/ActionGroups/*.d6a` 动作组
- 将仿真动作导出为“暂定实机舵机值”
- 对站立动作和基本动作稳定性做无界面检查

## 二、项目结构与每个文件的作用

```text
TonyPi_MuJoCo/
├── models/
│   ├── tonypi_simple.xml
│   └── tonypi_leg_only.xml
├── scripts/
│   ├── tonypi_sim.py
│   ├── view_model.py
│   ├── play_motion.py
│   ├── stand_test.py
│   ├── print_joint_info.py
│   ├── export_servo_angles.py
│   └── import_official_action.py
├── motions/
│   ├── stand.json
│   ├── squat.json
│   ├── step_in_place.json
│   ├── walk_forward.json
│   └── official_*.json
├── docs/
│   ├── joint_mapping.json
│   ├── joint_mapping.md
│   └── modeling_notes.md
├── TonyPi/
│   └── 官方 TonyPi 代码与动作组
└── README.md
```

### 1. `models/`

#### `models/tonypi_simple.xml`

主模型文件。  
包含完整 `18 DOF` 简化 TonyPi：

- 头部 `2 DOF`
- 双臂 `3 + 3 DOF`
- 双腿 `5 + 5 DOF`
- `root free joint`
- 所有主动关节的 `position actuator`
- 地面、脚底接触、`site` 占位

这是后续调试最核心的模型文件。

#### `models/tonypi_leg_only.xml`

双腿简化模型。  
适合只调下肢站立、平衡、步态时使用，避免头部和手臂干扰。

适用场景：

- 调 `hip/knee/ankle` 关节方向
- 调脚底接触参数
- 调站立姿态
- 调前进步态前先做局部验证

### 2. `scripts/`

#### `scripts/tonypi_sim.py`

整个仿真项目的共享核心模块。  
它负责：

- 定义 `18 DOF` 关节顺序 `JOINT_ORDER`
- 定义关节限位 `JOINT_LIMITS_DEG`
- 定义默认站姿 `STAND_POSE_DEG`
- 加载模型 `build_model()`
- 加载动作文件 `load_motion()`
- 动作插值 `sample_motion_deg()`
- 站立初始化 `initialize_standing_state()`
- 简单控制器 `TonyPiController`
- 读取映射文件 `load_joint_mapping()`

后面大部分调试，都会先从这个文件入手。

#### `scripts/view_model.py`

查看器入口。  
用于直接打开 MuJoCo viewer，观察模型站立、踏步、行走等效果。

支持模式：

- `stand`
- `march`
- `walk`

也支持无界面模式输出稳定性统计。

#### `scripts/play_motion.py`

动作播放入口。  
用于播放 `motions/*.json` 中的动作文件。

它做的事情：

- 读取动作 JSON
- 按时间线插值
- 把关节角送入 MuJoCo 执行器
- 可选择循环播放
- 可选择在 headless 模式输出姿态统计

这个脚本是“动作验证”的主入口。

#### `scripts/stand_test.py`

站立测试脚本。  
用于检查当前站立动作是否满足基本稳定性要求。

当前主要检查：

- 躯干 pitch 是否过大
- 躯干 roll 是否过大
- 躯干高度是否跌太低

改完模型、站姿、脚底接触、舵机参数后，都建议跑一次。

#### `scripts/print_joint_info.py`

打印当前模型的关节和执行器信息。  
用于确认：

- 是否真的是 `18` 个主动关节
- 是否真的是 `18` 个执行器
- 每个关节的限位范围
- 每个执行器的控制范围

改完 XML 结构后，优先跑这个脚本。

#### `scripts/export_servo_angles.py`

把仿真动作导出成“实机舵机值序列”。

当前依赖：

- `docs/joint_mapping.json`
- `motions/*.json`

目前它还不是最终硬件控制程序，但已经能作为迁移前的数据桥梁。

#### `scripts/import_official_action.py`

把官方 `TonyPi/ActionGroups/*.d6a` 动作组转成 MuJoCo 可播放的 `motions/*.json`。

支持：

- 单个导入 `--action stand`
- 批量导入常用动作 `--batch common`
- 生成 `motions/official_*.json`

这是当前“利用官方代码完善仿真”的关键脚本。

### 3. `motions/`

#### `motions/stand.json`

当前项目的默认站立动作。  
用于站立初始化、稳定性检查和导出测试。

#### `motions/squat.json`

下蹲动作，用于调试：

- 髋关节 pitch
- 膝关节 pitch
- 踝关节 pitch
- 动作插值是否合理

#### `motions/step_in_place.json`

原地踏步动作。  
用于验证左右腿交替动作和上肢摆动协调。

#### `motions/walk_forward.json`

项目自定义的前进一步态样例。  
和官方动作组不同，它更偏“仿真调试友好”。

#### `motions/official_*.json`

由官方动作组批量导入得到的动作文件。  
目前已经生成常用官方动作，例如：

- `official_go_forward.json`
- `official_turn_left.json`
- `official_turn_right.json`
- `official_stand.json`
- `official_wave.json`

这些动作是“官方动作组 -> MuJoCo”的中间结果。

### 4. `docs/`

#### `docs/joint_mapping.json`

机器可读的关节映射配置文件。  
这是当前“仿真到实机迁移”的关键桥梁。

目前包含：

- `joint_order`
- `joint_to_actuator`
- `joint_to_servo_id_tentative`
- `servo_direction_guess`
- `official_stand_pulse_by_servo_id`

后续正式上机前，最需要重点校准的就是这个文件。

#### `docs/joint_mapping.md`

`joint_mapping.json` 的中文说明文档。  
用于解释关节命名、舵机映射、导入导出链路。

#### `docs/modeling_notes.md`

建模说明文档。  
记录尺寸、质量、接触、执行器和简化原则。

### 5. `TonyPi/`

这是你提供的官方 TonyPi 代码目录。  
目前我们已经利用它的以下内容来增强仿真：

- `ActionGroups/*.d6a`：官方动作组
- `ActionGroupControl.py`：官方动作回放逻辑
- `BusServoMove.py` / `Board.py`：总线舵机值范围与用法

## 三、常用命令

### 1. 打开查看器

```powershell
.\.venv\Scripts\python.exe scripts\view_model.py
```

### 2. 查看站立模式的稳定性

```powershell
.\.venv\Scripts\python.exe scripts\view_model.py --headless --mode stand --duration 5
```

### 3. 运行站立测试

```powershell
.\.venv\Scripts\python.exe scripts\stand_test.py
```

### 4. 播放自定义动作

```powershell
.\.venv\Scripts\python.exe scripts\play_motion.py --motion motions\step_in_place.json --loop
```

### 5. 播放官方导入动作

```powershell
.\.venv\Scripts\python.exe scripts\play_motion.py --motion motions\official_go_forward.json
.\.venv\Scripts\python.exe scripts\play_motion.py --motion motions\official_turn_left.json
```

### 6. 批量导入官方常用动作

```powershell
.\.venv\Scripts\python.exe scripts\import_official_action.py --batch common
```

### 7. 打印关节信息

```powershell
.\.venv\Scripts\python.exe scripts\print_joint_info.py
```

### 8. 导出实机舵机值

```powershell
.\.venv\Scripts\python.exe scripts\export_servo_angles.py --motion motions\walk_forward.json --output walk_forward_export.json
```
