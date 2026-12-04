# UWC-VEX-Override

**语言 / Language:** [English](README.md) | 简体中文

VEX V5 机器人竞赛（2026–2027：**Override**）C++ 机器人代码，适用于 4 电机底盘、2 电机双反四连杆（DR4B）抬升机构，以及气动顶爪 + 翻转气缸。

---

## 手动控制（V5 遥控器）

| 按键 / 摇杆 | 功能 | 说明 |
|---|---|---|
| **左摇杆 上 / 下（`Axis3`）** | 前进 / 后退 | 单摇杆/双摇杆街机控制（电压控制） |
| **右摇杆 左 / 右（`Axis1`）** | 左转 / 右转 | 街机转向（`(Axis3 ± Axis1) / 8.3` V） |
| **`L1`** | 抬升 DR4B | 抬升电机正转，速度 `60%` |
| **`L2`** | 下降 DR4B | 抬升电机反转，速度 `50%` |
| *（松开 `L1`/`L2`）* | 保持 DR4B 高度 | 自动锁定为 `hold` 保持模式 |
| **`R1`** | 顶爪夹紧（闭合） | 将 `topClawPiston`（端口 `A`）设为 `true` |
| **`R2`** | 顶爪松开（打开） | 将 `topClawPiston`（端口 `A`）设为 `false` |
| **`A`** | 翻转气缸伸出 | 将 `flipPiston`（端口 `B`）设为 `true` |
| **`B`** | 翻转气缸收回 | 将 `flipPiston`（端口 `B`）设为 `false` |

---

## 硬件与端口配置

定义在 `include/robotic_config.h` 和 `src/robotic_config.cpp` 中：

| 设备 | 代码变量名 | 端口 | 齿轮箱 / 配置 | 停止模式 / 默认状态 |
|---|---|---|---|---|
| 左前底盘电机 | `leftFront` | `PORT1` | 绿齿轮（`18:1`），正向 | `brake` |
| 左后底盘电机 | `leftBack` | `PORT2` | 绿齿轮（`18:1`），正向 | `brake` |
| 右前底盘电机 | `rightFront` | `PORT3` | 绿齿轮（`18:1`），反向 | `brake` |
| 右后底盘电机 | `rightBack` | `PORT4` | 绿齿轮（`18:1`），反向 | `brake` |
| DR4B 左侧抬升电机 | `dr4bLeft` | `PORT5` | 绿齿轮（`18:1`），正向 | `hold` |
| DR4B 右侧抬升电机 | `dr4bRight` | `PORT6` | 绿齿轮（`18:1`），反向 | `hold` |
| 顶爪电磁阀 | `topClawPiston` | `ThreeWirePort.A` | `digital_out` | `false`（打开） |
| 翻转电磁阀 | `flipPiston` | `ThreeWirePort.B` | `digital_out` | `false`（收回） |
| 陀螺仪传感器 *（可选）* | `Inertial` | `PORT10` | 默认注释关闭 | 开启需设 `USE_INERTIAL 1` |

---

## 代码工作原理

### 1. 项目结构
- **`src/main.cpp`** — 比赛程序入口（`pre_auton`、`autonomous`、`usercontrol` 和 `main`）。
- **`include/robotic_config.h` 与 `src/robotic_config.cpp`** — 硬件端口定义与开机初始化（`vexcodeInit()`）。
- **`include/autonomous.h` 与 `src/autonomous.cpp`** — 底盘 PD 移动控制、抬升/气动辅助函数、4 套 Override 自动路线，以及 V5 主控触屏自动选择器。

### 2. 比赛生命周期（`src/main.cpp`）
1. **赛前初始化（`pre_auton`）：**
   - 调用 `vexcodeInit()`，将底盘电机设为 `brake`，DR4B 电机设为 `hold`，气缸初始化为收回状态（`false`）。
   - 锁定 DR4B 抬升机构，防止赛前下坠。
   - 在 V5 主控屏幕上绘制 4 按钮**触屏自动选择器**（`initAutoSelector()`）。
2. **自动阶段（`autonomous` — 15 秒）：**
   - 运行当前在主控屏幕上高亮为绿色的自动路线（`runSelectedAuto()`）。
   - 结束后自动刹停底盘（`brake`）并保持抬升高度（`hold`）。
3. **手动阶段（`usercontrol` — 1 分 45 秒）：**
   - 每 `10 ms` 循环一次，读取遥控器摇杆与按键，控制电压街机底盘、DR4B 抬升、顶爪气缸与翻转气缸。

### 3. 移动与机构控制（`src/autonomous.cpp`）
- **`driveInches(inches, maxSpeed, timeoutMs)`**：基于电机编码器的直线行驶，使用 PD 控制（`DRIVE_KP`、`DRIVE_KD`）与左右轮直线纠偏（`STRAIGHT_KP`）。当误差小于 `0.75"` 并稳定 `150 ms`，或达到 `timeoutMs` 超时后停止。
- **`turnByDegrees(deltaDeg, maxSpeed, timeoutMs)`**：原地转向（`+` 为顺时针右转，`-` 为逆时针左转），根据 `DRIVE_DEG_PER_90_TURN` 和 PD 参数（`TURN_KP`、`TURN_KD`）控制。
- **抬升与气动辅助函数**：
  - `liftUp(deg, speed)` / `liftDown(deg, speed)` 同步驱动双 DR4B 电机（带 2 秒安全超时），完成后锁定为 `hold`。
  - `topClawClamp()` / `topClawRelease()` 与 `flipExtend()` / `flipRetract()` 控制电磁阀并等待 `CLAW_WAIT_MS`（`150 ms`）完成动作。

### 4. 15 秒 Override 自动路线
**预装物摆放：** 在顶爪中预装 1 个己方颜色/黄色 Pin，并让**黄色半边朝上**（将所在象限墙面 Toggle 翻为己方颜色后可得 10 分）。出发时机器人须接触己方象限的场地围栏（`SG1`）。

赛前在 V5 主控触屏上点击以下 4 个按钮之一（绿色代表已选中）：

| 按钮 | 象限 | 执行流程 |
|---|---|---|
| **`Left Safe`** *（默认）* | 左侧象限 | 夹紧预装物 → 驶离围栏（`24"`）→ 抬升 DR4B（`350°`）→ 右转 `+90°` 对准 Goal → 前进（`12"`）松爪投放 → 后退（`-10"`）并降下抬升 → 左转 `-45°` 转向附近场地 Pin → 前进（`14"`）夹取，再后退（`-6"`），确保结束时远离场地围栏（`SC8`）。 |
| **`Right Safe`** | 右侧象限 | `Left Safe` 的完全镜像路线（转向 Goal 为 `-90°`，转向场地 Pin 为 `+45°`）。 |
| **`Left + Toggle`** | 左侧象限 | 按相同流程投放预装物，随后左转 `-90°` 对准象限墙面 Toggle，前进（`16"`）推到位，停顿 `200 ms`，再后退（`-8"`），避免结束时接触 Toggle（`SC4`）或场地围栏（`SC8`）。 |
| **`Right + Toggle`** | 右侧象限 | `Left + Toggle` 的完全镜像路线。 |

---

## 编译、下载与运行步骤

1. **在 VS Code 中打开项目：** 安装 **VEX Robotics** 插件后，打开 `UWC-VEX-Override` 文件夹。
2. **编译（Build）：** 点击底部 VEX 工具栏的 **Build** 按钮（或按 `Ctrl+Shift+P` 运行 `VEX: Build`）。
3. **连接并下载（Download）：** 打开 V5 主控电源，用 USB 线连接电脑与 V5 主控（或已配对的遥控器），确认底部主控图标变绿后点击 **Download**（默认下载至 **Slot 1**）。
4. **选择自动路线：** 在 V5 主控屏幕上进入 **Programs → Competition (Slot 1) → Run**，在触屏上点选需要的自动路线。
5. **触发自动阶段：** 本项目使用比赛模板，请通过 **VEX 比赛开关（Competition Switch）** 或 V5 遥控器（**Programs → Slot 1 → Competition / Timed Run → Autonomous**）触发 15 秒自动运行。

---

## 场地调参与硬件升级

### 场地调参（`src/autonomous.cpp`）
所有可调参数集中在 `src/autonomous.cpp` 顶部：
1. **`DRIVE_DEG_PER_90_TURN`** — 先在泡沫地垫上校准，使 `turnByDegrees(90)` 精确旋转 90°。
2. **`LIFT_GOAL_DEG`** — 调整 DR4B 抬升角度，使其刚好顺畅越过象限 Goal 高度。
3. **`DIST_OFF_WALL`、`DIST_TO_GOAL`、`DIST_BACK_FROM_GOAL`、`DIST_TO_SECOND_PIN`、`DIST_TO_TOGGLE`、`DIST_OFF_TOGGLE`** — 在 Override 实际场地上微调各段行驶距离。

### 后续加装 V5 陀螺仪（Inertial Sensor / IMU）
1. 将陀螺仪接到 `PORT10`（或自定义端口），并在 `include/robotic_config.h` 与 `src/robotic_config.cpp` 中取消 `Inertial` 的注释。
2. 在 `src/autonomous.cpp` 顶部将 `#define USE_INERTIAL 0` 改为 `#define USE_INERTIAL 1`。
3. 重新编译并下载 —— `initAutoSelector()` 会在 `pre_auton()` 中自动校准陀螺仪，`driveInches()` 与 `turnByDegrees()` 也会自动切换为基于陀螺仪航向锁定的 PD 控制。
