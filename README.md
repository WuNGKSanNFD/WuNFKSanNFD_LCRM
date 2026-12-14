# Sentry-MDK-27 电控开发日志

> RoboMaster 哨兵机器人 · STM32F407IGHx + FreeRTOS + HAL · Keil MDK 工程

| 项 | 内容 |
| --- | --- |
| 工程 | `Sentry-MDK-27` |
| 主控 | STM32F407IGHx，HSE 12 MHz → PLL → **SYSCLK 168 MHz**（APB1 42 MHz / APB2 84 MHz） |
| 软件栈 | STM32Cube FW_F4 V1.28.3 + FreeRTOS（CMSIS-RTOS2，heap_4，1000 Hz tick，堆 20 000 B） |
| 工具链 | ARMCC V5.06 update 5（AC5），CMSIS 6.2.0 / DFP 3.1.1 |
| 当前版本 | **V3.0.3**（2026-12-14，**联调批次 2**：`message_center` 全面接入（19 处）；视觉改走 **USART1** 并补齐收发链路；`vision`/`serial` 8 处内存与状态机修复；前馈改回重力补偿；`CMD_CHASSIS_FOLLOWING` 打开；新增上位机示例脚本；**未上车验证**） |
| 上一版本 | **V3.0.2**（2026-12-12，联调批次：新增 `application/message_center`；small pitch 前馈改型；摩擦轮 `kp 60→200`） |
| 再上一版 | **V3.0.1**（2026-12-07，审查批次：三份调参数据定案 + DM/PVM、视觉通信、USART6 调试口、前馈四路代码审查；USB 初始化提前到 `main()`） |
| 最近构建 | Code 58 396 B / RO-data 4 128 B / RW-data 656 B / ZI-data 93 856 B，0 error 0 warning，构建 6 s（**2026-11-29 18:05 全量重建，对应 V3.0.0**；V3.0.1 改动后未做全量重建记录） |

**文档说明**

本文依据两处材料整理：

1. **仓库源码**——所有涉及实现的结论均对应到具体文件行号，可直接核对；
2. **Git 提交历史**——版本演进脉络（见附录 A）。当前仓库是 2026-11-16 重建的，历史自 `1343ab3`（V2.1.0）起，更早的提交不在本仓库内，仅以附录 A 的文字记录保留。

飞书知识库文档 `IxyOwRZHmixeWykl0LQc4KMDngZ` 为登录可见，当前环境无法读取，故本文暂未引用其中内容；待补充后应重点核对第 8 章的里程碑与需求条目。凡是**仅凭提交信息**得出、未经代码交叉验证的阶段，文中已标注「据提交信息」。

V2.1.1 已提交为 `c8ad9ab`（2026-11-19），V2.1.2 与 V3.0.0 已随 `37df4da`（2026-11-29）提交；**V3.0.1 的改动仍在工作区**。第 3.14~3.15 节对应 `c8ad9ab → 37df4da` 的差异，第 3.16 节依据当前工作区差异整理。V3.0.1 另有三份调参分析（`调参数据/*分析/`）与两份审查报告（`docs/`）。

---

## 目录

- [1. 项目速览](#1-项目速览)
- [2. 版本时间线](#2-版本时间线)
- [3. 分阶段开发日志](#3-分阶段开发日志)
- [4. 当前架构](#4-当前架构)
- [5. 关键设计与算法](#5-关键设计与算法)
- [6. 缺陷与待办](#6-缺陷与待办)
- [7. 参数速查](#7-参数速查)
- [8. 里程碑与下一步](#8-里程碑与下一步)
- [附录 A · 提交记录](#附录-a--提交记录)
- [附录 B · 源码清单](#附录-b--源码清单)

---

## 1. 项目速览

### 1.1 一句话概括

一套「**指令集中于 `cmd`、机构各自闭环**」的哨兵电控框架：遥控器 / 视觉上位机分别给出整车意图，`cmd` 把它翻译成底盘、云台、发射机构三份控制量并广播；三个机构各自以固定周期从 `cmd` 拉取指令，完成解算与闭环，并把状态写回，由 `cmd` 汇总后回传上位机。

### 1.2 代码规模

| 层 | 文件数 | 行数 | 说明 |
| --- | --- | --- | --- |
| `application/` | 8 | 1 494 | 业务逻辑：`cmd` / `chassis` / `gimbal` / `shoot` |
| `modules/` | 28 | 4 302 | 执行器、姿态、通信、算法 |
| `bsp/` | 12 | 870 | HAL 之上的薄封装 |
| `RTOSTask/` | 2 | 225 | 初始化与全部任务体 |
| **合计** | **50** | **6 891** | 手写业务代码，不含 HAL / FreeRTOS / USB 中间件与构建产物 |

### 1.3 设计取向

- **Instance 模式**：每个模块都是 `XXX_init(config*)` → `XXX_work()` → `XXX_getData()` 三步，实例指针私有、配置结构体按值拷入，模块之间不暴露内部变量。
- **拉模式解耦**：`chassis_work()` / `gimbal_work()` / `shoot_work()` 主动调用 `cmd_xxxGetCMD()` 取指令，`cmd` **不反向调用**任何机构的控制函数，避免头文件循环依赖。
- **按值返回**：所有 `*_getData()` 返回结构体副本而非指针，跨任务读取无需加锁（代价是瞬时不一致，可接受）。
- **错误码统一**：每个模块都有 `xxx_ok / xxx_error` 枚举，调用方可判定失败并降级。

---

## 2. 版本时间线

| 日期 | 提交 | 版本标识 | 主题 |
| --- | --- | --- | --- |
| 2026-09-27 | `f54c2d8` | — | 底盘跟随 v1 |
| 2026-09-27 | `38fcde4` | — | 麦轮底盘电控代码（解算同全向轮） |
| 2026-09-27 | `3670885` | 暑假短学期版 | 底盘 + 小陀螺，**无云台** |
| 2026-09-27 | `d9ef3f3` | — | README |
| 2026-10-01 | `2fe830e` `c87a1c7` | — | 更改 cmd：底盘跟随模式开启功能 |
| 2026-10-05 | `12c31b4` | — | 加入矩阵运算及卡尔曼滤波器 |
| 2026-10-06 | `a510607` `0b9ae3f` | — | IMU 卡尔曼滤波；宏切换变速小陀螺 / 云台角度反馈来源 |
| 2026-10-07 | `7068f3f` | — | 加入 USB 驱动 |
| 2026-10-09 | `4a6a056` `d6b4e5b` | — | 加入视觉通信协议；完善全部 `.h` 注释 |
| 2026-10-14 | `7859a56` | — | 重构视觉通信协议 |
| 2026-10-20 | `6228c3a` | — | 云台改由 IMU 闭环、PID 前馈改造、视觉断线恢复 |
| 2026-10-21 | `1e674ef` | — | IMU 恒温校准 + Mahony 融合；DJI 电机型号/CAN 口解耦；PWM 与发射机构骨架 |
| 2026-10-23 | `2e5c330` | — | 发射机构实装；前馈独立成 `feedback` 模块 |
| 2026-10-31 | `4096da6` | **V2.0** | 重写 `cmd` |
| 2026-11-02 | `3853388` | **V1.1.0** | 新增底盘（`Sentry-MDK-27` 工程树建立） |
| 2026-11-09 | `fb3960b` | **V2.0.0** | 新增云台及发射机构，待验证 |
| 2026-11-16 | `1343ab3` | **V2.1.0** | 底盘与发射机构完成上车验证，修复若干缺陷 |
| 2026-11-19 | `c8ad9ab` | **V2.1.1** | 云台 pitch 双轴上车验证，修复云台映射 / 使能 / 掩码缺陷 |
| 2026-11-20 | 工作区（未提交） | **V2.1.2** | 云台 big pitch 参数调整：kp 6→16、抬头角 86°→88° |
| 2026-11-29 | `37df4da` | **V3.0.0**（记为 v30.0） | 云台 yaw / 小陀螺 / 底盘跟随上车验证；键鼠控制实装（位移 / 小陀螺 / 抬头低头） |
| 2026-11-30 ~ 12-07 | 工作区（未提交） | **V3.0.1**（记为 v301，审查批次） | 三份调参数据定案（yaw1 / yaw2 / 速度反馈 α）+ DM·PVM / 视觉通信 / USART6 调试口 / 前馈四路代码审查；USB 初始化提前到 `main()`；**未上车** |
| 2026-12-08 ~ 12-12 | 工作区（未提交） | **V3.0.2**（记为 v302，联调批次） | 新增 `message_center` 统一数据出口；small pitch 前馈改型（重力→目标角差分、速度环→位置环）；摩擦轮 `kp 60→200`；**未上车** |
| 2026-12-12 ~ 12-14 | 工作区（未提交） | **V3.0.3**（记为 v303，联调批次 2） | `message_center` 接入 19 处；视觉改走 USART1；vision/serial 8 处修复；前馈改回重力补偿；跟随默认打开；上位机示例脚本 |

> 版本号在 11-02 之后重新起算（`V1.1.0` → `V2.0.0`），与 10-31 的「V2.0」不是同一条编号序列 —— 前者指工程重构批次，后者指整车功能版本，记录时需区分。
>
> V2.1.1 已产出提交 `c8ad9ab`；V2.1.2 与 V3.0.0 已随 `37df4da` 提交；V3.0.1 尚未提交，本文以其工作区差异为准。
>
> V3.0.1 不新增整车功能，性质是**把前三版靠手感和现象调的参数，用数据与代码审查逐条坐实**——本节的结论大多以「已定位 / 已给出改法 / 未实装」形态存在，与 V3.0.0「已上车验证」需要分开读。

---

## 3. 分阶段开发日志

### 3.1 2026-09-27 · 立项与底盘跑通

**目标**：让哨兵底盘先动起来，能跟随云台朝向。

**做了什么**

- 搭起 `application` / `modules` / `bsp` / `RTOSTask` 四层骨架，FreeRTOS 起任务；
- 完成底盘电机注册与速度单环：4× M3508 挂 CAN1，ID 1~4；
- 写出逆运动学解算，全向轮与麦轮**共用同一套公式**（`application/chassis.c:32`），差异只在轮组安装角度；
- 做出「底盘跟随 v1」：底盘按云台 yaw 偏角旋转，使车头始终对准云台指向；
- 打包成「暑假短学期版本」——底盘 + 小陀螺，**无云台闭环**。

**留下的资产**：`chassis_type_e` 里至今保留 `chassis_type_steering`（舵轮，`application/chassis.c:57` 仍是 `//todo`），说明当时的规划里还有第三种底盘。

### 3.2 2026-10-01 · 控制模式可选化

**据提交信息**：把「底盘跟随」从写死行为改为可用宏开关选择。

**当前体现**：`application/cmd.h:29` 仍保留 `//#define CMD_CHASSIS_FOLLOWING`（默认注释，即默认**不跟随**），以及 `CMD_MODE_CHASSIS_FOLLOW` / `CMD_MODE_CHASSIS_NO_FOLLOW` 两个并列的模式位（`application/cmd.h:80`）。这是本项目「编译期开关 + 运行期模式位」双层配置习惯的起点。

### 3.3 2026-10-05 ~ 10-06 · 姿态链路：矩阵库 + 卡尔曼

**目标**：不再直接拿陀螺仪积分当姿态角，改用带观测的滤波。

**做了什么**

- 自写 `modules/matrix.c` —— 小型定点规模矩阵运算（加、乘、求逆），供卡尔曼复用；
- 实现 `modules/kalman_filter.c` 三轴卡尔曼：roll/pitch 用「加速度解算角 + 陀螺角速度」**双观测**，yaw 只有陀螺角速度**单观测**；
- IMU 输出分裂成两套：原始解算量（`roll/pitch/yaw`）与滤波量（`filter_roll/filter_pitch/filter_yaw`），下游按需取用；
- 加入宏切换：变速小陀螺、云台角度反馈来源（IMU 或编码器）。

**当前体现**：`modules/IMU.h:42-56` 的 `IMU_config_s` 仍保留 `kal_roll/kal_pitch` 为 `kalman_config2_s`（双观测）、`kal_yaw` 为 `kalman_config1_s`（单观测）的类型区分，是这次设计的直接遗存。

### 3.4 2026-10-07 ~ 10-09 · 上位机链路 + 全工程文档化

**目标**：把视觉上位机接进来，同时把接口写清楚。

**做了什么**

- 引入 USB CDC（`bsp/bsp_usb.c` + `USB_DEVICE/`），把板子枚举成虚拟串口；
- 抽象出**通用帧格式** `modules/protocol.c`：`SOF | data_len | seq | CRC8 | cmd_id | data | CRC16`，明确它不是视觉专用，裁判系统也能套；
- `modules/vision.c` 在此之上做视觉专用收发与断线守护；
- 一次性补全所有 `.h` 的 Doxygen 注释——**这是本项目代码可读性的分水岭**，此后每个头文件都写明单位、调用周期、并发约束。

### 3.5 2026-10-11 ~ 10-14 · 视觉协议重构与控制位重排

**目标**：早期协议字段不够用，且位定义有歧义。

**做了什么**

- 重构视觉收发结构体：下行 `cmd_id + forward + turn + rotate + yaw + pitch`（5 个 float），上行 `cmd_id + yaw + pitch + free_data`（3 个 float）；
- **控制位从「扁平枚举」重排为「位域分区」**：`0xF000` 模式 / `0x0F00` 发射 / `0x00F0` 云台 / `0x000F` 底盘，比较前必须先掩码。

**代价**：这是一次**不兼容改动**（小陀螺从 `0x0002` 变为 `0x0020` 等），上位机必须同步。当前 `application/cmd.h:68-91` 的注释仍在强调「先掩码再比较」。

### 3.6 2026-10-15 ~ 10-20 · 云台改由 IMU 闭环 + 前馈改造 + 断线恢复

**目标**：编码器闭环带不动云台（间隙、噪声），改用 IMU 姿态角做位置反馈。

**做了什么**

- `gimbal_work()` 的位置反馈换成 `IMU.filter_yaw` / `IMU.filter_pitch`，速度反馈仍用编码器（IMU 陀螺噪声大，只适合做位置）；
- PID 加入前馈通道 `f_out`，由外部写入；
- 视觉断线从「锁死」改为「超时停控、收到下一帧自动恢复」。

**遗留**：此阶段 `f_out` 仍由 PID 内部按 `f_kp × target` 计算，属于「半前馈」；10-23 才彻底拆走。

### 3.7 2026-10-21 · IMU 恒温校准 + Mahony + 电机接口解耦

这是**单次改动量最大**的一次提交，四件事并行。

**(1) 上电恒温校准**（`modules/IMU.c`，状态机四态）

```
加热(heating) → 到温稳定(settling, 500 周期) → 采样零偏(collecting, 1000 周期) → 完成(done)
```

- 目标温度 40 ℃，用 TIM10_CH1（PF6）PWM 驱动加热电阻，PID 输出占空比 0~1；
- 静止判定：采样窗口内三轴 gyro 峰峰值 < 2 °/s **且** 加速度模长在 0.8~1.2 g 之间；
- 兜底：等温超时 600 000 次（约 10 min）则「用当前温度校准」，但把 `valid` 标 0 供上层判断（`modules/IMU.h:26`）。

**(2) Mahony 融合**（`modules/mahony.c`）

新增 6 轴 Mahony 作为卡尔曼的**可选替代**（`IMU_config_s::filter_type`），参数 `kp = 1.0`、`ki = 0`、`dt = 0.00114`（`RTOSTask/robotTask.c:56-60`）。工程里**当前实际启用的是 Mahony**，尽管 `modules/IMU.h:34` 的枚举注释仍写着「卡尔曼（本工程默认）」——文档与配置已经漂移，见 §6.3。

**(3) DJI 电机接口解耦**

`DJI_motor_motorID_s` 从「型号 + ID」扩展为「**型号 + ID + CAN 口**」（`modules/DJI_motor.h:40-46`），所有接口（`enable` / `disable` / `setTarget` / `setFeedback` / `setPidConfig` / `getData` / `setPidMode`）统统带上 `CAN_HandleTypeDef*`。原因很朴素：**同型号同 ID 的电机可能挂在不同总线上**，只靠 ID 无法区分。

**(4) 发射机构骨架**

建立 `application/shoot.c/.h` 的框架（当时 34 行），先把状态位和接口定下来。

### 3.8 2026-10-23 · 发射机构实装 + 前馈独立成模块

**目标**：发射机构从骨架变成能用；把前馈从 PID 里赶出去。

**(1) 前馈模块化**（新增 `modules/feedback.c/.h`）

`pid_instance_s` 里删掉了 `f_kp` 与 `last_target`，PID **不再自己算前馈**；`f_out` 变成纯输入端口，由 `feedback_calculate()` 写入，`pid_calculate()` 只负责求和、不清零也不修改（`modules/pid.h:6`、`:90`、`:126`）。

`feedback` 独立支持 4 种模式，可用位掩码组合（`modules/feedback.h:25-28`）：

| 模式位 | 作用 |
| --- | --- |
| `feedback_mode_velocity` | `k_v × 参考速度` |
| `feedback_mode_acceleration` | `k_a × 参考加速度` |
| `feedback_mode_friction` | 按参考速度方向输出 `±k_s`，零速附近线性过渡，避免抖动 |
| `feedback_mode_gravity` | `gravity_gain × cos(角度 − 相位)` |

**设计理由**（写在头文件里）：前馈与重力补偿的模型、整定节奏与 PID 完全不同，拆开后便于单独测试和跨机构复用。

**(2) 发射机构实装**（`application/shoot.c`，34 → 178 行）

| 项 | 配置 |
| --- | --- |
| 摩擦轮 | 2× M3508，CAN2 ID 3 / 4，目标转速 ±`fric_speed`（左右反向） |
| 拨盘 | M2006，CAN2 ID 2，目标转速 `dial_speed × 60/9` rpm（9 孔） |
| 使能状态 | `shoot_workStatus_e` 位掩码：bit0 = 摩擦轮，bit4 = 拨盘 |
| 安全逻辑 | `SHOOT_FRIC_DISABLE_SPEED = 1.0` rpm —— **摩擦轮降到 1 rpm 以下才允许断电**，否则只发 0 目标让它自然减速 |

最后一条是本项目最典型的「机械保护优先于响应速度」取舍：高速摩擦轮直接断电会带来剧烈反冲和轴承冲击，宁可多花一秒减速。

### 3.9 2026-10-31 · V2.0：重写 `cmd`

**目标**：`cmd` 是整车最脏的地方——所有模式分支、所有限幅、所有 PID 都堆在一个文件里，改一处功能要读三百行。

**做了什么**

- 把 `cmd` 从「一堆并列全局变量 + 散落函数」重写为**单一实例结构体**（`application/cmd.c:4-44`），配置项（速度上限、角度范围、死区、阈值）、控制量（三份 `xxxCMD`）与状态（PID 实例、`workStatus`）全部收拢；
- 抽出三条**职责单一**的流水线：`cmd_chassisUpdata()` / `cmd_gimbalUpdata()` / `cmd_shootUpdata()`，统一负责「限幅 + workFlag=0 时清零」；
- 把拨杆到模式的映射独立成 `cmd_remote_to_mode()`，回归纯函数（不产生控制量，只吐模式字）；
- 三个控制分支（遥控 / 视觉 / 键鼠）各自只负责**填三份 raw 指令**，再统一走 Updata，保证限幅逻辑只有一份。

**结构上的收益**：新增一种控制源，只需再写一个 `cmd_xxxControl()` 填 raw 结构体，不用碰限幅与解算。

**注意**：`4096da6` 这一提交还顺带把工程树整理成 `Sentry-MDK-V2.0/`，其中只保留 `cmd`，底盘/云台/发射都被摘掉——这是**刻意的减法**，先让指令层单独编译通过，再逐个机构接回来。

### 3.10 2026-11-02 · V1.1.0：新增底盘（`Sentry-MDK-27` 立项）

**目标**：在 V2.0 的新指令层上，把底盘重新接回。

**做了什么**

- 建立 `Sentry-MDK-27/` 工程树，作为 2027 赛季主工程；
- 底盘重新实装（`application/chassis.c`）：
  - 全向轮 / 麦轮共用逆解，`chassis_type_omni` 为当前配置（`application/chassis.c:74`）；
  - 机械参数：底盘半径 280 mm、轮毂半径 78.9 mm、小陀螺目标 5 rad/s；
  - 四轮速度单环：`kp = 400`、`ki = 5`、`max_i = 1000`、`maxout = 8000`；
- 新增 `.analysis_yaw/` 工具链——**用 Python 把实车日志拉出来做系统辨识与滤波对比**（`cascade.py` / `plantfit.py` / `graysim.py` / `data*_filters.py` 等），生成 `d2_z*` / `d3_z*` / `d4_z*` 一组图，用于确定 yaw 轴闭环的 kp 与滤波强度。

**方法论上的变化**：从这一阶段开始，**整定参数先离线拟合、再上车验证**，而不是上车试凑。`.analysis_yaw/` 里的图片就是每次整定的证据链。

### 3.11 2026-11-09 · V2.0.0：新增云台与发射机构（待验证）

**目标**：补齐云台三轴与发射机构，整车功能闭环。

**(1) 云台改为三轴 DM 电机**（新增 `application/gimbal.c/.h`，236 行）

| 轴 | 电机 | 控制模式 | 反馈来源 |
| --- | --- | --- | --- |
| yaw | DM-J4310，CAN1 | MIT + 位置环 | `IMU.filter_yaw`（deg → rad） |
| big pitch | DM-J4310，CAN1 | MIT + 位置环 | 编码器，**目标恒为 π/2** |
| small pitch | DM-J4310，CAN1 | MIT + 位置环 | `IMU.filter_pitch`（deg → rad） |

关键设计：

- **反馈可外部接管**：`DM_motor_setFeedbcak()` 允许调用方覆盖测量值，于是云台闭环可以直接吃 IMU 姿态角，绕开减速器间隙；
- **失能前先回零位**：`workFlag == 0` 时不立刻断电，而是先让三轴回 0（small pitch 用 IMU 闭环），**三轴都进入 ±0.5 rad 判定范围**后才真正失能（`application/gimbal.c:181-203`），避免云台自由下落砸到限位；
- **使能沿检测**：`last_workStatus` 记录上一周期状态，只在 0→1 的边沿执行一次「big pitch 置 π/2」的初始化动作。

**(2) 发射机构重新接入**

在 10-23 版本基础上适配新的 `cmd` 结构，五档状态（0 失能 / 1 仅使能 / 2 摩擦轮 / 3 连发 / 4 单发）。

**(3) 底盘与 `cmd` 的对接调整**

- `cmd` 增加 `gimbal_getStatus()` / `shoot_getStatus()` 汇总，与 `chassis_getStatus()` 一起打包成 16 位 `cmd_id` 回传上位机（`application/cmd.c:574-584`）；
- 新增 `IMU_setYawOffset()` 的调用：`cmd_work()` 首周期读 yaw 电机编码器，把「编码器角 − 机械中位角」写给 IMU，使 `filter_yaw = 0` 对应云台机械中位。

**状态**：代码完整但**未上机验证**（提交信息明确标注「待验证」），第 6 章列出上机前必须处理的阻塞项。

### 3.12 2026-11-15 · V2.1.0：底盘与发射机构上车验证

**里程碑**：V2.0.0 留下的两个「待验证」机构——**底盘与发射机构**——完成实车验证，闭环可用；验证过程中暴露的缺陷同步修复。**云台本次未改动，仍未验证**。

#### 一、先解决「看不见」：给底盘补一条观测量

上车验证的第一步不是调参，而是能同时看到**目标**和**实际**。`serialTask` 此前是一整片注释掉的调试代码，本版改成实装的双列 CSV（`RTOSTask/robotTask.c:190-218`）：

```c
DJI_motor_getData(chassis_2_ID, &chassis_2);      // 2 号轮实测转速 rpm
chassis_data_s chassis = chassis_getData();       // 逆解目标 rpm
Serial_Printf(&huart6, "%.6f,%.6f\n", chassis_2.speed, chassis.chassis_speed[1]);
```

- 左列 = **实测**（M3508 反馈解析后的输出轴 rpm）；
- 右列 = **目标**（逆解算出的 2 号轮 rpm）；
- 5 ms 一行，115200 波特率下可整段导出做阶跃/斜坡分析。

为此给 `chassis` 补了对外接口 `chassis_getData()` 与 `chassis_data_s`（`application/chassis.c:268-276`、`chassis.h:29-32`）——此前 `chassis_instance_s` 完全私有，外部拿不到解算结果，这是**观测能力**而非控制逻辑的补齐。

> 这条打印线在正式比赛版本中应条件编译掉（见 §6.3#7）。

#### 二、发射机构：从「逻辑走不通」到「能打出去」

上车验证暴露的第一个问题不是参数，而是**发射机构压根没被使能**。

**缺陷 1：s1 拨上时发射位域永远为 0**

```c
// V2.0.0
case 1:
  if((cmd_mode & 0xF000) == CMD_MODE_REMOTE)          // ← 此刻 cmd_mode 还是 CMD_MODE_OFF
    cmd_mode = (cmd_mode & 0xF0FF) | CMD_MODE_SHOOT_ON;
  break;
```

`cmd_mode` 进入函数时的初值是 `CMD_MODE_OFF = 0`，`0 & 0xF000` 恒为 0，条件**永远不成立**——s1 拨上等于这一档什么都没做。接下来 s2 分支只在 `0xFFF0` / `0x0FF0` 掩码内改低位，**`0xF000` 优先级位域始终是 0**，于是 `cmd_work()` 拿到 `priority == CMD_MODE_OFF`，走 `cmd_all_disable()` 直接返回。

也就是说 **V2.0.0 里 s1 拨到「上」时整车失能**——不是发射打不出去，是连底盘都不动。只有 s1 拨中（遥控）或拨下（视觉）能出模式。这个现象在台架上不明显，一上车就会被当成「整机没反应」。

V2.1.0 改为直接整字赋值（`application/cmd.c:51-72`），顺带让模式切换时清空发射位域，语义更干净：

```c
case 1:  cmd_mode = (cmd_mode_e)(CMD_MODE_SHOOT_ON | CMD_MODE_REMOTE);  break;
case 2:  cmd_mode = CMD_MODE_VISION;                                     break;
case 3:  cmd_mode = CMD_MODE_REMOTE;                                     break;
```

改后 s1 拨上 = `0x1100`（遥控 + 发射机构总开关），`priority = 0x1000` 正常进入遥控分支，拨轮才有机会触发摩擦轮与开火。

**缺陷 2：拨轮无条件解析**

V2.1.0 给拨轮解析套了一层总开关，只有发射机构「已开启」时才允许拨轮触发摩擦轮 / 连发 / 单发（`application/cmd.c:97-108`），避免底盘模式下手误碰拨轮。

**缺陷 3：拨盘转速把「发/秒」当成了 rpm**

```c
// V2.0.0：dial_speed 被直接当 rpm 下发
DJI_motor_setTarget(dial, 0, cmd.dial_speed);
```

V2.1.0 引入孔位换算，`dial_speed` 从此表示**发弹频率 Hz**：

```c
#define SHOOT_DAIL_CNT        9.0f                        // 拨盘孔位数（V2.0.0 为 8）
#define SHOOT_DIAL_HZ_TO_RPM  (60.0f / SHOOT_DAIL_CNT)    // n 发/秒 → 拨盘 rpm
...
DJI_motor_setTarget(dial, 0, cmd.dial_speed * SHOOT_DIAL_HZ_TO_RPM);
```

`cmd.dial_speed = 30` 即「30 发/秒 → 拨盘 200 rpm」，量纲第一次对得上。孔位数由 8 修正为 9——这个数字直接决定射频标定是否准确，是本次验证里**最容易被忽略但影响最大**的一处。

**缺陷 4：切到「仅摩擦轮」时拨盘不停**

V2.0.0 的 `workFlag == 2` 分支只下发摩擦轮目标，拨盘保留上一拍的值；从连发切回摩擦轮时拨盘仍在转。V2.1.0 显式补了一行清零（`application/shoot.c:151`）。

#### 三、底盘：跟随改编译期开关，不跟随支持手动自转

`cmd.h` 新增宏段，把「底盘是否跟随云台」变成显式开关：

```c
//#define CMD_CHASSIS_FOLLOWING     // 默认注释 = 不跟随
```

模式解析补上 `#else` 分支（`application/cmd.c:86-92`）。V2.0.0 里宏根本不存在、代码却硬写 `CMD_MODE_CHASSIS_FOLLOW`，等于**跟随永远开启**，而此时的跟随环读的是一个从未注册的 GM6020（§6.1#3），输出不可预测——这解释了上车前为什么必须先把它改成不跟随。

同时 `CMD_MODE_CHASSIS_NO_FOLLOW` 分支从「自转恒为 0」补成由 `ch0` 连续控制（`application/cmd.c:322-326`）：

```c
chassisCMD.chassis_rotate = cmd->chassis_rotate_speed * remote_ch.ch0 / (660.0f - cmd->remote_dead);
```

#### 四、PID：积分限幅改为钳制累积项

`modules/pid.c:130-134` 把积分限幅的作用对象从 `i_out` 改成 `i_term`：

```c
// V2.0.0：只钳 i_out，i_term 仍可无限累积
if(pid_instance->i_out > pid_instance->max_i) pid_instance->i_out = pid_instance->max_i;

// V2.1.0：直接钳累积项（等价于限制 i_out 的上限为 max_i）
if(pid_instance->i_term >  pid_instance->max_i / pid_instance->ki) ...
```

这正是 `modules/pid.h:53` 早就写明的隐患——「`max_i` 只限 `i_out`，不限制 `i_term` 累积」。改后长时间饱和再退饱和的滞后明显改善。

⚠️ 但引入了新约束：**`ki = 0` 时该钳位失效**（`max_i / 0 = inf`；若 `max_i` 也为 0 则得 `NaN`，比较恒假）。此时 `i_out ≡ 0` 无实际影响，但语义上应显式保护，见 §6.3#17。

另：去掉了 `pid.c` 文件头的 UTF-8 BOM，与其余源码统一。

#### 五、参数整定：上车实测后回改

| 项 | V2.0.0 | **V2.1.0** | 位置 | 方向 |
| --- | --- | --- | --- | --- |
| 底盘速度环 `kp` / `ki` | 450 / 7 | **400 / 5** | `chassis.c:93-94` | 降刚度，抑制轮速纹波 |
| 摩擦轮速度环 `kp` | 40 | **60** | `shoot.c:36` | 提刚度，转速更硬 |
| 拨盘速度环 `ki` / `max_i` | 5 / 6000 | **1 / 3000** | `shoot.c:59,61` | 弱积分，防过冲 |
| 摩擦轮目标转速 | 350 rpm | **80 rpm** | `cmd.c:479` | 回到可用射程 |
| 拨盘发弹频率 | 100 Hz | **30 Hz** | `cmd.c:480` | 回到可用射频 |
| 开火拨轮阈值 | 500 | **600** | `cmd.c:490` | 防误触 |
| `small_yaw_init`（小 yaw 机械中位） | 120 | **0** | `cmd.c:482` | 云台基准重标定 |
| `pitch_init`（pitch 机械中位） | 53 | **0** | `cmd.c:483` | 同上 |

几处变化的共同倾向：**积分项全面减弱**（底盘 ki 7→5、拨盘 ki 5→1、拨盘 max_i 6000→3000），这是实车出现「过冲 / 低频摆动」时的典型处理；摩擦轮 `kp` 反向提高，是因为摩擦轮只需要硬转速、不需要平滑。

#### 六、其它

- `modules/DJI_motor.h:15` 减速比宏补括号：`268.0f/17.0f` → `(268.0f/17.0f)`，消除预处理展开时的运算优先级隐患。
- `application/shoot.h:27-28` 给 `shoot_ok / shoot_error` 显式赋值（`0x01 / 0x00`）。
- **IMU 校准门禁被注释**（`application/cmd.c:554-559`）：V2.0.0 里这段是**启用**的，V2.1.0 主动注释掉了。合理推测是不想让底盘与发射在等 IMU 升温到 40 ℃ 的数十秒里被锁死；但这同时意味着云台可以在未标定状态下被使能，风险见 §6.1#5。

#### 本版修复清单

| # | 缺陷 | 影响 |
| --- | --- | --- |
| 1 | s1 拨上时模式字优先级位域恒为 0 | **整车失能**（不只发射机构） |
| 2 | 拨轮无条件触发发射 | 底盘模式下手误碰拨轮即开火 |
| 3 | 拨盘转速量纲错误（Hz 当 rpm） | 射频偏差约 6.7 倍 |
| 4 | 拨盘孔位数 8 → 9 | 射频标定错误 |
| 5 | 「仅摩擦轮」时拨盘不清零 | 切模式时拨盘续转 |
| 6 | 底盘跟随硬编码为开启 | 跟随环读到未注册电机，行为不可预测 |
| 7 | 不跟随模式自转恒 0 | 该模式无自转能力 |
| 8 | PID 积分限幅钳错对象 | 长时间饱和后退饱和滞后 |
| 9 | 减速比宏缺括号 | 展开优先级隐患 |

#### 遗留

- **云台仍未上车验证**（`gimbal.c` 本次未改动）。
- §6.1 中 **#1 小陀螺、#2 DM 三轴同 ID、#3 跟随环 GM6020、#4 yaw 修正锁存、#7 DM kd 丢位、#8/#9 缓冲区越界、#10 视觉开火不可达、#11 位语义相反** 均未修复。
- 连发（`workFlag == 3`）仍不下发摩擦轮目标，实操依赖「先开摩擦轮再连发」的顺序（§6.1#6）。

> 以上是 V2.1.0 收尾时的状态；其中 #2 三轴同 ID、#4 yaw 修正锁存、#5 门禁三项目前已在 V2.1.1 解决，见 §3.13。

### 3.13 2026-11-19 · V2.1.1：云台 pitch 上车验证

**里程碑**：继 V2.1.0 的底盘与发射机构之后，**云台 pitch 两轴完成上车验证**——big pitch 稳定保持抬头姿态、small pitch 能跟随遥控 pitch 指令双向运动、失能后能自行回零。云台「pitch 闭环从未在实车跑通过」的状态到此结束。

**验证范围**：仅 big pitch / small pitch 两轴。**yaw 本版主动不使能**（见第四节），因此云台整体仍不算验证通过。

#### 一、先让三台电机「各归各号」

V2.0.0 起云台三轴的 DM 配置是复制粘贴的产物：三份全是 `ID = 0x05`、`MST_ID = 0x01`、`&hcan1`（§6.1#2）。`DM_motor_pairInstance()` 按 ID 线性查找、返回首个匹配，于是三份 `setPidConfig` / `setFeedbcak` 全部落到第一个实例上，`DM_Motor_pidWork()` 也把三帧发往同一个 CAN ID —— 三轴里只有一台电机收得到指令。

| 轴 | V2.0.0 ~ V2.1.0 | **V2.1.1** | 总线 |
| --- | --- | --- | --- |
| yaw | `ID 0x05` / `MST 0x01` | **`0x01` / `0x11`** | CAN1 → **CAN2** |
| big pitch | 同上 | **`0x02` / `0x12`** | 同上 |
| small pitch | 同上 | **`0x03` / `0x13`** | 同上 |

`MST_ID` 是电机回传帧的 ID（`modules/DM_motor.c:136` 按它配对接收回调），所以「发送 ID 顺排 `0x0x`、回传 ID 顺排 `0x1x`」是一次把硬件拨码与软件表对齐的操作。总线整体从 CAN1 挪到 CAN2，与底盘电机分处两条总线。

同时按实测重设 MIT 帧的物理上限：pitch 两轴 `VMAX 10 → 30` rad/s、`TMAX 28 → 10` N·m；位置环 `maxout` 由 100 收到 **3.0 / 9.0** N·m。注意 DM 的 MIT 打包对超限帧是**整帧拒发**而不是限幅（`modules/DM_motor.c:198-203`）：旧配置 `maxout = 100` 是 `TMAX = 10` 的十倍，一旦输出越界，电机直接收不到这一帧；收到 3.0 / 9.0 之后，位置环的限幅才真正落在电机能接受的范围内。

#### 二、pitch 闭环的三处映射错误

这三处只有上车才会暴露——代码本身自洽，错的是「代码 ↔ 机械」的对应关系。

**1. 反馈读错轴**：small pitch 一直拿 `IMU.filter_pitch` 当位置反馈，但实车上该轴的角度变化落在 IMU 的 **roll** 上（安装方向与机体坐标不重合）。位置环测的因此是另一个轴的角度，闭环实际处于开环甚至正反馈。V2.1.1 两处调用（含回零路径）全部改为 `filter_roll`（`application/gimbal.c:185,221`）。

**2. 目标符号相反**：`cmd.pitch` 以「抬头为正」，而电机侧的正方向与「抬头」相反（实车确认）。V2.1.1 在 `application/gimbal.c:216` 取反：

```c
gimbal->data.smallPitch_angle = -cmd.pitch * GIMBAL_DEG_TO_RAD;
```

**3. 量程与零点对不上**：`pitchAngle` 仍是 53° ± 20°，而 `pitch_init` 已在 V2.1.0 改成 0，限幅落在 33°~73° 这段与机械零点无关的区间。V2.1.1 改成 **±60°**（`application/cmd.c:489-490`），与零点一致。

三处改完，「遥控推杆 → `cmd` 限幅 → 电机目标角」才第一次同向、同量纲。

#### 三、big pitch 从 90° 收到 86°

`big pitch` 的目标此前恒为 `π/2`（90°），是纸面值；实车上 90° 会顶到结构限位。V2.1.1 改为 **86°**（`application/gimbal.c:211,215`），留 4° 余量。这是本版唯一按机械实测回改的数值，其余都是逻辑修正。

#### 四、使能链路：云台不再「跟着遥控器一起上电」

V2.1.0 的 `cmd_remoteControl()` 一进遥控分支就把 `gimbalCMD.workFlag` 置 1，等于只要 s1 不在 OFF 档云台就使能——调试 pitch 时无法单独断电，任何档位切换都会连带云台动作。

V2.1.1 改成默认 0、只在 s2 拨中（`CMD_MODE_GIMBAL_ON`）置 1（`application/cmd.c:298,312-316`）：

```c
gimbalCMD.workFlag = 0;
...
else if((*cmd_mode & 0x00F0) == CMD_MODE_GIMBAL_ON)
  gimbalCMD.workFlag = 1;
```

配套在 s2 拨中分支补写云台位域（`application/cmd.c:93`）：`cmd_mode = (cmd_mode & 0xFF0F) | CMD_MODE_GIMBAL_ON;`。此前该分支只写底盘位域 `0x000F`，云台位域恒为 0，上面的判断永远不成立。

另外 `gimbal_enable()` 里的 yaw 由 `enable` 改成 `disable`（`application/gimbal.c:139`）：本版只验证 pitch 两轴，yaw 不参与，避免云台在无人看管时自己转。`gimbal_disable()` 仍是三轴全发。

#### 五、掩码写错半字节：`0xFFF0` → `0xFF0F`

模式字的位域划分是 `0xF000 模式 | 0x0F00 发射 | 0x00F0 云台 | 0x000F 底盘`（`application/cmd.h:69`）。s2 拨上（小陀螺）分支原本用 `cmd_mode & 0xFFF0` 清位，掩掉的是**底盘**位域，该清的**云台**位域反而留着：

```c
// V2.1.0：清错位域
cmd_mode = (cmd_mode_e)((cmd_mode & 0xFFF0) | CMD_MODE_TOP);
// V2.1.1
cmd_mode = (cmd_mode_e)((cmd_mode & 0xFF0F) | CMD_MODE_TOP);
```

⚠️ 这条修正**并没有救活小陀螺**。`s1` 分支是整字赋值（`cmd_mode = CMD_MODE_SHOOT_ON | CMD_MODE_REMOTE` → `0x1100`），底盘位域每拍都被重置成 0；`cmd_remoteControl()` 里 `(cmd_mode & 0x000F) == CMD_MODE_OFF` 依然成立，`chassisCMD.workFlag` 照样被清 0。`top_speed` 也仍然没有消费者（`application/chassis.c:240` 整段注释）。§6.1#1 只是掩码语义变对了，两个真正的成因一个都没动。

#### 六、失能判定：量纲修正，以及一条被摘掉的轴

`GIMBAL_DISABLE_RANGE` 在 `application/gimbal.h:16` 标的是 **rad**（0.5），但实际语义是 **deg**。V2.1.0 直接拿它和编码器 rad 比较，等效判定范围 ±28.6°，「三轴都回零位」形同虚设；V2.1.1 统一乘 `GIMBAL_DEG_TO_RAD`（`application/gimbal.c:189,196`），判定收紧到 **±0.5°**。

⚠️ 但 yaw 从使能列表摘掉之后，失能流程出现一条走不通的路：判断是串行的 `else if` 链，且**先判 yaw**（`application/gimbal.c:189`）。yaw 不再使能、位置不会回零，只要它停在 ±0.5° 之外，`gimbal_disable()` 就永远轮不到，`workStatus` 会一直报 1。挂 yaw 之前必须把未使能轴从判定里跳过——已列入 §6.1#12。

#### 七、IMU 校准门禁恢复

V2.1.0 为了不让底盘与发射在等 IMU 升温的数十秒里被锁死，把 `IMU_isCalibrated()` 判断整段注释（§6.1#5）。V2.1.1 重新启用（`application/cmd.c:558-562`）：

```c
if(IMU_isCalibrated() == 0)
{
  cmd_all_disable();
  return;
}
```

代价是上电后整车锁定数十秒；收益是 §6.1#4 一并消失——`calib_applied` 现在只在门禁放行之后才执行，`IMU_setYawOffset()` 读到的是**校准完成时**的 yaw 编码器，修正量第一次有意义。

#### 八、观测量跟着验证对象走

`serialTask` 的双列 CSV 从底盘切到云台（`RTOSTask/robotTask.c:215-219`）：

```c
DM_motor_getData(0x2, &big_pitch);
DM_motor_getData(0x3, &small_pitch);
Serial_Printf(&huart6,"%.6f, %.6f\n", small_pitch.speed, big_pitch.position);
```

左列 small pitch 实测**转速**、右列 big pitch 实测**位置**，5 ms 一行。和 V2.1.0 调底盘时是同一套方法：先能看见，再谈调参。缺点是两列是两个物理量、也没有对应目标值——下一步要看 pitch 跟随误差，应改成「目标角, 实测角」。

#### 九、温控：去掉积分

IMU 加热 PID `kp 0.20 → 0.10`、`ki 0.0032 → 0`（`RTOSTask/robotTask.c:75-76`）。升温是单向过程，积分只会在接近目标前把占空比顶到饱和，容易出现温度过冲与反复通断；只留 P 之后通断更平缓。

#### 本版修复清单

| # | 缺陷 | 影响 | 位置 |
| --- | --- | --- | --- |
| 1 | 云台三轴 DM 同 ID、同总线 | 三份配置指向同一台电机，另两轴收不到目标 | `gimbal.c:27,62,97` |
| 2 | small pitch 位置反馈取 `filter_pitch` | 闭环读错轴，pitch 不收敛 | `gimbal.c:185,221` |
| 3 | pitch 目标符号与机械方向相反 | 推杆方向反了 | `gimbal.c:216` |
| 4 | pitch 量程仍是 53°±20°，与零点不符 | 限幅区间偏离机械零点 | `cmd.c:489-490` |
| 5 | big pitch 目标 90° 顶结构限位 | 使能时顶死结构 | `gimbal.c:211,215` |
| 6 | 遥控模式下云台无条件使能 | 无法单独断电，切档连带云台动作 | `cmd.c:298,315` |
| 7 | s2 拨上掩错位域（清底盘、留云台） | 模式组合切换时位域脏 | `cmd.c:78` |
| 8 | 失能阈值把 deg 宏当 rad 用 | 判定范围 ±28.6°，回零判定失效 | `gimbal.c:189,196` |
| 9 | 位置环 `maxout` 100 远超 `TMAX` | 输出越界时 MIT 帧整帧被拒发，力矩并未被限幅 | `gimbal.c:88,123` |
| 10 | IMU 校准门禁被注释 | 未校准即闭环，云台甩头；yaw 修正量错 | `cmd.c:558-562` |
| 11 | 温控积分饱和 | 升温过冲、通断振荡 | `robotTask.c:75-76` |

#### 遗留

- **yaw 未验证**，且失能流程卡在 yaw（§6.1#12）——挂 yaw 之前必须先改这里。
- **小陀螺仍不工作**：§6.1#1 的两个成因（底盘位域被 s1 整字清零、`top_speed` 无消费者）都还在。
- **§6.1 其余未修**：#3、#6、#7、#8、#9、#10、#11。
- **pitch 参数是手调值**：big pitch `kp = 6`、small pitch `kp = 22` 来自上车试凑，尚无阶跃 / 频响数据支撑，建议按 `.analysis_yaw/` 的方法补一份辨识记录（big pitch 已在 V2.1.2 改为 `kp = 16` / `maxout = 5 N·m`，见 §3.14）。
- **yaw 目标角没有 ±π 限幅**：`cmd->yawAngle` 在 `cmd_init()` 里定义了却从未被使用（`cmd.c:487-488`），`small_yaw` 由遥控 / 视觉累加；一旦超过 `PMAX = π`，`DM_motor_sendMIT()` 会整帧拒发（`DM_motor.c:198-203`）。挂 yaw 之前必须补。
- **本版新增文档债**：`gimbal.h:16`（`GIMBAL_DISABLE_RANGE` 仍标 rad）、`gimbal.h:28`（big pitch 仍写「固定 π/2」）、`gimbal.c:17`（仍写「当前均为 0x05/0x01」）、`robotTask.c:218`（取了 `IMU` 未使用）。
- **发射机构本版未改逻辑**（`shoot.c` 只加了注释），V2.1.0 的结论继续有效。

### 3.14 2026-11-20 · V2.1.2：云台 big pitch 参数调整

**里程碑**：V2.1.1 把 pitch 闭环跑通之后，本版**只调参数、不动结构**——big pitch 的位置环明显加硬，抬头角再抬 2°，重复出现的角度字面量收成一个宏。small pitch 与 yaw 未动。

**改动文件**：`gimbal.c` / `gimbal.h`（主体）、`robotTask.c`（温控）、`DM_motor.c`（缩进，无语义）。

#### 一、big pitch 位置环加硬

| 项 | V2.1.1 | **V2.1.2** | 位置 |
| --- | --- | --- | --- |
| 位置环 `kp` | 6.0 | **16.0** | `gimbal.c:84` |
| 位置环 `maxout` | 3.0 N·m | **5.0 N·m** | `gimbal.c:88` |
| 速度环 `ki` | 0.05 | **0.02** | `gimbal.c:74` |
| 速度环 `max_i` | 4.0 | **1.5** | `gimbal.c:76` |

- **kp 6 → 16**：同样的角度偏差（rad）产生约 2.7 倍的托举力矩，抬头姿态对底盘反扭、加减速惯性与云台自重更「硬」。位置环 `kd` 仍为 0，没有任何阻尼项配合——这是「先加刚度、再看抖动」的调法，不是定稿。
- **maxout 3 → 5 N·m**：`kp` 提高后若不动限幅，偏差超过 `3/16 ≈ 0.19 rad`（10.7°）就饱和；放到 5 N·m 后饱和点推到 `0.31 rad`（17.9°），同时仍只有 `TMAX = 10 N·m` 的一半。超过 `TMAX` 的 MIT 帧会被整帧拒发（§3.13 一），5 N·m 留了安全余量。
- **速度环 `ki` / `max_i` 减半**：这条速度环是给小陀螺工况准备的，当前没有小陀螺输入，积分只会在起停时累积；`ki 0.05 → 0.02`、`max_i 4.0 → 1.5` 与 V2.1.1「积分全面减弱」的倾向一致。

#### 二、抬头角 86° → 88°，并收成宏

```c
// application/gimbal.h:18
#define GIMBAL_ENABLE_BIGPITCH_ANGLE    88.0f * GIMBAL_DEG_TO_RAD
```

V2.1.1 的 86° 是在「90° 会顶结构限位」下留 4° 余量的保守值；本版再抬 2°，余量压到 2°。原来 `86.0f * GIMBAL_DEG_TO_RAD` 在 `gimbal.c` 写了两遍（使能沿、每拍目标），现在两处都用宏（`gimbal.c:211,215`），以后再调抬头角只改一行。

⚠️ 宏没加括号。`88.0f * GIMBAL_DEG_TO_RAD` 单独出现时正确；一旦写成 `x / GIMBAL_ENABLE_BIGPITCH_ANGLE`，会展开成 `x / 88.0f * DEG2RAD`，量纲就错了——与 V2.1.0 修过的减速比宏是同一类问题（§3.12 六）。已记入 §6.3#23。

#### 三、温控：增益减半，上限放到 1.2

`kp 0.10 → 0.05`、`maxout 0.9 → 1.2`（`robotTask.c:75,79`），`ki` 保持 0。

- `kp` 减半：升温段占空比上升更缓，配合 V2.1.1 去积分，过冲进一步收敛；
- `maxout` 1.2 的本意是**让升温段维持满占空比**：输出为 `0.05 × (40 − T)`，温度低于 20 ℃ 就已超过 1.0，低于 16 ℃ 才顶到 1.2。按设计意图，这两段都应等价于「满功率」。

⚠️ 但实际不是：`pwm_dutyCycle()` 不钳位，`ccr = (uint16_t)(percent × ARR)`，TIM10 的 `ARR = 65535`。占空比一旦越过 1.0 就开始回绕（取低 16 位）——`p = 1.0005` 得 `ccr = 31`（0.05%），`p = 1.2` 得 `13 106`（20%）。也就是说**环境温度刚跌破 20 ℃，加热功率就从 100% 掉到接近 0**，再往下降也只是在 0~20% 之间摆动。后果是升温极慢、`IMU_isCalibrated()` 迟迟不置位，整车被门禁卡住（§3.13 七）。要么在 `pwm_dutyCycle()` 里 clamp 到 [0, 1]，要么把 `maxout` 收回 1.0。已记入 §6.3#22。

#### 四、DM_motor.c：只是缩进

`DM_Motor_MITcontrol()` 里 `if(...)` 的缩进由 6 空格改为 4 空格，无语义变化；该文件在最后一次构建之后才改动，未参与编译。

本版改动全是编译期常量与缩进，**Code / RO-data 与 V2.1.1 完全相同**（57 112 B / 4 196 B），只是重新链接了一次。

#### 本版变更清单

| # | 项 | V2.1.1 | **V2.1.2** | 位置 |
| --- | --- | --- | --- | --- |
| 1 | big pitch 位置环 `kp` | 6.0 | **16.0** | `gimbal.c:84` |
| 2 | big pitch 位置环 `maxout` | 3.0 N·m | **5.0 N·m** | `gimbal.c:88` |
| 3 | big pitch 速度环 `ki` | 0.05 | **0.02** | `gimbal.c:74` |
| 4 | big pitch 速度环 `max_i` | 4.0 | **1.5** | `gimbal.c:76` |
| 5 | big pitch 抬头角 | 86° | **88°**（宏 `GIMBAL_ENABLE_BIGPITCH_ANGLE`） | `gimbal.h:18` |
| 6 | 温控 `kp` | 0.10 | **0.05** | `robotTask.c:75` |
| 7 | 温控 `maxout` | 0.9 | **1.2** | `robotTask.c:79` |

#### 遗留

- **pitch 参数仍无辨识数据**：`kp 16 / maxout 5` 是上车试出来的，没有阶跃 / 频响记录；`kd = 0` 意味着加硬之后没有任何阻尼，若出现高频抖动，第一反应应是把 `kp` 退回，而不是加滤波。
- **温控 `maxout > 1` 与未钳位的 `pwm_dutyCycle()` 冲突**（§6.3#22）——环境温度低于 20 ℃ 时加热功率回绕到 0~20%，升温变慢会连带卡住 IMU 校准门禁。
- **新宏缺括号**（§6.3#23）。
- **yaw 未验证**、§6.1#12（失能流程卡在 yaw）、§6.1#1（小陀螺）等上一版遗留均未变化。→ **V3.0.0 已全部解决**（§3.15）。

---

### 3.15 2026-11-29 · V3.0.0：yaw / 小陀螺 / 底盘跟随验证 + 键鼠实装

**里程碑**：三项遗留验证一次过——**云台 yaw 闭环**、**小陀螺**、**底盘跟随**；同时把 `cmd_keyboardControl()` 从空函数补成完整实现（WASD 位移、鼠标云台、Q 抬头低头、Shift 小陀螺）。这是云台三轴首次全部闭环可用。

**改动文件**：`cmd.c` / `gimbal.c` / `chassis.c`（主体）、`DM_motor.c/.h`（PVM + 反馈滤波）、`robotTask.c`（任务分发）、`pid.c`、`remote.h`、`vision.h`。

#### 一、云台 yaw 闭环（验证通过）

| 项 | V2.1.2 | **V3.0.0** | 位置 |
| --- | --- | --- | --- |
| yaw 位置环 `kp` | 10（未验证） | **14.0** | `gimbal.c:50` |
| yaw 位置环 `kd` | 400 | **80.0** | `gimbal.c:52` |
| yaw 位置环 `maxout` | 10 | 10.0 | `gimbal.c:54` |
| yaw 速度环 `kp` | 0.5 | **1.1** | `gimbal.c:39` |
| yaw 速度环 `ki` | 0.05 | **0.005** | `gimbal.c:40` |
| yaw 速度环 `max_i` | 0.5 | **0.1** | `gimbal.c:42` |
| yaw 速度环 `maxout` | 10 | **8.0** | `gimbal.c:43` |
| yaw 速度反馈来源 | 编码器 `yaw_data.speed` | **IMU 陀螺 `-IMU.gyro_z`** | `gimbal.c:235` |

**验证结论（两轮上车数据）**：

| 轮次 | 参数 | 现象 |
| --- | --- | --- |
| yaw1（11-26） | kp10 / kd400 / 速度 0.5 | 1.75 Hz **等幅振荡** ±2.5°（ζ≈0.01）；0.76° 指令阶跃打出 5.3 rad/s 的 D kick，力矩撞 ±10 N·m |
| yaw2（11-27） | kp16 / kd80 / 速度 1.1 | 静止抖动 **0.0067°**（原 0.19°）、静差 **−0.12°**（原 −0.5°）、**无自激**；大扰动后 3.1 Hz 余振 ζ≈0.01（遗留） |

- **kd 400→80 是止振关键**：D 项每 1° 阶跃的速度指令从 5.3 rad/s 降到 1.06 rad/s，高频放大量降 5 倍，±10 N·m 抖振消失；
- kp 10→16→**14**：静差随刚度下降，但闭环模态频率近似 ∝ kp（1.75 Hz@10 → 3.1 Hz@16），纯提 kp 只把余振推高不加阻尼，最终定在 14；
- 速度反馈改 IMU 陀螺：陀螺无量化台阶、无减速器回差，比 12 位编码器差分干净；
- 分析过程与图见 `调参数据/yaw1分析/`、`调参数据/yaw2分析/`、`docs/DM_motor代码审查.md`。

**遗留**：3.1 Hz 余振 ζ≈0.01——根因是内外环带宽仍是 1:1（内环 1.1/0.07≈2.5 Hz，外环 kp14≈2.2 Hz），下一步应把内环 `kp` 提到 1.6 或把位置环降到 10~12。

#### 二、小陀螺（验证通过）

| 项 | V2.1.1 | **V3.0.0** | 位置 |
| --- | --- | --- | --- |
| 小陀螺目标转速 `top_rotate_speed` | 0.5（未生效） | **5.0** | `cmd.c:566` |
| 限幅 `chassis_top_speed` | 5.0 | 5.0 | `cmd.c:568` |
| 指令下发 | `workFlag=2` + `top_speed` | 同上 | `cmd.c:334` |
| 底盘消费 | ❌ 只读 `chassis_rotate` | ✅ `workFlag==2` 时 `rotate = cmd.top_speed` | `chassis.c:239` |

修掉了 §6.1#1 的两个叠加原因：① 底盘命令分支改为按位掩码判断，不再被 `OFF` 分支覆写 `workFlag`；② `chassis_work()` 现在真正消费 `top_speed`。实测小陀螺可正常旋转（5 rad/s）。

**遗留**：`top_speed` 仍是常量，不随摇杆变化，也没有软启动（0→5 rad/s 是阶跃）。

#### 三、底盘跟随（验证通过）

| 项 | V2.1.1 | **V3.0.0** | 位置 |
| --- | --- | --- | --- |
| 跟随环 `kp` | 0.1 | **8.0** | `cmd.c:590` |
| 跟随环 `maxout` | 10 | **5.0**（rad/s） | `cmd.c:594` |
| 死区 | 3° | 3° | `cmd.c:236` |
| yaw 角来源 | ❌ 未注册的 GM6020 | ✅ DM yaw 编码器 `DM_motor_getData(0x01)` | `cmd.c:233` |
| 输出符号 | 正 | **取负**（`-pid_chassisFollow.output`） | `cmd.c:250` |

§6.1#3「跟随环读不到 yaw 编码器」随之一并修复。

#### 四、底盘解算修正

| 项 | V2.1.2 | **V3.0.0** | 位置 |
| --- | --- | --- | --- |
| 轮径 `tyre_radius` | 78.9 mm | **72.0 mm**（实测） | `chassis.c:76` |
| 速度环 `kp` | 400 | **350** | `chassis.c:92` |
| 四轮混控符号 | `+f +t +r` … | **`-f +t +r` 起**（按实车前进方向修正） | `chassis.c:50-53` |
| 姿态角 | `cmd.angle` | **`-cmd.angle`** | `chassis.c:218` |
| 自转 | `chassis->rotate = cmd.chassis_rotate`（无条件） | 按 `workFlag` 分支：模式 1 取负、模式 2 用 `top_speed` | `chassis.c:231,239` |

#### 五、键鼠控制（实装）

`s1` 拨下进入 `CMD_MODE_KEYBOARD`（`cmd.c:69`），`cmd_keyboardControl()` 补齐（`cmd.c:499-554`）：

| 输入 | 动作 | 参数 | 位置 |
| --- | --- | --- | --- |
| W / S | 前进 / 后退 | `keyboard_moveSpeed = 0.3 m/s` | `cmd.c:513` |
| A / D | 左 / 右横移 | 同上 | `cmd.c:514` |
| 鼠标 X | yaw 增量 | `keyboard_rotateSpeed = 0.005 /拍` | `cmd.c:519` |
| 鼠标 Y | pitch 增量 | 同上 | `cmd.c:520` |
| Q | 抬头 / 低头切换（5 拍消抖） | — | `cmd.c:523-537` |
| Shift | 小陀螺 | `top_rotate_speed = 5.0` | `cmd.c:540-544` |
| — | 底盘跟随 | 复用 `cmd_chassisFollowMode()` | `cmd.c:516` |

键鼠数据来自 DR16 18 字节帧里的 client 位段（`remote.h:36-51`），本版起被真正消费。

#### 六、big pitch 位置速度模式（实验，未验证）

`big pitch` 改为 `control_mode = DM_PVM`（`gimbal.c:65`），`gimbal_work()` 每周期下发 `setPVMconfig(88°, 3 rad/s)`（`gimbal.c:240`），`motorTask` 同时调用 `DM_Motor_pidWork()` 与 `DM_Motor_PVMcontrol()`（`robotTask.c:144,146`）。

⚠️ 该链路目前只做到「帧发得出去」，还差：模式写入/校验、本地 `control_mode` 同步、`pidWork` 发送循环的模式判断、PVM 参数校验。**当前状态：未验证**，详见 `docs/DM_motor代码审查.md` 第五节。

#### 七、DM_motor 反馈滤波（实验）

新增 `feedback_alpha`（`DM_motor.c:176-180`，CAN 回调内一阶低通，位置与速度共用一个系数）：

| 轴 | feedback_alpha |
| --- | --- |
| yaw | 0.0（不滤） |
| big pitch | **0.8** |
| small pitch | 0.0 |

结论：**滤波加在反馈通道里等于往环里串滞后**，α=0.8 在 3 Hz 处约 −10° 相位，而 big pitch 位置环 `kd = 0` 没有阻尼可抵，观察到的现象是「加滤波后振荡更严重」。详见 `调参数据/yaw_speed_feedback分析/alpha计算.md`。

#### 本版变更清单

| # | 项 | V2.1.2 | **V3.0.0** | 位置 |
| --- | --- | --- | --- | --- |
| 1 | yaw 位置环 kp / kd | 10 / 400 | **14 / 80** | `gimbal.c:50,52` |
| 2 | yaw 速度环 kp / ki / max_i / maxout | 0.5 / 0.05 / 0.5 / 10 | **1.1 / 0.005 / 0.1 / 8** | `gimbal.c:39-43` |
| 3 | yaw 速度反馈 | 编码器 | **IMU 陀螺** | `gimbal.c:235` |
| 4 | 小陀螺目标转速 | 0.5 | **5.0** | `cmd.c:566` |
| 5 | 小陀螺消费路径 | 无 | **`rotate = cmd.top_speed`** | `chassis.c:239` |
| 6 | 跟随环 kp / maxout | 0.1 / 10 | **8.0 / 5.0** | `cmd.c:590,594` |
| 7 | 跟随环 yaw 来源 | 未注册 GM6020 | **DM yaw 编码器** | `cmd.c:233` |
| 8 | 键鼠控制 | 空函数 | **实装（WASD/鼠标/Q/Shift）** | `cmd.c:499-554` |
| 9 | 底盘轮径 / 速度环 kp | 78.9 / 400 | **72.0 / 350** | `chassis.c:76,92` |
| 10 | 底盘混控符号 / 姿态角符号 | 旧 | **修正** | `chassis.c:50-53,218` |
| 11 | big pitch 控制方式 | MIT（MCU 闭环） | **PVM（实验）** | `gimbal.c:65,240` |
| 12 | DM 反馈滤波 | 无 | **feedback_alpha（实验）** | `DM_motor.c:176-180` |

#### 遗留

- **big pitch PVM 未验证**：模式、本地状态、发送分发这条链还没接完（`docs/DM_motor代码审查.md` §5.6 有排查顺序）；
- **yaw 3.1 Hz 余振** ζ≈0.01，需把内外环带宽拉开；
- **位置环/速度环参数仍是手调值**，没有阶跃/频响辨识；
- **DM_motor 的 P0 缺陷未修**：`DM_instance[idx]` 空指针、发送前不做 NaN/负值校验、单轴失败全轴停发；
- **键鼠未单独记录验收数据**；
- **视觉模式**未接、发射机构单发未实现（§6.2）。

---

### 3.16 2026-11-30 ~ 12-07 · V3.0.1：数据定案 + 四路代码审查

> **本版性质**：不新增整车功能。做的是把 V3.0.0 之前"靠现象调"的部分，用**日志数据**和**代码审查**逐条坐实；同期把 small pitch 的重力前馈接通并用新采的静态数据标定。**前馈与参数改动均未上车验证**。

#### 一、三份调参数据的定案

三份原始日志与相应分析分别放在 `调参数据/yaw1分析/`、`调参数据/yaw2分析/`、`调参数据/yaw_speed_feedback分析/`。

| 数据集 | 现象 | 定量结论 | 落点 |
| --- | --- | --- | --- |
| `yaw1.csv` | 静止自激，±2.5°，25% 超调，力矩在 ±10 N·m 之间打满 | **1.75 Hz 极限环**，ζ≈0.01。根因是位置环 `kp` 与速度环带宽比接近 **1:1**，加上 `kd=400` 无滤波 + 误差微分突跳（目标阶跃时 D 项瞬时打满）+ 速度环 `ki` 过大（`max_i` 在 20 ms 内饱和） | 改法即 V3.0.0 参数：`kd 400→80`、速度环 `1.1 / 0.005 / 0.1` |
| `yaw2.csv` | 静止 std 0.0067°，3.2° 扰动后长余振 | **3.1 Hz 余振，ζ≈0.013**。余振频率随 `kp` 线性变化 ⇒ 是**回路模态**，不是机械谐振 | 建议 `kp 12 / kd 130` + `i_separation` + `d_onMeasurement`，速度环 `kp 1.6`、`max_i 0.5`（**未实装**） |
| `yaw_speed_feedback1.csv` | 给速度反馈加滤波后振荡更严重 | 静态速度反馈 σ=0.00801 rad/s（12 位 LSB = 0.014652），白噪声。一阶低通 `α=0.8` 在 2 ms 下对应 fc≈17.8 Hz，**3.1 Hz 处只衰减 0.13 dB，却引入 −9.9° 相位**；而 D 项在 3.1 Hz 只能提供 +11° 相位，被吃掉 9.9° 后净剩 1° | 解释成立；`α=0.8` 只适用于**环外**观测，不能放进环内（big pitch 现为 0.8，见 §6.3#27） |

> 方法论：日志采样率由遥控指令的阶梯图案反推为 **≈6 ms/点（167 Hz）**（1:1 与 1:2 两种比例、1.5× 的 4 ms 指令周期）。环路频率 ∝ `kp` 这一条，是区分"回路模态"与"机械谐振"最省事的判据，建议以后固化成流程。

#### 二、DM 电机与 PVM（位置速度模式）

排查"电机改成 PVM 后下发指令无响应"，定位到链路三个断点（详见 `docs/DM_motor代码审查.md` §五）：

1. **`DM_Motor_mode()` 用错下标**：`DM_instance[idx]->ID`（`idx` 是**实例总数**，指向表尾之后），注册 3 台时 `DM_instance[3] == NULL` → **HardFault**；且该函数不更新本地 `control_mode`；
2. **`DM_motor_init()` 从不写 `REG_CTRL_MODE(0x0A)`**：模式只存在于电机内部，固件不掌握；
3. **`DM_Motor_pidWork()` 的发送循环不判 `control_mode`**：PVM 电机会同时收到 `ID` 的 MIT 帧与 `0x100+ID` 的 PVM 帧。

配套结论：PVM 帧里的 `vel` 是**电机内部位置环的速度前馈/限幅**，不是"以该速度转动"；要纯速度控制应用速度模式（CTRL_MODE=3，帧 ID `0x200+ID`），工程里尚未实现。

#### 三、视觉 / USB / USART6 通信

| 对象 | 结论 |
| --- | --- |
| `vision.c` 接收缓冲 | `uint8_t a[40]` + **无界 `memcpy`**（`vision.c:17`，在任何校验之前执行）→ 一个 64 字节包就越界 24 字节。且 `a` 全文**无任何读取点**，是纯冗余 → 建议直接删 |
| `protocol.c` 解包 | 不校验 `data_len`（`protocol.c:65`）；`len = 9 + data_len` 在 `uint16_t` 下会**回绕**（65535→8），CRC 能通过而 `memcpy` 达 65 KB。另 map 显示 `protocol_rx`(40 B) 与 `tx_array`(22 B) **在 .bss 里紧邻**（0x200005F4 / 0x2000061C），溢出会直接改写待发缓冲 |
| USB 枚举 | 原 `MX_USB_DEVICE_Init()` 在 `defaultTask`（512 B 栈）里、且在 `robot_init()` 之后执行；已提前到 `main()`，`StartDefaultTask` 清空为 `osDelay(1)` |
| USART6 调试口 | `HAL_UART_Transmit` 与 `vsnprintf` 的返回值都被丢弃，"没发出去"与"发出去是空"无法区分。定性结论：`"%.6f, %.6f\n"` 的字符集是 `0x30-0x39 / 0x2E / 0x2C / 0x20 / 0x0D / 0x0A`，**不含 0x00**；USB CDC 侧帧首固定 `0x11`——两条发送路径都产生不了连续 0x00，线上全 0x00 只能来自接线 / 极性 / 波特率失配。已给出 `0x55 0xAA` 图样自检法 |
| 空闲态帧内容 | 云台失能时 `cmd_id = 0`、`yaw≈0`（连续角从 0 起）、`pitch≈0`（放平）、`free_data` 恒 0 → USB 帧 21 字节中 **16 字节是 0x00**，属正常现象而非故障 |

#### 四、前馈链路（`modules/feedforward.c`）

`feedforward` 已取代旧的 `feedback.c`（后者全工程无调用点），当前只有重力补偿一种模式。审查时输出恒为 0，**随后已按 `调参数据/smallYaw_horizen_torque1.csv` 标定并接通**（`horizon_torque = -0.23057`）。仍存在的问题：

1. **仍在用目标角算重力矩**（`gimbal.c:24` 传 `-gimbal->data.smallPitch_angle`）——它是 `cmd.pitch` 换算来的**目标**，且零点是机械中位而非水平面。用目标角等价开环前馈：打杆瞬间前馈突跳、机械臂未动，多余力矩直接变成超调；
2. **改到一半的痕迹**：`gimbal.c:21-22` 已经把实际姿态角算出来了 `float angle = IMU_data.filter_roll * GIMBAL_DEG_TO_RAD;`，**但下面那行没用它**，`angle` 是死变量（AC5 会报 #550-D）。显然是"换成实际角"改了一半；
3. **命名与实际接线错位**：`smallYaw_ff` / `smallYaw_ff_id` 是 smallYaw 的名字，实际挂在 **`small_pitch_motor.pid_speed`** 上、输入是 smallPitch 角（函数已改名为 `gimbal_smallPitch_feedforward`，结构体成员名还没改）；
4. **死区分支会丢掉前馈**（`pid.c:142-145`，`|error| <= dead` 时 `output = last_output`，`f_out` 不参与）→ 稳态（误差≈0）时重力补偿被冻结，而这正是它唯一有用的工况。当前 `dead` 全为 0 才未暴露。

另：`feedforward_mode_e` 只有一个枚举值，`mode` 检查恒真；`feedforward_init()` 无 `malloc` / `idx` 越界检查。前馈无独立限幅，`horizon_torque` 直接受速度环 `maxout = 10 N·m` 约束。建议的正确形态见 §5.6.1。

#### 五、本版改动清单

| # | 项 | 位置 | 说明 |
| --- | --- | --- | --- |
| 1 | **USB 初始化时机** | `Core/Src/main.c:117` | 从 `StartDefaultTask`（512 B 栈）移到 `main()`，且在 `robot_init()` 之前 |
| 2 | `StartDefaultTask` 清空 | `Core/Src/freertos.c:214-224` | 只留 `osDelay(1)`，不再承担外设初始化 |
| 3 | **前馈接通并标定** | `gimbal.c:121,148` | `horizon_torque = -0.23057`（由 `调参数据/smallYaw_horizen_torque1.csv` 标定），挂 `small_pitch_motor.pid_speed.feedforward_f`；函数改名为 `gimbal_smallPitch_feedforward` |
| 4 | small pitch 参数 | `gimbal.c:137-161` | 速度 `max_i 1.0 → 0.20`；位置 `kp 22 → 25`、`maxout 9 → 12`、`pid_mode i_separation → normal`；`feedback_alpha 0.0 → 0.4` |
| 5 | big pitch 失能角 | `gimbal.c:259` | `5° → 3°` |
| 6 | `Serial_Printf` 改有界 | `bsp/serial.c:79` | `vsprintf` → `vsnprintf`；但 `vsnprintf` 与 `HAL_UART_Transmit` 的**返回值仍未检查**，属半修，见 §3.16 三 |
| 7 | `feedback` → `feedforward` | `modules/` | 删除 `feedback.c/.h`（无调用点），新增 `feedforward.c/.h` |
| 8 | 审查报告 | `docs/`、`调参数据/` | 新增 `docs/视觉通信代码审查.md`、`调参数据/smallYaw_horizen_torque1.csv` |

#### 六、遗留

- 以上全部结论**未经上车验证**；
- 前馈四项（§6.3#29~#32）、通信两处无界拷贝（§6.1#8/#9）、DM 的 P0/P1（§6.3#16/#24/#25/#26）均**只定位未修**；
- USART6 调试口问题只完成定性，**尚未确认真实成因**（接线 / 极性 / 波特率三者之一）。

---

### 3.17 2026-12-08 ~ 12-12 · V3.0.2：message_center + 前馈改型 + 摩擦轮改参

> **本版性质**：V3.0.1 是"审查"，这一版开始按审查结论动手改控制。三处改动互不相干，**都没有上车验证**。

#### 一、新增 `application/message_center`（统一数据出口）

```
void* MC_getData(MC_dataType_e type);      // 13 个类型，见 MC_dataType_e
```

按 `chassis_init()` / `gimbal_init()` / `shoot_init()` 注册的 ID 与 CAN 口转发反馈快照：

| 类型 | 来源 | ID / CAN | 返回 |
| --- | --- | --- | --- |
| `MC_chassisMotor_1~4` | M3508 ×4 | `0x01~0x04` / CAN1（左上/左下/右下/右上） | `DJI_motor_rxData_s*` |
| `MC_gimbalMotor_yaw` | DM | `0x01` / CAN1 | `DM_motor_rxData_s*` |
| `MC_gimbalMotor_smallPitch` | DM | `0x03` / CAN2 | `DM_motor_rxData_s*` |
| `MC_gimbalMotor_bigPitch` | DM | `0x02` / CAN2 | `DM_motor_rxData_s*` |
| `MC_shootMotor_fric_l / fric_r / dial` | M3508 / M3508 / M2006 | `0x03` / `0x04` / `0x02`，均 CAN2 | `DJI_motor_rxData_s*` |
| `MC_IMU` / `MC_remote` / `MC_vision` | — | — | `IMU_data_s*` / `remote_data_s*` / `vision_rx_s*` |

- 各分支用**独立 `static` 缓冲**，返回指针在下一次同类型调用前有效；
- 未判 `*_getData()` 返回值：电机未注册 / 遥控离线时返回的是**全 0 的旧缓冲**，调用方拿不到有效性信息；
- **已接入**：`cmd.c` 8 处、`gimbal.c` 4 处、`shoot.c` 2 处、`RTOSTask/robotTask.c` 5 处，合计 19 处；application 层与 `serialTask` 都不再直接调用 `DJI_motor_getData` / `DM_motor_getData` / `IMU_getData` / `remote_getData` / `vision_getData`；
- `MC_remote` 在遥控离线时返回 `NULL`（其余分支恒返回缓冲），调用方必须先判空；

#### 二、small pitch 前馈改型：重力补偿 → 目标角差分

`gimbal_smallPitch_feedforward()` 整个函数重写（`gimbal.c:19-31`）：

```c
static float last_angle = 0;
float output = -4.0f * (gimbal->data.smallPitch_angle - last_angle);
last_angle = gimbal->data.smallPitch_angle;
return output;
```

| 项 | V3.0.1 | **V3.0.2** |
| --- | --- | --- |
| 输入 | 目标角（`-smallPitch_angle`） | **目标角的一阶差分** |
| 模型 | `τ = horizon_torque · cos(θ)` 重力补偿 | `-4.0 × Δθ`，无物理模型 |
| 挂载点 | `pid_speed.feedforward_f` | **`pid_position.feedforward_f`**（速度环置 `NULL`） |
| `horizon_torque = -0.23057` | 生效 | **失效**（重力通路被整段注释，`feedforward_gravity_calc()` 不再被调用） |
| `feedback_alpha` | 0.4 | **0.0** |

三点后果：

1. **重力补偿能力丢失**——目标角不变时 `Δθ = 0`，前馈恒为 0，恒定俯仰角下不再抵消重力矩；
2. 系数 `4.0` **未做 dt 归一化**（与 `pid.c` 的约定一致）。严格的速度前馈应是 `Δθ/dt`，2 ms 周期下等价于 `500 × Δθ`，当前的 `4.0` 只相当于 `0.008 × θ'`；
3. `last_angle` 是 `static`，而失能分支会 `memset(&gimbal->data, 0, ...)` 把目标清零 —— **重新使能的那一拍 `Δθ` 可能很大**，会打出一个前馈脉冲。

#### 三、摩擦轮改参与观测口径

| 项 | V3.0.1 | **V3.0.2** | 位置 |
| --- | --- | --- | --- |
| 摩擦轮速度环 `kp` | 60 | **200** | `shoot.c:36` |
| 摩擦轮速度环 `max_i` | 500 | **120** | `shoot.c:39` |
| `serialTask` 打印 | `IMU.filter_roll, gimbal.pitch` | **左右摩擦轮实测转速 + 目标转速** | `robotTask.c:251-254` |

打印改到摩擦轮，说明本轮的验证对象是发射机构；云台 pitch 的调试打印已注释，其他历史调试分支也按原样保留为注释脚手架。

#### 四、构建

2026-12-10 22:08 全量重建，**0 Error 0 Warning**（含新增的 `message_center.c`）。注意此后 `message_center.c` 只加了注释、`gimbal.c` 的前馈与摩擦轮参数在构建之后仍有调整，**当前源码与已提交的 `.axf/.hex` 不完全对应**。

#### 五、遗留

- `message_center` 在 V3.0.2 时接入 14 处（`cmd` 8 / `gimbal` 4 / `shoot` 2），`serialTask` 的 5 处在 V3.0.3 补上，合计 19 处；返回 `void*` 无类型安全，且 ID/CAN 是各模块注册值的**硬编码副本**，改接线必须同步改这里；
- 前馈的新旧两版都没有独立限幅，直接受位置环 `maxout = 12 N·m` 约束；
- 摩擦轮 `kp` 翻了三倍多，与 `max_i` 的下调是反向的（更硬的比例 + 更小的积分），需要上车确认是否会引起转速超调；
- 以上改动**均未上车验证**。

---

### 3.18 2026-12-12 ~ 12-14 · V3.0.3：message_center 接入 + 视觉改串口 + vision/serial 修复

> **本版性质**：把两块半成品收口 —— 统一数据出口真正接进业务代码、视觉链路从 USB 切到 USART1 并把收发打通；同时修掉 vision/serial 里会导致越界和死机的 8 处问题。

#### 一、message_center 全面接入（19 处）

| 文件 | 处数 | 替换的调用 |
| --- | --- | --- |
| `application/cmd.c` | 8 | `DM_motor_getData` ×4、`vision_getData`、`IMU_getData` ×2、`remote_getData` |
| `application/gimbal.c` | 4 | `DM_motor_getData` ×3、`IMU_getData` |
| `application/shoot.c` | 2 | `DJI_motor_getData` ×2 |
| `RTOSTask/robotTask.c` | 5 | `IMU_getData`、`DM_motor_getData` ×2、`DJI_motor_getData` ×2 |

- `MC_remote` 离线时返回 `NULL`（`message_center.c` 改了 2 行），`cmd_work()` 对应改成先判空再拷贝，语义与改前一致；
- `serialTask` 的 `fril_l_ID` / `fril_r_ID` 两个结构体因改用 `MC_getData` 变成无用变量，已删除；注释脚手架全部保留；
- 至此 `application/` 与 `RTOSTask/` 下除 `message_center.c` 自己外，不再直接调用 `DJI_motor_getData` / `DM_motor_getData` / `IMU_getData` / `remote_getData` / `vision_getData`。

#### 二、视觉从 USB 改走 USART1

`VISION_USING_USB` 保持注释（`vision.h:17`），编译的是串口分支：

| 项 | 值 |
| --- | --- |
| 串口 | **USART1**，PA9=TX / PB7=RX，AF7，115200 8N1 |
| 中断 | `USART1_IRQHandler`，优先级 5 |
| 接收 | `rx_DLC = 30`，`Serial_receive(&huart1)` 在 `vision_init()` 启动 |
| 帧长 | 上位机→本板 **29 B**（data_len=20，5 float） / 本板→上位机 **21 B**（data_len=12，3 float） |

配套：`usart.c` 新增 `MX_USART1_UART_Init()` 与 MspInit、`main.c:114` 调用、`stm32f4xx_it.c` 新增 `USART1_IRQHandler`、`.ioc` 重新生成（`Mcu.IP10=USART1`）。**USB CDC 通路整体闲置**（`usb_init` 不再被调用）。

#### 三、vision / serial 的 8 处修复

| # | 位置 | 问题 | 修法 |
| --- | --- | --- | --- |
| 1 | `vision.c` | `uint8_t a[40]; memcpy(a,data,len);` —— USB 单包最大 64 B，**无条件溢出 24 字节**，且 `a` 无人读 | 整段删除 |
| 2 | `vision.c` | 解包前无长度校验，`data_len` 取自线上字节、最大 65535 → `protocol_rx`（40 B）越界写，map 里紧邻 `tx_array` | 两个分支都加：`len>=9`、`data_len<=30`、`data_len+9<=len` |
| 3 | `vision.c` | `Serial_init()` 只注册，**从未调用 `Serial_receive(&huart1)`** → 永远收不到数据 | 补 `Serial_receive(&huart1)` |
| 4 | `serial.c` | `Serial_receive` 无条件解引用 `huart->hdmarx`，而 **USART1 没配 DMA** → 启动接收即 HardFault | 有 DMA 走 `ReceiveToIdle_DMA`，没有退回 `HAL_UARTEx_ReceiveToIdle_IT` |
| 5 | `serial.c` | `Serial_Printf` 丢弃 `vsnprintf` 返回值，失败时 `String` 未初始化 → `strlen` 扫栈 | 按返回值发送，`<=0` 直接返回，超长截断 |
| 6 | `serial.c` | `Serial_getRxdata` 找不到实例时退化成读第 0 个实例 | 加 `findFlag` 判断 |
| 7 | `serial.c` | `Serial_init` 无 NULL / malloc / 槽位越界保护（表只有 4 个） | 三处都加 |
| 8 | `vision.c` | `malloc` 未判空；`vision_sendData/getData/start/stop` 未判 `vision_instance`；串口模式下 `usb_start/stop` 会解引用空的 `usb_instance` | 全部判空，`usb_*` 用 `#ifdef VISION_USING_USB` 包住 |

另外 `Serial_sendString` / `Serial_sendData` 的 NULL 与 0 长度保护、回调里 `moduleCallback` 的判空也一并补上。

#### 四、控制侧变更

| 项 | V3.0.2 | **V3.0.3** | 位置 |
| --- | --- | --- | --- |
| 底盘跟随默认 | 关闭 | **打开**（`CMD_CHASSIS_FOLLOWING` 取消注释） | `cmd.h:31` |
| 前馈模型 | 目标角差分 `-4.0×Δθ` | **改回重力补偿** `horizon_torque·cos(θ)` | `gimbal.c:20-32` |
| 前馈挂载点 | 速度环 | **位置环**（`pid_position.feedforward_f`） | `gimbal.c:166` |
| 前馈输入 | 目标角差分 | **目标角** `-smallPitch_angle`（仍不是实际姿态角） | `gimbal.c:26` |
| `horizon_torque` | —（差分版无此参数） | **-0.30057** | `gimbal.c:127` |
| 前馈命名 | `smallYaw_ff` / `smallYaw_ff_id` | **`smallPitch_ff` / `smallPitch_ff_id`** | `gimbal.c:13-14` |
| small pitch `feedback_alpha` | 0.0 | **0.5** | `gimbal.c:143` |
| small pitch 速度 `max_i` | 0.18 | **0.1** | `gimbal.c:150` |
| small pitch 位置 `kp` / `max_i` | 25 / 2.0 | **30 / 0.0** | `gimbal.c:159,162` |

- `cmd_init()` 在 `cmd.c` 里被整体挪到了文件前部（纯移动，内容不变）；
- **`freertos.c` 里 CubeMX 重新生成的 `MX_USB_DEVICE_Init()` 已删掉** —— `main.c:118` 已经有一处，两处都调会初始化两次 USB。

#### 五、新增上位机示例

`上位机示例/vision_sender.py`：CRC8/CRC16（按 `crc.c` 的反射多项式 + 初值实现）、打包、解析、串口收发（50 Hz）、SOF 重同步，带 `selftest`。

自检结果与固件 `crc.c` 的查表结果**逐字节一致**：

```
MCU -> PC  21B: 11 0C 00 00 E7 00 00 00 00 00 00 00 00 00 00 00 00 00 00 B4 74
PC  -> MCU 29B: 11 14 00 00 88 12 00 00 00 C0 3F 00 00 00 BF 00 00 00 40 00 00 B4 42 00 00 70 C1 9E 52
```

#### 六、构建与遗留

- 2026-12-14 16:38 全量构建，**0 Error 0 Warning**（含 USART1 与 vision/serial 改动）；
- 前馈挂载点从速度环挪到**位置环**后量纲不匹配：位置环输出是速度目标（rad/s），而 `horizon_torque·cos(θ)` 是力矩（N·m），当前等于往速度目标里加了一个 0.3 rad/s 量级的偏置 —— 需要确认是有意还是接线错误（§6.3#30）；
- 视觉没有帧同步/流式解析，一帧被拆成两段就会丢；`vision_sendData` 在 `cmdTask` 里阻塞发送约 1.8 ms（115200）；
- 前馈与参数改动**均未上车验证**。

---

## 4. 当前架构

### 4.1 分层与依赖方向

```
┌─ RTOSTask/       robot_init() + 9 个任务体
├─ application/    cmd ←→ chassis / gimbal / shoot        业务与解算
├─ modules/        DJI_motor / DM_motor / pid / feedback   执行器与算法
│                  BMI088 / IMU / kalman_filter / mahony / matrix   姿态链路
│                  vision / protocol / crc / remote / deamon        通信与输入
├─ bsp/            bsp_can / bsp_spi / bsp_usb / bsp_pwm / bsp_dwt / serial
├─ USB_DEVICE/     CubeMX 生成（CDC）
└─ Core + Drivers + Middlewares   CubeMX + HAL/CMSIS + FreeRTOS
```

**依赖规则**：

- 向下单向：`application → modules → bsp → HAL`；
- **`bsp` 不认识 `application`**：需要回调时由上层在 `init` 时注册函数指针（如 PWM 的 `pwm_moduleCallback`、USB 的接收回调），避免底层反向包含；
- **机构之间互不包含**：`chassis` / `gimbal` / `shoot` 只认 `cmd` 的头文件，彼此之间没有直接调用。

### 4.2 目录职责

| 路径 | 内容 |
| --- | --- |
| [Core/Src](Core/Src) | `main.c`（时钟/外设初始化）、`freertos.c`（任务创建与优先级）、`can.c`、`spi.c`、`tim.c`、`usart.c`、`dma.c`、`gpio.c` |
| [bsp](bsp) | `bsp_can`（实例 + 接收回调分发）、`bsp_spi`（多实例带 CS）、`bsp_usb`（CDC 软开关）、`bsp_pwm`（多实例占空比）、`bsp_dwt`（微秒延时）、`serial`（DMA + IDLE 收发 + printf） |
| [modules](modules) | 执行器（`DJI_motor` / `DM_motor`）、算法（`pid` / `feedforward` / `matrix` / `kalman_filter` / `mahony`）、姿态（`BMI088` / `IMU`）、通信（`protocol` / `crc` / `vision`）、输入与守护（`remote` / `deamon`） |
| [application](application) | `cmd`（指令解析与模式）、`chassis`（逆解 + 四轮速度环）、`gimbal`（三轴位置环）、`shoot`（摩擦轮 + 拨盘）、`message_center`（统一数据出口，V3.0.2 新增并接入 application 层） |
| [RTOSTask/robotTask.c](RTOSTask/robotTask.c) | `robot_init()` 与全部任务体 |
| [MDK-ARM](MDK-ARM) | Keil 工程 `Sentry-MDK.uvprojx` 与构建产物 |

### 4.3 FreeRTOS 任务表

| 任务 | 栈 (B) | 优先级 | 周期 | 入口 | 职责 |
| --- | --- | --- | --- | --- | --- |
| `IMU` | 2048 | Low | **1 ms** | `IMU_work()` | BMI088 采样、姿态滤波、温控、校准 |
| `Motor` | 2048 | Normal | **2 ms** | `DJI_Motor_work()` + `DM_Motor_pidWork()` | DJI 速度/位置环 + DM 闭环发帧 |
| `Gimbal` | 2048 | Normal2 | **2 ms** | `gimbal_work()` | 三轴目标刷新与反馈接管 |
| `Cmd` | 2048 | **AboveNormal** | **4 ms** | `cmd_work()` | 读遥控/视觉、算模式、写指令、回传状态 |
| `Chassis` | 2048 | Normal2 | **5 ms** | `chassis_work()` | 逆解 + 四轮目标下发 |
| `Shoot` | **512** | Normal | **5 ms** | `shoot_work()` | 摩擦轮/拨盘使能与目标 |
| `Deamon` | 2048 | Normal2 | **10 ms** | `deamonStart()` | 模块掉线检测 |
| `Serial` | 2048 | Low | 5 ms | 调试打印 | 当前打印 big pitch 位置与 small pitch 转速（V2.1.1 起） |
| `defaultTask` | 512 | Normal | 1 ms | 空转 | CMSIS 默认任务占位 |

**周期选取的依据**：

- `IMU` 1 ms 是**姿态解算的节拍**，`IMU_config_s::dt = 0.001` 必须与之相符，否则滤波发散；
- `Motor` 2 ms 是**达妙 DM 电机的硬约束**——MIT/PVT/闭环帧若超过 2 ms 未发，电机侧触发通信超时保护（`modules/DM_motor.h:4`）；
- `Cmd` 4 ms 比 Chassis(5) / Shoot(5) 快，保证**指令永远比执行新**；
- `Cmd` 优先级最高（AboveNormal），因为它要汇总三机构状态并驱动 USB 发送，卡顿会连带拖慢上位机闭环。

> ⚠️ 多个任务并发读写 `cmd` 的内部结构体（`Cmd` 写、其余读），**当前没有任何互斥保护**。4 ms vs 5 ms 的周期差意味着读到的必然是「上一拍或上上拍」的完整结构体（Cortex-M4 上 32 位对齐的 float 读写是原子的），实际风险可控，但结构体整体一致性无保证——列为 §6.3 改进项。

### 4.4 一帧控制的数据流

```
遥控器 ──USART3/DMA──▶ remote_getData()  ─┐
                                          ├─▶ cmd_work() ──▶ cmd->chassisCMD ──▶ chassis_work()
视觉上位机 ──USB CDC──▶ vision_getData() ─┘        │                              ├─▶ gimbal_work()
                                                  │                              └─▶ shoot_work()
                                                  └──▶ vision_sendData(状态 + IMU 角度) ──USB──▶ 上位机
```

具体到 `cmd_work()`（`application/cmd.c:552`）的单次执行：

1. **回传**：读三机构状态与 IMU 姿态，拼 `vision_tx_s` 发出（`application/cmd.c:574-584`）；
2. **取输入**：`remote_getData()`，失败（掉线）→ `cmd_all_disable()` 直接返回；
3. **定模式**：`cmd_remote_to_mode()` 把拨杆/拨轮翻译成模式字；
4. **总开关**：只取 `0xF000` 优先级位域，为 `CMD_MODE_OFF`（右拨杆拨下）→ 全车失能；
5. **分派**：`CMD_MODE_REMOTE` → `cmd_remoteControl()`；`CMD_MODE_VISION` → `cmd_visionControl()`；`CMD_MODE_KEYBOARD` → 空实现；
6. **限幅落盘**：内部走 `cmd_xxxUpdata()`，写入三份控制量。

### 4.5 硬件资源

| 外设 | 引脚 | 配置 | 用途 |
| --- | --- | --- | --- |
| CAN1 | PD0 / PD1 | **1 Mbps**（Prescaler 6，BS1 3TQ，BS2 3TQ） | 底盘 4× M3508 |
| CAN2 | PB5 / PB6 | **1 Mbps** | 摩擦轮 2× M3508 + 拨盘 M2006 + **云台 3× DM-J4310（V2.1.1 起）** |
| USB OTG FS | PA11 / PA12 | Device Only，CDC 虚拟串口 | 视觉上位机通信（`SOF = 0x11`） |
| SPI1 | PB3(SCK) / PB4(MISO) / PA7(MOSI) | Full-Duplex Master | BMI088（CS：PA4 加速度计、PB0 陀螺仪） |
| TIM10 CH1 | PF6 | PWM，驱动加热电阻 | IMU 恒温（占空比 0~1） |
| USART3 | PC10(TX) / PC11(RX) | 异步 | DR16 接收机（DBUS） |
| USART6 | PG14(TX) / PG9(RX) | 异步 | 调试串口 115200 |

### 4.6 CAN 报文与 ID 分配

| 总线 | 设备 | 反馈 ID | 发送帧 | 备注 |
| --- | --- | --- | --- | --- |
| CAN1 | M3508 底盘 ×4 | `0x201`~`0x204` | `0x200`（ID 1-4） | `CHASSIS_UL=0 / DL=1 / DR=2 / UR=3` |
| CAN2 | DM-J4310 yaw | `0x11` | `0x01` | V2.1.1 起独立 ID；**当前不发使能帧**（见 §3.13） |
| CAN2 | DM-J4310 big pitch | `0x12` | `0x02` | 目标恒 88°（宏 `GIMBAL_ENABLE_BIGPITCH_ANGLE`） |
| CAN2 | DM-J4310 small pitch | `0x13` | `0x03` | 位置反馈取 `IMU.filter_roll` |
| CAN2 | M3508 摩擦轮 左 / 右 | `0x203` / `0x204` | `0x1FF` | 目标转速互为相反数 |
| CAN2 | M2006 拨盘 | `0x202` | `0x1FF` | `dial_speed × 60/9` rpm |
| CAN2 | GM6020 小 yaw（**仅代码引用，未注册**） | `0x205` | `0x1FF` | ⚠️ 见 §6.1 |

---

## 5. 关键设计与算法

### 5.1 底盘逆运动学

全向轮与麦轮共用一套公式（`application/chassis.c:32-63`），输出为**各轮目标转速 rpm**：

```c
// 1) 场地坐标系 → 车体坐标系（按底盘当前朝向角旋转）
forward = cos(angle)·forward − sin(angle)·turn
turn    = sin(angle)·forward + cos(angle)·turn

// 2) 线速度 → 轮转速（√2 为 45° 轮组投影系数）
vector_f = √2·forward · 60 / (R_tyre/1000) / 2π
vector_t = √2·turn    · 60 / (R_tyre/1000) / 2π
vector_r = rotate · (R_chassis/1000) · 60 / (R_tyre/1000) / 2π

// 3) 四轮合成
UL = +f + t + r      DL = +f − t + r
DR = −f − t + r      UR = −f + t + r
```

**为什么先旋转**：`angle` 由 `cmd` 给出（遥控模式恒为 0），旋转的目的是让操作手的推杆方向**始终对应场地坐标系**，而不是随车头转动。小陀螺模式下底盘持续自转，若不做这层变换，推杆会变成"跟着车转"。

**麦轮为何同式**：45° 麦轮与 45° 全向轮在运动学上等价（都是把轮面速度投影到 45° 方向），差异在摩擦特性与承载，不在解算。这也是 `38fcde4` 提交能把麦轮直接接上的原因。

**舵轮**（`chassis_type_steering`）需要每轮独立的转向角解算，`chassis_soulution()` 里仍是 `//todo`（`application/chassis.c:57-61`）。

### 5.2 底盘跟随

`cmd_chassisFollowMode()`（`application/cmd.c:210`）把「云台相对底盘的偏角」闭环成「底盘自转速度」：

```c
error = small_yaw_init − yaw_motor.angle          // 相对机械中位的偏差
if (|error| ≤ 3.0°) return 0                       // 死区，抑制静止抖动
while (error >  180°) error −= 360°                // 取最短路径
while (error < −180°) error += 360°
output = PID(target = angle + error, measure = angle)
```

**绕的那一圈**：直接把 `error` 当 PID 误差会让编码器的圈数差异变成整圈误差；这里把 `error` 归一化到 ±180° 后再**加回测量值当目标**，等价于 `PID(error)`，但复用了 `pid_calculate(target, measure)` 的签名。

两套 PID 参数按模式切换（`application/cmd.c:495-518`）：

| 用途 | kp | ki | max_i | maxout | 说明 |
| --- | --- | --- | --- | --- | --- |
| 底盘跟随 | 0.1 | 0 | 1.0 | 10.0 | 1° 偏差约 0.03 rad/s |
| 小陀螺跟随 | 0.1 | 2e-6 | 0.0087 | 1.0 | 1° 偏差约 0.002 rad/s，输出限 1 °/s |

小陀螺跟随的输出限幅刻意压到 1 °/s —— 小陀螺本身在高速旋转，跟随环只做缓慢修正，不能抢主转速。

> ⚠️ 这套跟随环目前**不会被调用**：`s2` 拨上进入 `CMD_MODE_TOP` 时 `0x000F` 位段仍为 0，`cmd_remoteControl()` 的底盘分支会走 `CMD_MODE_OFF` 把 `workFlag` 清 0（详见 §6.1#1）。V2.1.1 改了掩码（§3.13 五），但 `s1` 是整字赋值、底盘位域每拍都被重置，路径依旧不可达。

### 5.3 云台三轴

位置环全部下沉到 DM 电机的 MIT / PVM 模式，`gimbal_work()` 只做**目标刷新与反馈接管**（`application/gimbal.c:162`）。V3.0.0 起 yaw 已重新使能，反馈源改为：

```c
// 反馈接管：yaw 位置+速度都用 IMU；small pitch 位置用 IMU、速度用编码器
DM_motor_setFeedbcak(yaw,         -IMU.filter_yaw * DEG2RAD, -IMU.gyro_z * RPM2RAD);
DM_motor_setFeedbcak(small_pitch,  IMU.filter_roll * DEG2RAD, smallPitch_data.speed);

// 目标下发（rad）
DM_Motor_setPidConfig(yaw,          gimbal->data.yaw_angle, 0);          // MIT + MCU 双环
DM_motor_setPVMconfig(big_pitch,    gimbal->data.bigPitch_angle, 3);     // PVM（实验）
DM_Motor_setPidConfig(small_pitch,  gimbal->data.smallPitch_angle, 0);
```

**为什么 yaw 位置和速度都用 IMU**：IMU 姿态角无累积间隙、无噪声尖峰，适合做位置；V3.0.0 起速度也改用陀螺 `gyro_z`——它没有 12 位编码器的量化台阶，也没有减速器回差，在 2 ms 环里比编码器差分干净。small pitch 的速度仍用编码器（陀螺在该轴上噪声更大），位置用 IMU `roll`。

**small pitch 为什么读 roll**：V2.1.1 实车标定后确认，该轴的转动反映在 IMU 的 `roll` 上（IMU 安装方向与机体坐标不重合），而不是 `pitch`。这是「安装 ↔ 代码」的对应关系，不是算法选择 —— 改 IMU 安装方向必须同步改这里。

**big pitch 恒 88°**：哨兵的双 pitch 结构中，大 pitch 只承担"抬头"的固定姿态，实际瞄准由 small pitch 完成。90° 是纸面值，实车会顶到结构限位；V2.1.1 取 86°，V2.1.2 再抬到 **88°** 并把角度收成宏 `GIMBAL_ENABLE_BIGPITCH_ANGLE`（`gimbal.h:18`）。V3.0.0 起该轴改走 **PVM（位置速度模式）**，目标由 `gimbal_work()` 每周期下发（`gimbal.c:240`）——**实验性质，未验证**。

**yaw 已重新使能**：V3.0.0 起 `gimbal_enable()` 对三轴都发使能帧，yaw 走 MIT + MCU 双环（位置 14 / 阻尼 80 / 速度 1.1），已验证（§3.15）。

**失能时序**（`application/gimbal.c:176-206`）：`workFlag == 0` 时不清零就直接断电，而是先让各轴回 0，**逐轴判定**是否进入 ±0.5°（`GIMBAL_DISABLE_RANGE` 按 deg 定义，比较前乘 `GIMBAL_DEG_TO_RAD`）：

```
small_pitch 用 IMU roll 闭环回 0
  ├─ yaw 超出 ±0.5°      → 反馈切回编码器，目标 0
  ├─ big pitch 超出 ±0.5° → 目标 0
  └─ 全部在范围内        → gimbal_disable()
```

写成 `else if` 链而非并行判断，意味着**每周期只推进一个轴**，回位是串行的。V3.0.0 起 yaw 重新使能，第一级判定能自行满足，`gimbal_disable()` 不再被卡死；但串行结构仍在（三轴排队回零，不是并行），保留为工程项（§6.1#12）。

### 5.4 发射机构

状态机由 `cmd_shootCMD_s::workFlag` 驱动（`application/shoot.c:106`）：

| workFlag | 含义 | 摩擦轮 | 拨盘 |
| --- | --- | --- | --- |
| 0 | 失能 | 先降速到 < 1 rpm 再断电 | 立即断电 |
| 1 | 仅使能 | 0 | 0 |
| 2 | 摩擦轮 | ±`fric_speed`（80 rpm） | 0 |
| 3 | 连发 | **未下发**（继承上一状态） | `dial_speed × 60/9` |
| 4 | 单发 | 0 | 0（`//todo`） |

**9 孔拨盘换算**：`SHOOT_DIAL_HZ_TO_RPM = 60 / 9`，即「每秒发 n 颗」对应「拨盘 n × 60/9 rpm」。这样 `cmd` 里的 `dial_speed = 30` 就直观表示 30 发/秒的意图。

**摩擦轮安全断电**：`SHOOT_FRIC_DISABLE_SPEED = 1.0` rpm —— 只要任一摩擦轮还在 1 rpm 以上，就只给它发 0 目标让它自然减速，**绝不直接 `disable`**。原因是 M3508 带大惯量摩擦轮，高速断电会反电动势冲击驱动、并让轮组自由旋转很久。

### 5.5 IMU 姿态链路

```
BMI088 ──SPI1──▶ IMU_work() (1 ms)
                   ├─ 原始解算：roll/pitch 由 atan2 加速度得出，yaw 由 gyro_z 积分
                   ├─ 滤波：Mahony（默认）或 三轴卡尔曼（二选一）
                   ├─ 零点：校准完成瞬间记 yaw_zero，之后 filter_yaw 从 0 起算
                   ├─ 修正：filter_yaw += yaw_offset（外部经 IMU_setYawOffset() 写入）
                   └─ 温控：每约 100 ms 用 PID 调加热占空比
```

**滤波参数（卡尔曼，`RTOSTask/robotTask.c:33-49`）**

| 轴 | 观测 | R | Q | 备注 |
| --- | --- | --- | --- | --- |
| roll | 加速度角 + 陀螺角速度 | `[0.0330, 0; 0, 0.0078]` | `[3.33e-7, 5e-4; 5e-4, 1.0]` | 双观测 |
| pitch | 同上 | `[0.0350, −2.63e-4; −2.63e-4, 0.0132]` | `[3.33e-6, 5e-3; 5e-3, 10.0]` | 双观测 |
| yaw | 仅陀螺角速度 | `[0.0084]` | `[3.33e-6, 5e-3; 5e-3, 10.0]` | 单观测，会漂 |

**Mahony 参数**：`kp = 1.0`（重力修正比例）、`ki = 0`（零偏积分关闭）、`dt = 0.00114`（实测控制周期，不是标称的 0.001）。

**恒温控制**（`RTOSTask/robotTask.c:65-88`）

| 项 | 值 |
| --- | --- |
| 目标温度 | 40 ℃ |
| 加热执行 | TIM10_CH1 → PF6 PWM，占空比 0~1 |
| PID | `kp 0.20 / ki 0.0032 / kd 0 / max_i 0.88 / maxout 0.9`，普通位置式 |
| 计算周期 | 约 100 ms（仅在温度更新时算一次） |
| 失效保护 | 温度超过 `IMU_HEAT_TIMEOUT = 500` 次未更新 → 自动关加热 |

**为什么恒温**：MEMS 陀螺的零偏对温度极敏感，从室温到 40 ℃ 的零偏漂移可达数 °/s。先把芯片加热到固定温度再标定，等于**把零偏变成一个只随批次变化的常数**，可以从根本上压住 yaw 漂移。

**校准状态机**（`modules/IMU.c`）

| 状态 | 条件 | 动作 |
| --- | --- | --- |
| `heating` | 温度 < 40 ± 1 ℃ | 继续加热；超时 600 000 次则降级 |
| `settling` | 到温 | 等 500 个周期让热应力稳定 |
| `collecting` | 稳定后 | 采 1000 个周期求 gyro 均值当零偏；期间若检测到运动（峰峰值 > 2 °/s 或加速度不在 0.8~1.2 g）就重试 |
| `done` | 采样完成 | 扣除零偏，下一周期记 `yaw_zero` |

`IMU_isCalibrated()` 的口径是「`calib_state == done` **且** `calib_zero_pending == 0`」（`modules/IMU.c:422`），即**yaw 零点也记完了才算完成**，防止云台用未归零的 yaw 使能。

### 5.6 PID 与前馈

`pid_calculate(target, measure, inst)` 计算：

```
error  = target − measure
p_out  = kp × error
i_out  = ki × i_term        （按 max_i 限幅）
d_out  = kd × d_term
f_out  = 外部写入，本函数不动
output = p_out + i_out + d_out + f_out   → 限幅 → 输出滤波 → 死区保持
```

**模式位**（`modules/pid.h:23-38`，Keil AC5 不支持 `0b` 字面量，故用 `1 << n`）：

| 位 | 模式 | 作用 |
| --- | --- | --- |
| bit0 | `pid_mode_normal` | 普通：基础积分 + 误差微分；置位会屏蔽 bit1~bit5 |
| bit1 | `pid_mode_i_separation` | 积分分离：`\|error\| > epsilon` 时清零 `i_term` |
| bit2 | `pid_mode_i_variableSpeed` | 变速积分：A/B 双阈值，误差大时衰减积分 |
| bit3 | `pid_mode_i_trapezoidal` | 梯形积分 |
| bit4 | `pid_mode_d_incomplete` | 不完全微分（微分低通） |
| bit5 | `pid_mode_d_onMeasurement` | 微分先行（对测量值微分） |
| bit6 | `pid_mode_output_filter` | 输出低通，可与其他位叠加 |

**两条必须记住的约定**（`modules/pid.h:5`、`:53`）：

1. `kp/ki/kd` **隐含采样周期，未做 dt 归一化** —— 改变调用周期必须重新整定；
2. `max_i` **只限 `i_out`，不限 `i_term` 的累积** —— 长时间饱和后 `i_term` 可能很大，退饱和会有明显滞后。

**前馈为什么拆出去**：`f_kp × target` 这种「比例前馈」只对速度环勉强成立，对位置环、带重力的轴都不对。拆成独立模块后，重力补偿 `cos(θ − φ)`、摩擦补偿 `±k_s` 各用各的模型，PID 专心做误差反馈。

#### 5.6.1 `feedforward` 模块（V3.0.1 审查）

> ⚠️ **V3.0.2 起本节的通路已停用**：`gimbal_smallPitch_feedforward()` 改为「目标角差分」，不再调用 `feedforward_gravity_calc()`，`horizon_torque` 标定值随之失效。本节保留作为模块说明与将来的重启依据，当前实况见 §3.17 二。

旧 `modules/feedback.c` 全工程无调用点，实际接在 PID 上的是 `modules/feedforward.c`：

```c
float feedforward_gravity_calc(uint8_t id, float angle)   // angle: 相对水平面的实际俯仰角(rad)
{
  return feedforward[id]->gravity_config.horizon_torque * cosf(angle);
}
```

**三条必须遵守的约定**（当前代码一条都没满足，见 §3.16 四）：

1. **输入必须是实际姿态角**，不是目标角。`τ = m·g·L·cos(θ_实际)`，用目标角等于开环前馈，打杆瞬间会多给一份力矩；
2. **`θ` 必须相对水平面**。若角度零点取自机械中位，必须加偏移 `cos(θ_实际 − θ_水平零点)`，否则补偿相位整体偏掉；
3. **前馈必须独立于死区**。`pid.c` 的死区分支 `output = last_output` 会把 `f_out` 一起冻结，而稳态正是重力补偿唯一有用的工况。

**当前接线**：唯一一条前馈挂在 `small_pitch_motor.pid_speed.feedforward_f`（`gimbal.c:148`），输出进入 `MITconfig.torque`，量纲 N·m 正确。`horizon_torque = -0.23057`（`gimbal.c:121`，由 `调参数据/smallYaw_horizen_torque1.csv` 标定），**前馈已实际生效**。标定方法：`horizon_torque` 置 0 使能 → pitch 停在水平读 `pidSpeed_output` 记 `τ_h` → 停在竖直读 `τ_v` → 若 `τ_v≈0` 则取 `τ_h`，否则还需 `bias` 项；符号由"位置环能否在水平位附近自稳"判定。**注意当前输入仍是目标角**，`gimbal.c:22` 算出的实际角 `angle` 未被使用（见 §6.3#30）。

### 5.7 通信协议

#### 5.7.1 通用帧格式（`modules/protocol.c`）

```
┌──────┬──────────────┬──────┬──────┬────────────┬───────────┬────────┐
│ SOF  │  data_len    │ seq  │ CRC8 │  cmd_id    │   data    │ CRC16  │
│ 1 B  │    2 B       │ 1 B  │ 1 B  │    2 B     │  ≤ 30 B   │  2 B   │
└──────┴──────────────┴──────┴──────┴────────────┴───────────┴────────┘
   └───────── 5 B 帧头（CRC8 覆盖）────────┘  └── CRC16 覆盖 cmd_id+data ──┘
```

- `SOF` 视觉固定 `0x11`（`modules/vision.c:58`）；
- `data_len` / `cmd_id` 小端；
- 帧总长 = `5 + 2 + data_len + 2`；
- `PROTOCOL_MAX_DATA_LEN = 30`，打包函数**不校验**超长（`modules/protocol.h:47`），调用方自负。

#### 5.7.2 视觉收发内容

| 方向 | 字段 | 字节 | 单位 |
| --- | --- | --- | --- |
| 本板 → 上位机 | `cmd_id`（状态位汇总） | 2 | — |
| | `yaw` | 4 | deg |
| | `pitch` | 4 | deg |
| | `free_data` | 4 | 恒 0 |
| 上位机 → 本板 | `cmd_id` | 2 | — |
| | `forward` / `turn` / `rotate` | 12 | m/s、m/s、rad/s |
| | `yaw` / `pitch` | 8 | deg |

**回传的 `cmd_id`** 由三机构状态拼成（`application/cmd.c:578-583`）：

```
cmd_id = chassisStatus | (gimbalStatus << 4) | (shootStatus << 8)
```

位置与 `vision_cmd_e` 的位域**恰好对应**，上位机可以用同一套位定义读状态。

#### 5.7.3 控制位定义（`application/cmd.h:72-91` + `modules/vision.h:20-32`）

| 位段 | 值 | 含义 |
| --- | --- | --- |
| `0xF000` | `0x0000` | 关闭（全失能） |
| | `0x1000` | 遥控 |
| | `0x2000` | 键鼠（未实现） |
| | `0x3000` | 视觉 |
| `0x000F` | `0x1` | 底盘跟随 |
| | `0x2` | 底盘不跟随 |
| `0x00F0` | `0x10` | 云台使能 |
| | `0x20` | 小陀螺 |
| `0x0F00` | `0x100` | 发射机构总开关 |
| | `0x200` | 摩擦轮 |
| | `0x300` | 连发 |
| | `0x400` | 单发 |

> ⚠️ `cmd_mode_e` 与 `vision_cmd_e` 在 `0x000F` 位段上**取值互斥**：`cmd` 里 `CHASSIS_FOLLOW = 0x0001`，而 `vision` 里 `0x0001` 是**不跟随**、`0x0002` 才是跟随。两边直接互换会得到相反的底盘行为，改协议时必须逐位核对（见 §6.1）。

### 5.8 掉线守护（`modules/deamon.c`）

一个极简的软件看门狗：注册模块 → 收到数据喂狗 → 周期任务检查超时 → 调回调。

| 模块 | ID 基址 | 实例 | 超时阈值 | 实际时间（10 ms/次） |
| --- | --- | --- | --- | --- |
| DJI 电机 | `0x10` | `0x10`~`0x1F` | — | — |
| 遥控器 | `0x20` | `0x20` | `10` | **100 ms** |
| BMI088 | `0x30` | `0x30`~`0x3F` | — | — |
| 视觉 | `0x40` | `0x40` | `100` | **1 s** |

**设计要点**：

- 计时单位 = 一次 `deamonStart()` 调用（10 ms），改任务周期必须同步改阈值；
- 掉线回调**每个周期都会重复触发**，回调必须自己幂等（`modules/deamon.h:40` 有明确警告）；
- `deamon_WDOG()` 未注册的 ID 会以 `-1` 下标越界写实例表（`modules/deamon.h:68` 标注了 `@warning`）——这是已知隐患。

### 5.9 上电时序

```
上电
 └─ HAL / 时钟 / 外设初始化
     └─ MX_FREERTOS_Init()  创建 9 个任务（此时不调度）
         └─ robot_init()
             ├─ remote_init()          UART3 + 守护注册
             ├─ Serial_init()          UART6 调试口
             ├─ BMI_init()             SPI1 + 两路 CS
             ├─ IMU_init()             姿态算法注册 + 加热 PWM（初始占空比 0）
             ├─ vision_init()          USB 回调 + 守护注册
             ├─ cmd_init()             参数装载 + 全车失能
             ├─ chassis_init()         4× M3508 注册
             ├─ gimbal_init()          3× DM 注册
             └─ shoot_init()           摩擦轮 + 拨盘注册，全部失能
                 └─ osKernelStart()
```

**关键点**：所有 `init` 都在**调度器启动前**完成，因此初始化函数里可以直接阻塞、可以忽略并发；一旦 `osKernelStart()` 返回不再回来，任何遗漏的初始化都不会有机会补。

### 5.10 安全设计汇总

| 场景 | 机制 | 位置 |
| --- | --- | --- |
| 遥控掉线 | 100 ms 超时 → `cmd_all_disable()` | `application/cmd.c:588-592` |
| 视觉掉线 | 1 s 超时 → `vision_getData().state = 0` → 全失能 | `application/cmd.c:447-452` |
| 右拨杆拨下 | 模式字 `0xF000 == OFF` → 全失能 | `application/cmd.c:598-603` |
| 云台失能 | 三轴回零位、逐轴判定后才断电 | `application/gimbal.c:181-203` |
| 摩擦轮失能 | 降到 1 rpm 以下才断电 | `application/shoot.c:120-129` |
| 加热失效 | 温度 500 次未更新 → 关加热 | `modules/IMU.c` |
| 底盘解算失败 | 自动 `chassis_disable()` | `application/chassis.c:245-249` |
| 电机使能失败 | 任一失败 → `workStatus = 0` 并返回 error | `application/chassis.c:164-178` |

**设计哲学**：所有异常路径都收敛到「**失能**」，而不是「保持上一拍」。宁可停车，不可乱动。

---

## 6. 缺陷与待办

### 6.1 阻塞项（上机前必须处理）

| # | 问题 | 位置 | 说明 | 状态 |
| --- | --- | --- | --- | --- |
| 1 | **小陀螺模式整车不动** | `application/cmd.c:306-334` | 两处叠加：①`s2` 拨上进入 `CMD_MODE_TOP` 时，`0x000F` 位段仍为 `0`，随后「底盘命令处理」的 `else if == CMD_MODE_OFF` 分支把 `chassisCMD.workFlag` 覆写成 0 —— **底盘直接失能**；②`chassisCMD.top_speed` 全工程**没有消费者**（`chassis.c:240` 只读 `chassis_rotate`），即使不失能，自转量也没人下发 | ✅ **V3.0.0 已修复并验证**（`cmd.c:334` 下发、`chassis.c:239` 消费，目标 5 rad/s） |
| 2 | **三轴 DM 电机 ID 冲突** | `application/gimbal.c:27,62,97` | yaw / big pitch / small pitch 曾全部配成 `ID = 0x05`、`MST_ID = 0x01`。`DM_motor_init()` 按数组下标追加实例（三台都在线），但 `DM_motor_pairInstance()` **按 ID 线性查找、返回首个匹配**，于是所有 `setPidConfig` / `setFeedbcak` / `getData(0x05)` 都只作用于第一个实例；同时 `DM_Motor_pidWork()` 会把 3 帧都发往 CAN ID `0x05`。实际效果是「一台电机 + 两份永远收不到目标的占位配置」 | ✅ V2.1.1 已修复（`0x01/0x11`、`0x02/0x12`、`0x03/0x13`，迁至 CAN2） |
| 3 | **跟随环读不到 yaw 编码器** | `application/cmd.c:230-236` | `cmd_chassisFollowMode()` 曾读 `{DJI_G6020, 0x01, &hcan2}`，但全工程没有注册 GM6020，`yaw_motor.angle` 是未初始化栈变量，跟随环输出不可预测 | ✅ **V3.0.0 已修复**（改读 DM yaw 编码器 `DM_motor_getData(0x01)`，实测跟随可用） |
| 4 | **yaw 修正量在 IMU 校准前就被锁存** | `application/cmd.c:565-574` | `calib_applied` 静态标志在 `cmdTask` 首次运行时就置 1，而 IMU 恒温校准需要数十秒到数分钟。修正量因此读到的是**上电瞬间**的编码器值；且校准完成时 `yaw_zero` 会把 `filter_yaw` 重新归零，使这次修正失去意义 | ✅ V2.1.1 随门禁恢复一并解决 |
| 5 | **校准门禁被注释掉**（V2.1.0 主动改） | `application/cmd.c:558-562` | `IMU_isCalibrated()` 的判断曾整段注释。V2.0.0 里这段是**启用**的，V2.1.0 为了不让底盘/发射在等 IMU 升温的数十秒里被锁死而注释掉。代价是校准未完成时 `filter_yaw` 尚未归零、陀螺零偏未扣除，**云台位置环此时使能会直接甩头** | ✅ V2.1.1 已恢复（整车等待，不再分级放行） |
| 6 | **连发模式不下发摩擦轮目标** | `application/shoot.c:155-158` | `workFlag == 3` 只设拨盘目标，摩擦轮目标保持上一拍。若从 `workFlag == 1`（全 0）直接进连发，摩擦轮不转却拨盘狂转 —— **卡弹**。V2.1.0 已补上 `workFlag == 2` 时拨盘清零，但连发侧的摩擦轮目标仍未补 | ❌ 未修复 |
| 7 | **DM MIT 帧丢弃 kd** | `modules/DM_motor.c:229` | `((kd_des << 4) & 0x0F)` 恒为 0（左移后低 4 位必为 0），kd 的低 4 位永远丢失。标准写法应为 `((kd_des & 0x0F) << 4) \| ((t_des >> 8) & 0x0F)`。达妙官方例程同款 bug；当前云台 `kd = 0` 侥幸未暴露，一旦加阻尼就会失效 | ❌ 未修复 |
| 8 | **协议解包不校验 `data_len`** | `modules/protocol.c:65` | `memcpy(str->data, array+7, data_len)`，`data` 只有 30 字节，而 `data_len` 取自帧头、最大 65535。上位机发一个合法 CRC 的超长帧即可造成**缓冲区越界写** | ❌ 未修复 |
| 9 | **`vision.c` 接收缓冲区越界** | `modules/vision.c:12,17` | `uint8_t a[40]; memcpy(a, data, len);` —— `len` 来自 USB 回调、**未做任何上限检查**，而缓冲区只有 40 字节。且 `a` 此后**从未被使用**，纯属多余，建议直接删除 | ❌ 未修复 |
| 10 | **视觉开火分支不可达** | `application/cmd.c:431` | 该条件要求 `(cmd_mode & 0x0F00) == CMD_MODE_FIRE_AUTO`，但视觉模式下 `cmd_mode = CMD_MODE_VISION = 0x3000`，`0x0F00` 掩码结果为 0，条件**永远不成立**。视觉侧的开火指令实际被忽略 | ❌ 未修复 |
| 11 | **`cmd_mode_e` 与 `vision_cmd_e` 底盘位语义相反** | `application/cmd.h:80-81` vs `modules/vision.h:24-25` | cmd：`0x1`=跟随、`0x2`=不跟随；vision：`0x1`=不跟随、`0x2`=跟随。视觉分支用 `vision_cmd_e` 比较、遥控分支用 `cmd_mode_e`，两套并存，极易误改 | ❌ 未修复 |
| 12 | **云台失能流程依赖已摘掉的 yaw** | `application/gimbal.c:192-208` | V2.1.1 起 yaw 不再使能，`yaw_data.position` 不会回零；而失能判定是串行 `else if` 且**先判 yaw**，`gimbal_disable()` 可能永远走不到 | ⚠️ V3.0.0 起 yaw 重新使能，卡死条件消失；但串行判定仍是「每周期只推进一个轴」，建议改并行 |

### 6.2 功能待办

| # | 项 | 位置 | 说明 |
| --- | --- | --- | --- |
| 1 | 单发实现 | `application/shoot.c:160-166` | `workFlag == 4` 只把三个目标清零，没有「拨盘转一格（40°）」的动作 |
| 2 | ~~键鼠控制~~ | `application/cmd.c:499-554` | ✅ **V3.0.0 实装**：WASD 位移（0.3 m/s）、鼠标 X/Y 控制 yaw/pitch（0.005/拍）、Q 抬头低头切换（5 拍消抖）、Shift 小陀螺；数据取自 DR16 帧的 client 位段 |
| 3 | 舵轮底盘 | `application/chassis.c:57-61` | `chassis_type_steering` 返回 `chassis_error` |
| 4 | ~~底盘跟随默认关闭~~ | `application/cmd.h:31` | ✅ **V3.0.3 起** `CMD_CHASSIS_FOLLOWING` 取消注释，默认走「跟随」分支（跟随环已验证） |
| 5 | 单发节奏控制 | — | 连发目前是纯速度环，没有"每发间隔"的时间约束，射频全靠拨盘转速决定 |
| 6 | 视觉模式下的发射控制 | `application/cmd.c:390-444` | 已填 `shootCMD`，但同时受 §6.1#6（连发不下发摩擦轮）与 §6.1#10（开火分支不可达）影响，整条路径实际不可用 |

### 6.3 工程与文档

| # | 项 | 位置 | 说明 |
| --- | --- | --- | --- |
| 1 | `filter_type` 注释与实际配置不符 | `modules/IMU.h:34` vs `RTOSTask/robotTask.c:54` | 头文件写「卡尔曼（本工程默认）」，实际 `robot_init()` 配的是 `IMU_filter_mahony` |
| 2 | `yaw_compensate` 注释值过期 | `modules/IMU.h:48` | 注释写 `0.000041f`，实际配置 `0.000009f`（`RTOSTask/robotTask.c:51`） |
| 3 | `shoot_status_e` 枚举值反直觉 | `application/shoot.h:25-29` | `shoot_ok = 0x01`、`shoot_error = 0x00`，与工程内其他模块（`ok = 0`）相反 |
| 4 | `DM_Motor_setPidConfig` / `DM_motor_setPidMode` 大小写不一致 | `modules/DM_motor.h:244,259` | 同一模块内 `DM_Motor_` / `DM_motor_` 混用，容易打错 |
| 5 | `deamon_WDOG()` 未注册 ID 越界写 | `modules/deamon.c` | 已在头文件标 `@warning`，但在中断上下文调用，越界后果严重，建议加边界检查 |
| 6 | 共享结构体无互斥 | `application/cmd.c` | `cmd_work()` 写、三机构读，无临界区；结构体整体一致性无保证 |
| 7 | `serialTask` 中的调试打印仍在跑 | `RTOSTask/robotTask.c:219` | 每 5 ms 打印一次 `"%.6f, %.6f\n"`（V2.1.1 起为 big pitch 位置 / small pitch 转速），占用 UART6 与 CPU，正式版应条件编译 |
| 8 | `bsp/_pylibs/` 混入版本库 | `bsp/_pylibs/` | pip 临时目录不应提交 |
| 9 | `feedback` 模块已废弃但文件仍在 | `modules/feedback.c` | 全工程无 `feedback_calculate()` 调用点，实际接线的是 `modules/feedforward.c`（见 §5.6.1）。建议删文件，避免误改 |
| 10 | `bsp_dwt` 是死代码且实现有误 | `bsp/bsp_dwt.c:29-41` | 无任何调用点；`DWT_getData(uint32_t cnt_old)` 按值传参、内部赋值无效，除数用 `SystemCoreClock`（Hz）而非 MHz |
| 11 | `crc8_getSum()` 内有越界调试写 | `modules/crc.c:63,70` | 全局 `uint8_t debug[4]`，每字节写 `debug[len]`，一旦以 `len > 4` 调用即越界。当前调用均为 `len = 4` 才未触发 |
| 12 | **USB 初始化时机** | `Core/Src/main.c:117` vs `Core/Src/freertos.c:214` | 原先 `vision` 在 `robot_init()` 里注册回调、`MX_USB_DEVICE_Init()` 却在 `defaultTask`（512 B 栈）里执行，调度器启动初期 `cmd_work()` 若先发帧 CDC 尚未就绪 | ✅ **V3.0.1 已修**：移到 `main()`，且在 `robot_init()` 之前；`StartDefaultTask` 清空 |
| 13 | `pid_calculate()` 在 `ki = 0` 时除零 | `modules/pid.c:131-134` | 积分限幅按 `max_i / ki` 计算，`ki = 0` 时得 `±inf`，浮点不报错但**限幅完全失效**。云台三轴位置环与多个速度环正好 `ki = 0` |
| 14 | TIM10 加热 PWM 周期约 16 s | `Core/Src/tim.c:43-45` | `PSC = 42000`、`ARR = 65535`，168 MHz 定时器时钟下计数 4 kHz、周期约 16.4 s。作为热惯量系统的慢 PWM 可接受（避免频繁通断），但与 100 ms 的 PID 更新节拍相差两个数量级，建议确认是否有意为之 |
| 15 | DM 反馈 torque 解析掩码 | `modules/DM_motor.c:170` | 已修为 `& 0x0FFF`（12 位）并按 `TMAX` 归一化，与 DM 帧格式一致 | ✅ V3.0.0 已修复 |
| 16 | DM 写寄存器用错下标 | `modules/DM_motor.c:371-372,423-424` | `DM_instance[idx]->ID`（`idx` 是**实例总数**，指向表尾之后）而非 `DM_instance[index_id]->ID`。注册 3 台时 `DM_instance[3] == NULL`，**一调用 `DM_Motor_writeParameters()` / `DM_Motor_mode()` / `saveParameters()` 就解引用空指针 → HardFault**。当前无调用点，属潜在崩溃 | ❌ 未修复 |
| 17 | **V2.1.0 的积分钳位在 `ki = 0` 时失效** | `modules/pid.c:131-134` | 新钳位写成 `max_i / ki`，`ki = 0` 时得 `±inf`；若 `max_i` 也为 0 则得 `NaN`，比较恒假、钳位完全不生效。此时 `i_out ≡ 0` 无实际影响，但建议加 `ki > 0` 前置判断，避免以后有人给 `ki = 0` 的环配非零 `max_i` 时误以为限幅有效 |
| 18 | `GIMBAL_DISABLE_RANGE` 注释仍标 rad | `application/gimbal.h:16` | V2.1.1 起该宏按 **deg** 使用（比较前乘 `GIMBAL_DEG_TO_RAD`），宏注释与实现相反，改动阈值前务必先看 §3.13 六 |
| 19 | `gimbal_init()` 注释与 ID 配置不符 | `application/gimbal.c:17` | `@note` 仍写「当前均为 0x05/0x01」，实际已是 `0x01/0x02/0x03` 与 `0x11/0x12/0x13` |
| 20 | `gimbal.h` big pitch 注释过期 | `application/gimbal.h:28` | 仍写「当前固定 π/2」，实际目标为 88°（`GIMBAL_ENABLE_BIGPITCH_ANGLE`，`gimbal.h:18`） |
| 21 | `serialTask` 取了 `IMU` 却未使用 | `RTOSTask/robotTask.c:213-238` | `IMU_data_s IMU`、`yaw`、`small_pitch`、`gimbal` 均取而不用（当前只打印摩擦轮转速）；历史上用于切换调试对象，注释脚手架保留 | ❌ 未修复（有意保留） |
| 22 | **`pwm_dutyCycle()` 不钳位，占空比 > 1 会回绕** | `bsp/bsp_pwm.c:51` | `ccr` 是 `uint16_t`，TIM10 `ARR = 65535`。温控输出 `0.05 × (40 − T)`，温度低于 20 ℃ 即越过 1.0：`p = 1.0005 → ccr = 31`（0.05%），`p = 1.2 → 13 106`（20%），取低 16 位后表现为「越冷越不加热」。V2.1.2 把 `maxout` 提到 1.2（`robotTask.c:79`）正好放大了这条路径，低温下会连带卡住 IMU 校准门禁。建议在 `pwm_dutyCycle()` 内 clamp 到 [0, 1] |
| 23 | `GIMBAL_ENABLE_BIGPITCH_ANGLE` 宏缺括号 | `application/gimbal.h:18` | 展开为 `88.0f * GIMBAL_DEG_TO_RAD`；单独使用正确，但参与除法时会先除后乘，量纲错。同 §3.12 六的减速比宏，建议整体加括号 |
| 24 | **DM 单轴失败 → 全轴停发** | `modules/DM_motor.c:640-665` | `DM_Motor_pidWork()` 里三处 `return DM_motor_error` 在循环体内：任一台 `pid_calculate` 失败或 `sendMIT` 失败，本轮**所有** DM 电机都不发帧。持续出错会触发通信超时 → 三轴同时掉。应改 `continue` |
| 25 | **DM 发送只校验正方向** | `modules/DM_motor.c:206-211` | 只有 `torque > TMAX` 等正向判断，没有 `fabsf` / `isfinite`。`torque = NaN` 能通过检查，转 `uint16_t` 后为 0 → **满负力矩**；负超限同样不报错。建议加 `isfinite` + `fabsf` |
| 26 | **PVM 链路不通** | `modules/DM_motor.c:435-440,488-519` | 三个断点：`DM_Motor_mode()` 用错下标会 HardFault 且不更新本地 `control_mode`；`DM_motor_init()` 从不写 REG_CTRL_MODE；`pidWork` 发送循环不判模式，PVM 电机会收到 MIT 帧。详见 `docs/DM_motor代码审查.md` §五 |
| 27 | **DM 反馈滤波在 CAN 中断里、位置与速度共用 alpha** | `modules/DM_motor.c:176-180` | 滤波写在 `DM_motor_canCallback()` 中，实际速率是 CAN 帧率（非 2 ms），`alpha` 必须按实测帧间隔设计；且位置反馈也一起被滤，等于往位置环里串滞后（big pitch `kd=0` 无阻尼可抵，振荡加剧）。建议拆成 `speed_alpha` 并挪到 2 ms 任务 |
| 28 | 小陀螺转速是常量、无软启动 | `application/cmd.c:334,543` | `top_speed = top_rotate_speed`（固定 5 rad/s），不随摇杆变化；0→5 rad/s 是阶跃，切换瞬间四轮目标速度直接跳变。建议映射 ch2 或加一阶斜率限制 |
| 29 | ~~前馈输出恒为 0（链路空转）~~ | `application/gimbal.c:121` | 审查时 `horizon_torque = 0` → `feedforward_gravity_calc()` 返回 `0 × cos ≡ 0`，通路通但前馈零贡献 | ✅ **V3.0.1 已标定**：`horizon_torque = -0.23057`（`smallYaw_horizen_torque1.csv`） |
| 30 | **前馈输入仍是目标角；且挂到了位置环** | `application/gimbal.c:20-32` | V3.0.3 改回重力补偿 `feedforward_gravity_calc(id, -smallPitch_angle)`，输入依旧是 `cmd.pitch` 换算的**目标**角（`cos` 相位基准也不是水平面）。且这次挂在 `pid_position` 上 —— 位置环输出是**速度目标 rad/s**，而 `horizon_torque` 是**力矩 N·m**，量纲不匹配，等于往速度目标里加了一个 0.3 rad/s 量级偏置 | ❌ 未修复（V3.0.3 量纲问题加重） |
| 31 | ~~前馈命名与实际接线错位~~ | `application/gimbal.c:13-14,26,170` | V3.0.3 已把结构体成员 `smallYaw_ff` / `smallYaw_ff_id` 改成 `smallPitch_ff` / `smallPitch_ff_id` | ✅ **V3.0.3 已修复** |
| 32 | **死区分支把前馈一起冻结** | `modules/pid.c:142-145` | `\|error\| <= dead` 时 `output = last_output`，`f_out` 不参与求和 → 稳态（误差≈0）时重力补偿被冻成历史值，而这正是它唯一有用的工况。当前 `dead` 全 0（仅 `error` 恰为 0 时触发）才未暴露 | ❌ 未修复 |
| 33 | `feedforward` 模式检查恒真、初始化无保护 | `modules/feedforward.c:16,34` | `feedforward_mode_e` 只有一个枚举值，`mode != feedforward_mode_gravity` 永不成立，等于没有模式保护；`feedforward_init()` 未判 `malloc` 返回值、`idx++` 无 `FEEDFORWARD_CNT(4)` 越界保护 | ❌ 未修复 |
| 34 | **`message_center` 返回 `void*`、ID 硬编码** | `application/message_center.h`、`.c` | 已接入 19 处（`cmd` 8 / `gimbal` 4 / `shoot` 2 / `robotTask.serialTask` 5）；`void*` 无类型安全，调用方转错类型编译器不报错；ID/CAN 是各模块注册值的**硬编码副本**，改接线需同步改这里；电机分支恒返回缓冲、不判 `*_getData()` 返回值，未注册时返回全 0 旧数据；`MC_remote` 离线返回 `NULL`。另：多任务并发取同一类型会争用同一 `static` 缓冲（本工程数据同源，实际无影响） | ⚠️ V3.0.2/V3.0.3 已接入，隐患保留 |
| 35 | ~~前馈 `last_angle` 跨失能状态不复位~~ | — | V3.0.2 的目标角差分实现已在 V3.0.3 注释掉，`last_angle` 不再存在 | ✅ 已随改型失效 |

### 6.4 与旧版说明文档的差异

仓库根目录的 `README.md`（描述前身 `Sentry-MDK` 主线的设计）在以下各处**已与 `Sentry-MDK-27` 不一致**，阅读时需以代码为准：

| README 描述 | `Sentry-MDK-27` 实际 |
| --- | --- |
| `application/motor_config.c` 集中放电机与 PID 参数表 | **已删除**，参数直接写在各 `xxx_init()` 里 |
| `modules/debug.c` 串口在线整定 | **已删除** |
| 达妙 J4340 挂在底盘（小陀螺由 DM 驱动） | 底盘不再含 DM（`chassis.c:123-160` 整段注释），小陀螺的 DM 驱动已移除，但替代路径未接通（见 §6.1#1） |
| `Shoot` 线程 2 ms | 实际 **5 ms**（`RTOSTask/robotTask.c:184`） |
| 上电有校准门禁 | 门禁已恢复（V2.1.1，见 §6.1#5） |
| 云台角度反馈由宏 `CMD_MODE_GIMBAL_FROM_IMU` 切换 | 无该宏，`gimbal_work()` 无条件用 IMU |
| 底盘跟随默认开启 | V3.0.3 起确实已打开（`application/cmd.h:31`）；V3.0.0~V3.0.2 期间该宏仍是注释状态 |

---

## 7. 参数速查

### 7.1 机械参数（`application/chassis.c:73-77`、`application/gimbal.h:18`）

| 参数 | 值 | 单位 |
| --- | --- | --- |
| 底盘半径 `chassis_radius` | 280 | mm |
| 轮毂半径 `tyre_radius` | **72.0**（V3.0.0 实测修正，原 78.9） | mm |
| 小陀螺目标转速 `top_rotate_speed` | 5.0（`cmd.c:566`） | rad/s |
| 拨盘孔数 `SHOOT_DAIL_CNT` | 9 | 个 |
| 摩擦轮失能阈值 | 1.0 | rpm |
| big pitch 抬头角 `GIMBAL_ENABLE_BIGPITCH_ANGLE` | 88（V2.1.2） | deg |

### 7.2 电机 PID

| 对象 | 环 | kp | ki | kd | max_i | maxout | 周期 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 底盘 M3508 | 速度 | **350** | 5 | 0 | 1000 | 8000 | 5 ms |
| 摩擦轮 M3508 | 速度 | **200** | 0.1 | 0 | **120** | 8000 | 5 ms |
| 拨盘 M2006 | 速度 | 140 | 1.0 | 0 | 3000 | 30000 | 5 ms |
| DM yaw | 速度 | **1.1** | **0.005** | 0 | **0.1** | **8.0** | 2 ms |
| DM yaw | 位置 | **14.0** | 0 | **80.0** | 0 | 10.0 | 2 ms |
| DM big pitch | **PVM** | — | — | — | — | — | 2 ms |
| DM small pitch | 速度 | **1.1** | 0.01 | 0 | **0.1** | 10.0 | 2 ms |
| DM small pitch | 位置 | **30.0** | 0 | 0 | **0.0** | **12.0** | 2 ms |
| 底盘跟随 | 位置 | **8.0** | 0 | 0 | 1.0 | **5.0** | 4 ms |
| IMU 加热 | 位置 | 0.05 | 0 | 0 | 0.88 | 1.2 | ~100 ms |

> DM 位置环的 `maxout` 单位是 N·m。V3.0.0 起三轴 MIT 帧上限统一为 `PMAX π / VMAX 30 / TMAX 10`；超过 `TMAX` 的 MIT 帧会被 `DM_motor_sendMIT()` **整帧拒发**（不是限幅）。
>
> **big pitch 已改走 PVM（位置速度模式）**：位置环由电机内部执行，`gimbal_work()` 只下发 `(目标位置 88°, 限速 3 rad/s)`，上表的 kp/ki 不适用——**该模式尚未验证**。
>
> V2.1.1 → V2.1.2：big pitch 位置 `kp 6.0 → 16.0`、`maxout 3.0 → 5.0`；速度 `ki 0.05 → 0.02`、`max_i 4.0 → 1.5`；温控 `kp 0.10 → 0.05`、`maxout 0.9 → 1.2`。
>
> V2.1.2 → V3.0.0：yaw 位置 `10/0/400 → 14/0/80`、速度 `0.5/0.05/0.5/10 → 1.1/0.005/0.1/8`；底盘速度 `kp 400 → 350`；跟随环 `0.1/10 → 8.0/5.0`；big pitch 改 PVM。
>
> **V3.0.0 → V3.0.1：无 PID 参数改动。** 本批次只做审查；但上表 small pitch 两行已按当前代码 `gimbal.c:136-157` 校正（原表记的 `1.0 / max_i 1.0` 与 `22.0 / maxout 9.0` 是过期值）。
>
> **V3.0.1 → V3.0.2**：small pitch 速度 `kp 1.0 → 1.1`、`max_i 0.20 → 0.18`、`feedback_alpha 0.4 → 0.0`；摩擦轮 `kp 60 → 200`、`max_i 500 → 120`（比例更硬、积分更小，方向相反，需上车确认超调）。
>
> **V3.0.2 → V3.0.3**：small pitch 速度 `max_i 0.18 → 0.1`、`feedback_alpha 0.0 → 0.5`；位置 `kp 25 → 30`、`max_i 2.0 → 0.0`；摩擦轮不变。

### 7.3 `cmd` 限幅与阈值（`application/cmd.c:557-613`）

| 项 | 值 | 单位 |
| --- | --- | --- |
| 前进最大速度 `forward_speed` | 1.0 | m/s |
| 横移最大速度 `turn_speed` | 1.0 | m/s |
| 底盘自转最大 `chassis_rotate_speed` | 5.0 | rad/s |
| 小陀螺目标转速 `top_rotate_speed` | **5.0**（V3.0.0） | rad/s |
| 小陀螺最大 `chassis_top_speed` | 5.0 | rad/s |
| 键鼠位移速度 `keyboard_moveSpeed` | **0.3**（V3.0.0） | m/s |
| 键鼠云台灵敏度 `keyboard_rotateSpeed` | **0.005**（V3.0.0，注释建议 ≤0.05） | 单位/拍 |
| 云台旋转速度 `gimbal_rotate_speed` | 1.0 | 单位/拍 |
| pitch 速度 `pitch_speed` | 1.0 | 单位/拍 |
| yaw 角度范围 | 30° ~ 210°（中心 120° ± 90°） | deg |
| pitch 角度范围 | **−60° ~ 60°**（中心 0°，V2.1.1 起） | deg |
| 摩擦轮目标转速 `fric_speed` | 80 | rpm |
| 拨盘发弹频率 `dial_speed` | 30 | 发/秒 |
| 摩擦轮触发拨轮量 | ≥ 100 | — |
| 开火触发拨轮量 | ≥ 600 | — |
| 遥控死区 | 50 | — |
| 小 yaw 机械中位 `small_yaw_init` | 0 | deg |
| pitch 机械中位 `pitch_init` | 0 | deg |

### 7.4 前馈参数（`application/gimbal.c:20-32`）

> **V3.0.3 起前馈已改回重力补偿**（V3.0.2 的「目标角差分」整段被注释）。

| 项 | 当前值 | 说明 |
| --- | --- | --- |
| 公式 | `τ = horizon_torque · cos(θ)` | `feedforward_gravity_calc()`，θ 为 `-smallPitch_angle` |
| 挂载对象 | `small_pitch_motor.pid_position.feedforward_f` | ⚠️ 位置环输出是**速度目标 rad/s**，这里塞的是**力矩 N·m**，量纲不匹配（§6.3#30） |
| 输入 | `gimbal->data.smallPitch_angle`（**目标角**） | 不是实际姿态角；零点是机械中位而非水平面 |
| `horizon_torque` | **-0.30057** | V3.0.1 为 -0.23057，V3.0.3 重新标定 |
| `feedback_alpha` | **0.5** | small pitch 反馈一阶低通（V3.0.2 曾为 0.0） |
| 限幅 | 无独立限幅 | 受位置环 `maxout = 12` 与 DM `TMAX = 10 N·m` 约束 |

> 正确形态见 §5.6.1：输入应为实际姿态角 `IMU.filter_roll`（当前 `gimbal.c:23-24` 里那两行被注释掉了）+ 水平零点偏移，且应挂在**速度环**（力矩域）。

---

## 8. 里程碑与下一步

### 8.1 已达成

- ✅ 底盘全向/麦轮逆解 + 四轮速度闭环（V1.1.0 实装，**V2.1.0 上车验证**）
- ✅ 遥控 + 视觉双控制源，统一的模式位域
- ✅ IMU 恒温校准 + Mahony/卡尔曼双算法可切换
- ✅ 视觉通信链路（USB CDC + 通用帧 + 断线守护）
- ✅ 发射机构（摩擦轮 + 拨盘）实装（**V2.1.0 上车验证**）
- ✅ 云台 **pitch 双轴**（big pitch 抬头 88° + small pitch 瞄准）接入 IMU 反馈闭环（**V2.1.1 上车验证**，V2.1.2 参数加硬）
- ✅ 云台 **yaw** 闭环（MIT + IMU 位置 / 陀螺速度，kp14 / kd80 / 速度 1.1）——**V3.0.0 上车验证**
- ✅ **小陀螺**（5 rad/s，`workFlag=2` 路径打通）——**V3.0.0 上车验证**
- ✅ **底盘跟随**（kp 8 / maxout 5，改读 DM yaw 编码器）——**V3.0.0 上车验证**
- ✅ **键鼠控制**实装：WASD 位移、鼠标云台、Q 抬头低头、Shift 小陀螺（V3.0.0）
- ✅ 底盘解算方向、轮径（72 mm）、姿态角符号修正（V3.0.0）
- ✅ 云台三轴 DM 电机独立 ID、迁至 CAN2、MIT 帧参数按实测重设（V2.1.1）
- ✅ IMU 校准门禁恢复，yaw 修正量不再取上电瞬间值（V2.1.1）
- ✅ PID 模式位化、前馈独立成模块（`feedforward`，V3.0.1 起替代废弃的 `feedback`）
- ✅ 观测通道按验证对象切换：底盘双列 CSV（V2.1.0）→ 云台双列 CSV（V2.1.1）
- ✅ **yaw 振荡定量定案**（V3.0.1 数据分析）：1.75 Hz 极限环（`yaw1`）与 3.1 Hz 余振（`yaw2`）均为**回路模态**（频率 ∝ `kp`），与机械谐振无关；速度反馈加低通的相位代价已算清（α=0.8 在 3.1 Hz 只衰减 0.13 dB，却吃掉 −9.9° 相位）
- ✅ **四路代码审查完成**（V3.0.1）：DM/PVM 链路的三个断点、视觉通信的两处无界拷贝、USART6 调试口"全 0x00"的定性、前馈的四个问题 —— 均已在 §6 建档
- ✅ USB 初始化时机修复：`MX_USB_DEVICE_Init()` 移到 `main()`（V3.0.1）
- ✅ **`message_center` 统一数据出口落地并接入**（V3.0.2）：13 个类型（底盘/云台/发射/IMU/遥控/视觉）按注册 ID 转发，application 层 + `serialTask` 共 19 处数据读取全部改为 `MC_getData()`
- ✅ 前馈改型：small pitch 由「重力补偿」改为「目标角差分」并移到位置环（V3.0.2，已在 V3.0.3 改回）
- ✅ **视觉链路改走 USART1 并打通收发**（V3.0.3）：PA9/PB7 115200、`USART1_IRQHandler`、无 DMA 时退回 `ReceiveToIdle_IT`
- ✅ **vision/serial 8 处修复**（V3.0.3）：无界 `memcpy`、`data_len` 校验、`Serial_receive` 空 `hdmarx`、`vsnprintf` 返回值等
- ✅ **上位机发送示例**（V3.0.3）：`上位机示例/vision_sender.py`，自检与固件 CRC 逐字节一致

### 8.2 下一阶段（建议顺序）

1. **big pitch PVM 收尾** —— 先把 §6.3#16（空指针）、#24（单轴失败全轴停发）、#25（NaN/负值）修掉，再按 `docs/DM_motor代码审查.md` §5.6 的排查顺序接模式写入、本地状态同步与 `pidWork` 模式判断；若 PVM 调不顺，退回 MIT + MCU 闭环；
2. **yaw 余振阻尼** —— 3.1 Hz 余振 ζ≈0.01，先把速度环 `kp` 提到 1.6（内环 ≈3.6 Hz）、位置环收到 10~12，再按 `.analysis_yaw/` 的方法补阶跃/频响记录；
3. **前馈三处收尾** —— V3.0.3 已改回重力补偿，但还差三件：①输入换成实际姿态角 `IMU.filter_roll` + 水平零点偏移（`gimbal.c:23-24` 的代码还在注释里）；②把 `feedforward_f` 从**位置环**挪回**速度环**（力矩域），否则 N·m 与 rad/s 量纲混用（§6.3#30）；③改完重新标定 `horizon_torque`（`-0.30057` 是"目标角 + 位置环"这一版的）；
4. **USART6 调试口定位** —— 先烧 `0x55 / 0xAA` 图样自检（§3.16 三），把"接线 / 极性 / 波特率"三者区分开；**USART1 现在被视觉占用（PA9/PB7）**，要挪调试口得另找空闲串口或先确认 USART6 的硬件问题；
5. **发射机构单发与射频控制** —— 补 `workFlag == 4`，修连发不下发摩擦轮（§6.1#6），并给连发加最小间隔；
6. **加固通信层** —— `data_len` 校验与 `vision.c` 的 40 字节冗余缓冲已在 V3.0.3 修掉（§3.18 三），剩余：给视觉加**帧同步/流式解析**（当前一帧被拆成两段就丢）、`vision_sendData` 的阻塞发送（1.8 ms/帧）；
7. **视觉闭环联调** —— 视觉分支的位语义相反（§6.1#11）与开火分支不可达（§6.1#10）要先修；
8. **提交 V3.0.3** —— V3.0.0 = `37df4da`、V3.0.1 = `6dc3569`、V3.0.2 = `4df9ad4`；V3.0.3（`message_center` 接入、USART1 视觉、vision/serial 修复、上位机示例）建议单独一次提交；
9. **同步更新根目录 `README.md`** —— 按 §6.4 的差异表逐条修正，或直接用本文替换其中的架构章节；
10. **补齐飞书文档对应内容** —— 见文首说明。

---

## 附录 A · 提交记录

```
（未提交）  2026-12-14  V3.0.3（v303）联调批次 2：message_center 接入 19 处；视觉改走 USART1（PA9/PB7）并补全收发；vision/serial 8 处越界与状态机修复；前馈改回重力补偿并改名 smallPitch_ff；CMD_CHASSIS_FOLLOWING 打开；新增 上位机示例/vision_sender.py
4df9ad4  2026-12-12  V3.0.2（v302）联调批次：新增 message_center 统一数据出口；small pitch 前馈由重力补偿改为目标角差分并移到位置环；摩擦轮 kp 60→200 / max_i 500→120；serialTask 改看摩擦轮转速
6dc3569  2026-12-07  V3.0.1（v301）审查批次：三份调参数据定案（yaw1 1.75 Hz 极限环 / yaw2 3.1 Hz 余振 / 速度反馈 α 相位代价）+ DM·PVM、视觉通信、USART6 调试口、前馈四路代码审查；USB 初始化提前到 main()
37df4da  2026-11-29  V3.0.0（v30.0）云台 yaw / 小陀螺 / 底盘跟随上车验证；键鼠控制实装（位移 / 小陀螺 / 抬头低头）
         ↳ 含 2026-11-20  V2.1.2 云台 big pitch 参数调整：kp 6→16、maxout 3→5、抬头角 86°→88°
c8ad9ab  2026-11-19  V2.1.1 已验证云台 pitch
1343ab3  2026-11-16  V2.1.0 底盘与发射机构上车验证，修复若干缺陷
fb3960b  2026-11-09  V2.0.0 新增云台及发射机构，待验证
3853388  2026-11-02  V1.1.0新增底盘
4096da6  2026-10-31  V2.0版本，重写cmd
2e5c330  2026-10-23  发射机构实装与前馈模块化，DJI 电机接口带 CAN 口
1e674ef  2026-10-21  IMU 恒温校准与 Mahony 融合，DJI 电机型号/CAN 口解耦，新增 PWM 与发射机构骨架
6228c3a  2026-10-20  26.10.20更新
7859a56  2026-10-14  重构与视觉通信协议
d6b4e5b  2026-10-09  完善所有 .h 文件注释
4a6a056  2026-10-09  加入与视觉通信协议
7068f3f  2026-10-07  加入 usb 驱动
0b9ae3f  2026-10-06  10/06更新
a510607  2026-10-06  IMU 卡尔曼滤波，增加宏定义切换：变速小陀螺、云台角度反馈来源
12c31b4  2026-10-05  加入矩阵运算及卡尔曼滤波器
c87a1c7  2026-10-01  更新
2fe830e  2026-10-01  更改 cmd 代码：底盘跟随模式开启功能
d9ef3f3  2026-09-27  README
3670885  2026-09-27  暑假短学期版本-底盘及小陀螺-无云台
38fcde4  2026-09-27  麦轮底盘电控代码（解算同全向轮底盘）
f54c2d8  2026-09-27  底盘跟随v1
```

> 2026-11-16 仓库重建，当前 git 历史只保留 `1343ab3` 一个根提交；`1343ab3` 之前的哈希在本仓库内已不可达，上表按迁移前的记录整理，仅作版本追溯之用。

## 附录 B · 源码清单

| 模块 | 文件 | 行数 | 职责 |
| --- | --- | --- | --- |
| 指令 | [cmd.c](application/cmd.c) / [cmd.h](application/cmd.h) | 767 / 124 | 模式解析、限幅、键鼠、状态汇总 |
| 底盘 | [chassis.c](application/chassis.c) / [chassis.h](application/chassis.h) | 277 / 79 | 逆解 + 四轮速度环 |
| 云台 | [gimbal.c](application/gimbal.c) / [gimbal.h](application/gimbal.h) | 252 / 58 | 三轴位置环 + IMU 反馈接管 |
| 发射 | [shoot.c](application/shoot.c) / [shoot.h](application/shoot.h) | 178 / 51 | 摩擦轮 + 拨盘 |
| DJI 电机 | [DJI_motor.c](modules/DJI_motor.c) / [DJI_motor.h](modules/DJI_motor.h) | 455 / 145 | M2006/M3508/GM6020 双环 |
| DM 电机 | [DM_motor.c](modules/DM_motor.c) / [DM_motor.h](modules/DM_motor.h) | 686 / 338 | MIT/PVM/PVT/闭环 + 寄存器读写 |
| PID | [pid.c](modules/pid.c) / [pid.h](modules/pid.h) | 159 / 130 | 7 位模式的可裁剪 PID |
| 前馈 | [feedback.c](modules/feedback.c) / [feedback.h](modules/feedback.h) | 107 / 105 | 速度/加速度/摩擦/重力补偿 |
| 姿态 | [IMU.c](modules/IMU.c) / [IMU.h](modules/IMU.h) | 441 / 159 | 解算 + 滤波 + 温控 + 校准 |
| 传感器 | [BMI088.c](modules/BMI088.c) | 225 | 6 轴 IMU SPI 驱动 |
| 滤波 | [kalman_filter.c](modules/kalman_filter.c) / [mahony.c](modules/mahony.c) / [matrix.c](modules/matrix.c) | 187 / 176 / 315 | 三种姿态算法实现 |
| 通信 | [protocol.c](modules/protocol.c) / [vision.c](modules/vision.c) / [crc.c](modules/crc.c) | 71 / 119 / 116 | 通用帧 + 视觉 + CRC8/16 |
| 输入 | [remote.c](modules/remote.c) / [deamon.c](modules/deamon.c) | 124 / 87 | DBUS 解析 + 掉线守护 |
| 底层 | [bsp_can.c](bsp/bsp_can.c) / [bsp_spi.c](bsp/bsp_spi.c) / [bsp_usb.c](bsp/bsp_usb.c) / [bsp_pwm.c](bsp/bsp_pwm.c) / [bsp_dwt.c](bsp/bsp_dwt.c) / [serial.c](bsp/serial.c) | 3171 / 4481 / 1134 / 1879 / 852 / 4111 B | HAL 薄封装 |
| 任务 | [robotTask.c](RTOSTask/robotTask.c) | 248 | 初始化 + 9 个任务体 |

---

*最后更新：2026-11-20 · 对应 **V2.1.2**（工作区，未提交；基线提交 `c8ad9ab` 为 V2.1.1）*
