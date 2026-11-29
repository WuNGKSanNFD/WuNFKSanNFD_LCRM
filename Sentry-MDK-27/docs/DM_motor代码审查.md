# DM_motor 代码审查（2026-11-29）

> 范围：`modules/DM_motor.c` / `DM_motor.h` / `bsp/bsp_can.c`，对照 `application/gimbal.c` 当前配置
> 参考：达妙官方例程 `G:\RM\达妙 J4310\J4310-IMU\App\motor_J4310.c`（MIT 打包/解析一致）

---

## 结论

| 级别 | 数量 | 摘要 |
| --- | --- | --- |
| 🔴 P0 | 3 | `DM_instance[idx]->ID` 空指针、NaN/负值未校验、`pidWork` 单轴失败导致全轴停发 |
| 🟠 P1 | 3 | 滤波加在 big pitch 位置反馈上、滤波速率按回调而非 2ms、滤波状态从 0 起步 |
| 🟡 P2 | 8 | kd 半字节丢失、超限整帧丢弃、无超时/err 监控、mode 语义混用等 |

---

## 一、🔴 P0

### 1. `DM_instance[idx]->ID` —— 空指针 / 用错 ID（`DM_motor.c:371-372`、`423-424`）

```c
DM_instance[index_id]->tx_data.tx_data[0] = DM_instance[idx]->ID & 0xFF;
DM_instance[index_id]->tx_data.tx_data[1] = (DM_instance[idx]->ID >> 8) & 0xFF;
```

`idx` 是**已注册电机总数**（现在 =3），而 `DM_instance[4]` 数组只有 4 个槽、初值全 `NULL`：

- 注册 3 台时 `DM_instance[3] == NULL` → 解引用空指针，**读 `0x00000003` 地址 → HardFault**；
- 即使不崩，写的也不是目标电机的 ID。

**触发路径**：`DM_Motor_writeParameters()` / `DM_Motor_saveParameters()`，以及 `DM_Motor_mode()`（会调 writeParameters）。现在没有任何地方调用它们，所以是**潜伏**的；一旦为了切 PVM 模式去调 `DM_Motor_mode()` 就会当场 HardFault。

**修法**：两处 `DM_instance[idx]` → `DM_instance[index_id]`。

### 2. 发送前只校验正方向，NaN/负超限会变成满力矩（`DM_motor.c:206-215`）

```c
if(position > PMAX || speed > VMAX || torque > TMAX || kp > 500 || kd > 5)
    return DM_motor_error;
...
uint16_t t_des = (uint16_t)((torque + TMAX)/(2*TMAX)*4095);
```

- `torque = -11`（低于 −TMAX）能通过检查，`(uint16_t)` 转负浮点是未定义行为（AC5 实际饱和到 0）→ **变成 −10 N·m 满力矩**；
- `torque = NaN` 时 `NaN > TMAX` 为假 → 通过检查 → `(uint16_t)NaN` = 0 → 同样是 **−10 N·m 满力矩**。

NaN 不是空想：`pid.c:131` 在 `ki=0` 时算 `max_i/ki = 0/0`，位置环输出一旦经 IMU 传入 NaN 就会一路传下来。

**修法**：

```c
if(!isfinite(position) || !isfinite(speed) || !isfinite(torque) || !isfinite(kp) || !isfinite(kd))
    return DM_motor_error;
if(fabsf(position) > PMAX || fabsf(speed) > VMAX || fabsf(torque) > TMAX
   || kp < 0 || kp > 500 || kd < 0 || kd > 5)
    return DM_motor_error;
```

### 3. 单台电机失败 → 其余电机也停发（`DM_motor.c:640-665`）

```c
for(...) {
  if(pid_calculate(...) != pid_ok) return DM_motor_error;   // 提前 return，后面的电机不计算
}
for(...) {
  if(DM_motor_sendMIT(...) != DM_motor_error) return ...;   // 发送失败同样 return
}
```

任何一台（模式非法、CAN 邮箱满）都会让**本周期所有 DM 电机都收不到帧**。偶发一次没事，持续出错可能触发电机通信超时保护（取决于 REG_TIMEOUT 设置）→ 三轴同时掉。

**修法**：两处 `return DM_motor_error` 改成 `continue`（记录错误标志，循环结束后返回）。

---

## 二、🟠 P1（和你现在调试直接相关）

### 4. 滤波加在了 **big pitch 的位置反馈**上（`gimbal.c:71` + `DM_motor.c:176-180`）

当前配置：

| 轴 | feedback_alpha | 位置反馈来源 | 结果 |
| --- | --- | --- | --- |
| yaw | **0.0** | IMU（外部反馈，不过 CAN 滤波器） | 没滤波 |
| big pitch | **0.8** | **CAN 编码器** | **位置环里串了 17.8 Hz 低通** |
| small pitch | 0.0 | IMU roll | 没滤波 |

`DM_motor.c:179-180` 对**位置和速度用同一个 alpha**。big pitch 的位置环 `kp=7 / kd=0 / maxout=5`，位置反馈被低通延迟后，**相位裕度掉 5–20°（取决于实际回调频率，见下条），而 kd=0 没有任何阻尼可以抵**——这就是"加滤波后振荡更严重"的直接原因。

**建议**：位置反馈**不要**用这个滤波器。要么把 `feedback_alpha` 拆成 `speed_alpha` / `position_alpha`，要么只滤速度。big pitch 先回 0。

> 补充：`gimbal.c:233` 已经把 **yaw 的速度反馈也换成 IMU 陀螺**（`-IMU.gyro_z * GIMBAL_RPM_TO_RAD`），位置和速度都走外部反馈，所以 `feedback_alpha=0` 对 yaw 其实无所谓——**这个滤波器目前唯一生效的地方就是 big pitch**。也就是说，你们观察到"加滤波后振荡变严重"，对象多半是 big pitch，而不是 yaw。

### 5. 滤波速率是 CAN 回调速率，不是 2 ms（`DM_motor.c:176-180`）

滤波器写在 `DM_motor_canCallback()` 里，**每收到一帧反馈执行一次**。`alpha` 是按采样周期定义的：

```
tau = -dt / ln(alpha)        fc = 1/(2*pi*tau)
```

- 回调 **500 Hz（dt=2 ms）**：α=0.8 → τ=9.0 ms、fc=**17.8 Hz**
- 回调 **1 kHz（dt=1 ms）**：α=0.8 → τ=4.5 ms、fc=**35.5 Hz**（滤波变轻，滞后减半）
- 回调 **250 Hz（dt=4 ms）**：α=0.8 → τ=17.9 ms、fc=**8.9 Hz**（滞后翻倍）

**结论**：2 倍的速率误差就是 2 倍的截止频率误差。达妙 MIT 模式反馈通常在 1 kHz 量级，**必须实测**（在回调里对计数变量自增，1 s 后读出来）。
**建议**：把滤波从 ISR 挪到 2 ms 控制任务里执行，和环路同周期，`alpha` 就只和 2 ms 挂钩；或者保留在 ISR，但 `alpha` 按实测帧间隔反算 `alpha = exp(-2*pi*fc*dt_cb)`。

### 6. 滤波状态从 0 起步（`DM_motor.c:243` memset + `179`）

`rx_data.position/speed` 初值是 0。电机上电时若停在 2 rad，滤波输出要从 0 爬到 2，`alpha=0.8` 时约 50 ms——这段期间的反馈是错的，失能回零判定（`gimbal.c` 里 `fabsf(position) >= 0.5°`）会误判。

**修法**：加 `filter_init` 标志，第一帧直接把 raw 赋给状态。

---

## 三、🟡 P2

| # | 位置 | 问题 | 影响 | 修法 |
| --- | --- | --- | --- | --- |
| 7 | `DM_motor.c:229` | MIT 帧 kd 低 4 位恒为 0：`((kd_des<<4) & 0x0F)` | kd 永远丢失（达妙官方例程同款 bug）；现在 kd=0 无感，将来用 MIT 内部环会失效 | `((kd_des & 0x0F) << 4)` |
| 8 | `DM_motor.c:206-211` | 超限**整帧丢弃**而不是限幅 | 电机收不到帧 → 通信超时掉使能 | 限幅到 `±PMAX/±VMAX/±TMAX` 再打包 |
| 9 | 全文 | 没有通信超时/`err` 处理：`rx_data.err` 解出来没人看，反馈停了也继续用旧值 | 电机过温/过流/掉线时云台继续输出，直接掉头 | 记录每台最后收帧时间 + err，超时/非零就失能并蜂鸣 |
| 10 | `DM_motor.c:299-300` | `can_SendData` 返回值没检查，`workstatus` 照样置 `DM_enable` | 使能帧没发出去，软件以为已使能 | 检查返回值再置状态；失败重试 |
| 11 | `DM_motor.c:239-276` | `idx` 无上限检查（数组 4 个） | 注册第 5 台越界写 | `if(idx >= 4) return error` |
| 12 | `DM_motor.c:435-440` | `DM_Motor_mode()` 不更新本地 `control_mode`、不保存 Flash；且 `DM_PID=0x05` **不是达妙合法 CTRL_MODE**（合法：1=MIT/2=PVM/3=速度/4=PVT） | 本地状态与硬件不一致；真写进去电机进未定义模式 | 硬件模式与"软件闭环路径"拆成两个字段；只允许写 1/2/3/4 |
| 13 | `DM_motor.c:658-665` | 发送循环不判 `control_mode`，PVM/PVT 电机也会被发 MIT 帧 | 模式混用时电机收到错误帧型 | 发送前判模式 |
| 14 | `DM_motor.c:552` | `*(uint32_t*)&position` 违反严格别名 | 优化等级变化后可能读错 | 用 `memcpy`（PVM 那处已经是这么写的） |

---

## 四、建议的修复顺序

1. 先把 `DM_instance[idx]` 两处改掉（5 分钟，防 HardFault）；
2. `sendMIT` 加 `isfinite` + `fabsf` 校验（防 NaN 满力矩）；
3. `pidWork` 两处 `return` → `continue`（防单轴故障拖垮三轴）；
4. big pitch 的 `feedback_alpha` 先置 0，确认振荡消失；
5. 滤波若要保留：拆成 `speed_alpha`，挪到 2 ms 任务里执行，首帧初始化，并实测 CAN 回调频率；
6. 加通信超时/err 监控（哨兵无人值守，这条迟早要补）。

---

## 附：与官方例程的对照

`motor_J4310.c` 的 MIT 打包与本工程逐字节一致（包括 kd 低 4 位的写法），所以：

- 我们的 kd bug 是**沿用官方例程**的，不是自己写错的；
- 官方例程只有 MIT/PVT 两种模式，没有 PVM（0x02）和我们的 `DM_PID`（0x05）；
- 官方例程同样没有负值/NaN 校验，但它的调用者是上位机测试代码，风险比车上小。

---

# 五、位置速度模式（PVM）专项检查（2026-11-29 追加）

对照达妙官方 SDK `damiao.py`：

```python
POS_VEL_MODE = 0x100
def control_pos_vel(self, DM_Motor, pos, vel):
    can_id = id_ + Control_Mode.POS_VEL_MODE      # 0x100 + ID
    mydata = struct.pack('<f', pos) + struct.pack('<f', vel)   # 两个小端 float32
```

## 5.1 做对了的部分

| 项 | 代码 | 结论 |
| --- | --- | --- |
| CAN ID | `tx_id = ID \| 0x100`（`DM_motor.c:505`） | ✅ 与官方 `0x100+ID` 一致（ID≤0x0F 时 `\|` 与 `+` 等价） |
| 数据长度 | `len = 8` | ✅ 两个 float32 |
| 字节序 | `memcpy` 出 uint32 再逐字节右移（`500-513`） | ✅ 小端 ARM 上等价于 `struct.pack('<f')` |
| 字段顺序 | pos 在前、vel 在后 | ✅ |
| 寄存器值 | `DM_PVM = 0x02`（`DM_motor.h`） | ✅ 达妙 CTRL_MODE：1=MIT 2=位置速度 3=速度 4=PVT |
| 别名安全 | 用 `memcpy` 取位型 | ✅ 比 `DM_Motor_PVTcontrol` 里的 `*(uint32_t*)&pos` 规范 |

**帧格式本身没问题，问题在整条链路上。**

## 5.2 链路不通的 6 处

### ① 模式从来没写进电机（`DM_motor.c:239-276`）

`DM_motor_init()` 只把 `control_mode` 存进结构体，**从不写 REG_CTRL_MODE(0x0A)**。电机实际停在什么模式，取决于上次用 DM 调试工具存进 Flash 的值。如果电机是 MIT 模式，发 `0x100+ID` 的帧会被直接忽略。

### ② 切模式的函数会 HardFault（`DM_motor.c:435-440` → `358-382`）

`DM_Motor_mode(id, DM_PVM)` → `DM_Motor_writeParameters()` → `DM_instance[idx]->ID`（P0-1 空指针）。**所以现在没有任何安全方式把电机切到 PVM。**

### ③ 切完本地状态不同步，PVM 帧永远发不出去（`DM_motor.c:435-440` + `495`）

`DM_Motor_mode()` 不更新 `DM_instance[index_id]->control_mode`。于是：

```c
if(DM_instance[i]->control_mode != DM_PVM) continue;   // PVMcontrol 里
```

即使硬件切成功了，本地还记着 `DM_PID` → 循环直接跳过。

### ④ 没有任何地方调用 `DM_Motor_PVMcontrol()`（`DM_motor.c:488`）

`motorTask` 只调 `DM_Motor_pidWork()`。PVM 控制函数是死代码。

### ⑤ `pidWork` 的发送循环不判模式（`DM_motor.c:658-665`）

计算循环会跳过 `control_mode != DM_PID` 的电机（`626`），但发送循环无此判断，仍会给 PVM 电机发 **MIT 帧**（`MITconfig` 全 0，即零力矩）。两种帧型混发。

### ⑥ 参数零校验 + 初值为 0（`DM_motor.c:476-485`）

`DM_motor_setPVMconfig()` 不查 NaN/inf/超 PMAX。`PVMconfig` 被 memset 成 0——如果没设过就发帧，电机会**直接往 0 位置甩**。

## 5.3 跑通 PVM 的最小改动

```c
// 1) 先修空指针（P0-1）：DM_instance[idx] → DM_instance[index_id]
// 2) DM_Motor_mode 里同步本地状态
DM_instance[index_id]->control_mode = motor_mode;

// 3) 初始化时显式切模式（注册后、使能前）
DM_Motor_mode(0x01, DM_PVM);
HAL_Delay(10);
DM_Motor_saveParameters(0x01);   // 需要掉电保持才调用（同样受空指针影响）

// 4) 周期任务按模式分发
if(DM_instance[i]->control_mode == DM_PVM)
    DM_Motor_PVMcontrol();
else
    DM_Motor_pidWork();

// 5) setPVMconfig 加检查
if(!isfinite(position) || !isfinite(speed) || fabsf(position) > PMAX) return DM_motor_error;
```

## 5.4 语义提醒

位置速度模式里的 `vel` 是**电机内部位置环的速度前馈/限幅**，不是"以该速度转动"的独立指令。想要纯速度控制应该用**速度模式**（CTRL_MODE=3，帧 ID 0x200+ID，4 字节 float），现在工程里没有实现速度模式。

如果只是想验证 PVM 帧通不通：用 DM 调试工具把电机设成"位置速度模式"并保存，然后临时在 `motorTask` 里调 `DM_motor_setPVMconfig(0x01, 目标位置, 限速)` + `DM_Motor_PVMcontrol()`，用示波器/调试工具看电机是否响应目标位置。

## 5.5 ⚠️ 已用 DM 工具切成 PVM 之后的直接影响（2026-11-29 追加）

电机 Flash 里的 CTRL_MODE 已经是 2（位置速度），**固件必须跟着改，否则这台电机不再受控**：

| 现状 | 后果 |
| --- | --- |
| 固件仍只发 MIT 帧（`DM_Motor_pidWork`） | 电机在 PVM 模式收不到 `0x100+ID` 帧 → 不按 MCU 的 PID 走；具体行为取决于电机固件（保持不动 / 回上次目标 / 回 0），**上电使能前必须先确认** |
| `gimbal.c` 的 kp/kd/ki | 全部失效——PVM 是电机内部位置环（KP_APR/KI_APR/V_BW 寄存器） |
| `gimbal_work` 的 `setFeedbcak(IMU)` | 失效——PVM 的位置反馈固定是电机编码器，IMU 闭环解决的回差/噪声问题会回来 |
| `DM_Motor_pidWork` 发送循环不判模式 | PVM 电机每 2 ms 还会收到一帧 MIT（零力矩），两套帧混发 |

**两条路，不能混**：

- **A. 就用 PVM（电机内部环）**：`gimbal.c` 的 `control_mode` 改 `DM_PVM`；`motorTask` 里加 `DM_Motor_PVMcontrol()`；`gimbal_work` 每周期用 `DM_motor_setPVMconfig(id, 目标位置, 限速)` 下发；**使能前先把目标设成当前编码器位置**（防止上电回 0 甩头）；`pidWork` 发送循环补模式判断。内部环参数要用 `DM_Motor_writeParameters` 单独整定（先修空指针）。
- **B. 继续用 MCU 的 PID（这几天调的那套）**：用 DM 工具把电机切回 **MIT（CTRL_MODE=1）并保存**，否则 MIT 帧无效。

判断依据：如果 `gimbal.c`/`pid.c` 里的调参还要继续用，就是 B；如果想试电机自带位置环，就是 A。

## 5.6 PVM 发帧但电机不动 —— 排查顺序（2026-11-29 追加）

当前代码状态：big pitch `control_mode = DM_PVM`、`gimbal_work` 每周期 `setPVMconfig(bigPitch, 88°, 3)`、`motorTask` 同时调 `pidWork()` + `PVMcontrol()`。

按可能性从高到低：

| # | 可能原因 | 验证 | 处理 |
| --- | --- | --- | --- |
| 1 | **电机没使能**。DM 工具写模式会把电机置为失能；MCU 只在 `workFlag` 上升沿发一次 0xFC，本地 `workstatus` 仍是 `DM_enable`，不会重发 | DM 工具看使能灯/用手转电机是否"软"；拨一下档位重新使能 | 重新使能；建议加周期性（如 100 ms）使能重发 |
| 2 | **MIT 帧混发**。`pidWork` 的发送循环不判模式，每 2 ms 先给 0x102 发一帧零力矩 MIT，再发 PVM 帧 | 临时注释掉 `DM_Motor_pidWork()` 只留 `PVMcontrol()` | 发送循环加 `if(control_mode != DM_PID) continue;` |
| 3 | **模式没存进 Flash**。DM 工具改完没"保存参数"，或没重新上电 | DM 工具读回 CTRL_MODE(0x0A) 是否为 2 | 保存参数 + 重新上电 |
| 4 | **目标 = 当前位置**。big pitch 本来就在 88°，PVM 目标也是 88°，当然不动 | 拨抬头/低头开关让目标变 5° | — |
| 5 | **内部环参数为 0**。PVM 用电机内部位置环（KP_APR/KI_APR），若为 0 不出力 | DM 工具里用"位置速度模式"调试页手动发一帧 pos=1.0/vel=1 | 整定内部环或恢复默认 |
| 6 | **发送失败没发现**。`PVMcontrol` 丢弃 `can_SendData` 返回值，邮箱满时静默丢帧 | 加计数器统计返回值 | 记录错误并重试 |

**30 秒判定法**：在 DM 工具里手动发一帧 PVM（pos=1.0, vel=1）。
- 电机动 → 硬件/模式没问题，问题在 MCU 侧，按 1→2→6 查；
- 电机不动 → 模式/内部参数问题，按 3→5 查。

