# 电机参数辨识（Rs / Ld / Lq / 永磁磁链）

当前实现为显式触发的离线辨识，使用已有编码器、电流采样和 PWM 调制链。正常使能不会自动辨识。支持单独 Rs/Ld/Lq、单独磁链、完整流程三种模式；Qt 版 MotorTune 已同步增加辨识界面，参见 [上位机操作说明](../../motor_controller_hmi/docs/PARAMETER_IDENTIFICATION.md)。

## HFI、异步验证和事务存储（2026-12-01）

- 修复 HFI 的 400 Hz / 5 ms 整周期混叠：载波在每个控制周期更新，反馈按前一拍输出相位同步解调。保持每个扫描点的定子轴固定。响应幅度低于 5 mA 或最大/最小响应差异不足 5% 时拒绝对齐；该方法仍需要电机具有足够可测响应，最终结果经过 DC 锁定及极性验证。
- `mc_start_electrical_verification()` 只启动任务，替代前台阻塞的 `cal_verify_electrical()`。验证共用 `STATE_ELECTRICAL_ALIGNMENT` 的准备/唤醒/执行/退出边界，不修改零偏、方向或对齐有效标志，正常耗时约 12.3 秒，检查 9 个稳态点。
- `0xB1` 请求及 12 字节结束帧、`0xB2` 的 32 字节采样格式不变。接受请求后只产生分发 ACK，最终结果在硬件关断后发送。ISR 只发布样本，前台负责入队发送；未消费样本达到下一报告周期时以 ERR_COMM 停止，避免静默丢样本。最终结果排在最后一个样本之后，队列满时保留待发状态。`0x40 00` 可取消验证，终态 ERR_CANCELLED=26；两套上位机均提供验证停止入口。
- 参数保存采用 V4 记录：版本/长度/内容/代数参与校验，最后写提交标记，并回读验证。加载时分别校验两个槽并按代数选择最新有效记录；保存只擦写非当前有效槽。读取状态不确定时拒绝写入。Flash 出厂区始终只读；EEPROM 使用相同的提交语义。
- 可读取 V1/V2/V3 参数，下一次显式保存升级记录格式；旧版固件不保证识别 V4，降级前应导出参数。校验前检查长度，损坏记录不会引起越界读取。当前有效槽未提交替代记录前始终保留。
- 回归新增 `tests/run_config_storage_tests.py --build-dir ... --msvc`：逐字节模拟 Flash 擦除、EEPROM 失效标记、正文和提交写入的掉电，验证旧有效参数保留、主槽损坏回退、旧格式迁移、代数回绕、读失败拒写和出厂区回退。对齐回归增加凸极 RL 模型、反向编码器、无凸极拒绝和采样超时；协议回归覆盖异步验证、取消、重复启动与队列背压。
- 最终 Keil 普通/扫频构建 ROM 为 47,124 / 54,716 B，RW+ZI 为 10,456 / 11,520 B；扫频主数据区余 2,904 B，应用 Flash 预算余 580 B。三环与 sweep 函数代码段保持不变，普通/扫频下 FSM、对齐及辨识函数代码段一致。Python 14 项测试、C++ core/session 测试和完整 MotorTune 构建通过。
- 本轮保留用户已完成的 CAN 池和 CRC 常量表优化；未修改编码器 SPI、正常三环或扫频算法。构建和仿真不替代实机 HFI 电流、角度精度和 ISR 最坏耗时测试。

## 电角对齐也由 FSM 调度（2026-11-30）

`mc_start_electrical_alignment(method)` 是前台启动接口，`ERR_NONE` 仅表示接受请求。旧的同步 `mc_align_electrical()` / `cal_elec_align_ex()` 调用路径已移除，工程内调用者已同步修改。`STATE_ELECTRICAL_ALIGNMENT` 每拍调用 `cal_alignment_step()`，与三环、辨识和 sweep 互斥。所有方法使用 `foc_calibration.c` 的只读默认配置；不分配堆内存，不复制整份配置到运行上下文。

- 前台在短临界区准备上下文并请求状态，在开中断条件下唤醒驱动，再检查状态/故障/所有权后授权执行；唤醒过程中停止会阻止授权，已晚到的硬件使能也会关闭。
- 控制中断统一采样；对齐步骤只做有界推进，不调用 delay、不重复采样、不唤醒驱动、不发送 CAN。阶段耗时使用硬件计时器差值，包含 16 位回绕处理，整个任务上限 30 秒。
- 对齐算法只报告结束/失败；FSM 负责停止或故障退出。`motor_disarm` / `motor_shutdown` 在硬件关闭后通知对齐上下文，释放所有权。此前终态不可被前台读取。
- 成功返回 IDLE，不自动启动三环、辨识或 sweep；停止返回 IDLE，故障进入 FAULT。主动停止结果为 `ERR_CANCELLED=26`，不新增硬件故障；算法失败保留具体错误，配置恢复到开始前的 offset/direction/有效标志。
- `auto_align_electrical` 仅决定启动时是否请求一次对齐。自动请求在 runtime 和通信初始化后的第一次 `mc_poll()` 发起，手动停止/对齐优先；已完成标志和自动开关不会阻止手动重做。
- Ud 保留正反整周扫角、极对数校验、90°跟随和返回检查。双点在方向翻转后重新测量两点，并在极性探针后重新锁定再验证；Uq 双点验证其 d 轴参考角，区别于 Uq 单点的零角定义。HFI 按控制周期推进载波，在固定定子轴上注入；丢弃每点前 2 周期，再同步解调 8 周期，扫描半周。弱信号、响应差异不足或采样节拍异常时失败；DC 锁定和极性检查确定最终零偏，适用性仍需实机验证。

### 命令和结果

`0xAB` 启动负载仍为空（默认方法）或一个方法字节 0..4。请求仅接受单播；成功接受后不立即发成功结果，前台 poll 等最终结果后发送原有 14 字节应答。`0x7E COMMAND_ACK` 只表示分发完成。错误拒绝立即回复，不能静默丢弃忙状态请求。

结果包含 error/method/direction/flags/对齐后电角/offset/探针电流；使用保存的结果而非发送瞬间的电机参数。回复队列满时保留待发送状态，空间可用后再入队；广播流量不会吞掉单播请求的延期回复。每个启动请求自动回复一次，队列中的 payload 是完整快照。

新增 `0xAB` 负载 `FF` 为只读最近结果查询，格式不变：已结束返回最近结果；正在执行不伪造终态，原始请求继续等待；没有结果返回 ERR_STATE。新固件支持此扩展，旧固件可能返回参数错误。自动对齐不会产生无请求的 0xAB 推送，但结束结果可以查询。结果仅保存在 RAM，下一次已接受请求或复位会替换/清除它。

两套上位机（Python GUI、C++ MotorTune）都保留最终应答语义，增加停止和读取最近结果；取消错误单独显示。重复启动被阻止，等待 35 秒后报告结果未知，不自动重试物理对齐。C++ 会话层也拒绝把第二次启动排在未结束任务之后。停止命令的 ACK 不替代对齐的最终结果。查询可恢复丢失结果，但现有帧没有操作编号；只支持单主机、每电机单个在途对齐，不声称支持跨复位、多主机或任意重试的严格请求关联。

成功只更新运行配置；Flash 保存仍由用户显式操作。断电/升级复位后不能承诺补发 RAM 中的结果；上位机应显示结果未知并重新查询设备状态。

### 回归入口

- `tests/run_alignment_fsm_tests.py --build-dir ...`（可加 `--sweep-enabled`）：真实 FSM 和对齐算法，16 组 Ud 方向/极对数组合、全部方法、所有 Ud 阶段停止、唤醒取消/故障、外部失能、调制故障、超时、任务交接及原有只读验证。
- `tests/run_alignment_protocol_tests.py --build-dir ...`：提取实际回复队列/命令分支，验证延迟终态、队列满重试、广播隔离、快照、重复请求和只读查询。
- 保留普通控制、CST profile、sweep、辨识以及电流偏置回归；Python 上位机对齐测试和 C++ 会话测试覆盖 ACK 不能替代最终结果。
- ARM 构建和代码段比较仅证明软件构建及静态隔离，不替代实机电流、对齐精度或 ISR 最坏耗时测量。

2026-11-30 历史构建记录：普通/sweep 两种 Keil 构建通过，ROM 分别为 46,148 / 53,700 B；新增常驻 RAM 120 B，sweep 的 RW_IRAM1 占用 0x37F0 / 0x3830（余 64 B，未缩减栈或调整链接区）。三环及 sweep 算法代码段与改动前一致；FSM、辨识、对齐对象在两种构建下完全一致（忽略编译命令元数据）。

真实对齐/FSM 仿真、延期回复队列、普通/CST/sweep 调度、电流偏置、Python 上位机 13 项测试以及 C++ core/session/demo 三组测试通过。普通与 sweep 辨识集成测试均已通过（早期主机测试程序启动曾被 Windows 拒绝，最终构建已实际执行并输出 PASS）。辨识数值模型通过，两种 ARM 构建的辨识对象一致。

原有 `check_sweep_isolation.py` 的隔离检查通过，但最后的 sweep ISR 禁除法检查仍因既有 `VDIV` 指令失败；本次未改 sweep 算法。未烧录，未进行实机验证。


## 正常控制与 sweep 的职责（2026-11-30）

参数辨识是正常固件的维护/标定状态，与三环共用采样、编码器、PWM、故障处理和参数存储。收到指令后暂停正常控制分支，由辨识状态独占输出；完成、取消或失败后回到失能状态。它不是每次三环运算中的在线估计，也不会与三环同时写 PWM。

`FOC_SWEEP_ENABLED` 只选择 RUNNING 状态下的控制执行分支，不决定参数辨识是否存在，也不改变控制模式枚举、支持列表或默认模式。宏定义回到 `project/APP/FOC/sweep/sweep_config.h`，可在工程全局 Define 中覆盖。

| `FOC_SWEEP_ENABLED` | RUNNING 控制分支 | 参数辨识与控制模式 |
|---|---|---|
| `0`（默认） | 正常三环/已有控制模式；无 sweep 调用 | 参数辨识常驻，完整模式定义保持不变 |
| `1` | sweep 分支；未开始测量时保持零电流，不执行普通目标 | 参数辨识仍常驻，完整模式定义保持不变 |

控制中断入口 `foc_control_loop()` 只计算外环节拍、更新采样、执行实时保护、调用 FSM 并发布耗时统计。FSM 的 RUNNING 状态调用 `foc_run_running()`，由这个位于 `foc.c` 的控制实现入口按宏选择正常三环或 sweep；Rs/Ls、磁链状态调用 `foc_ident_run_isr()`。每拍只执行一个输出分支，外层不再二次判断 RUNNING。FSM、辨识及控制模式列表均不包含 sweep 宏。

```text
控制中断 → 外环节拍 → 采样/编码器/Park → 实时保护 → foc_fsm_loop → 耗时发布
                                                     ├─ RUNNING → foc_run_running → 三环 / sweep
                                                     ├─ RSLS、FLUX → foc_ident_run_isr
                                                     ├─ ELECTRICAL_ALIGNMENT → cal_alignment_step
                                                     └─ IDLE、FAULT → 不执行控制算法
```

`foc_fsm_loop(m, outer_tick, loop_start_ticks)` 仅允许控制中断调用；节拍和 sweep 时间戳由同一采样入口传入。布尔量 `outer_tick` 为真表示执行外环，运行时 `outer_loop_skip` 仍是原分频计数。正常算法和电流/调制代码仍保留在 `foc.c`，未搬入状态机。

普通使能也在前台完成：`mc_enable → foc_fsm_request_running` 检查准入，将运行使能标志置为 WAKING 并请求 RUNNING，在开中断状态唤醒驱动，再检查故障、状态和取消标志后提交 READY。WAKING 期间 ISR 只采样、检查保护和处理状态，不输出三环/sweep。提交时重置外环计数，使首个有效控制拍更新外环。重复使能已准备好的 RUNNING 不重复唤醒。

`motor_disarm/shutdown` 将运行使能标志清为 OFF；ISR 不再调用 `motor_arm` 或自动重新使能。`mc_disable` 在短临界区即时关断并请求 IDLE/FAULT，不再从前台调用 FSM 执行循环。退出运行后准备新的辨识，或者停止辨识后立即使能，均以当前上下文/使能标志决定清理，避免旧的已进入状态关断新任务。使能标志使用运行时结构原有填充空间，不改变存储配置或通讯协议。

CST 控制段耗时在 `foc_run_running` 内测量，采样耗时及整拍耗时仍由控制入口统计，FSM 状态处理不计入算法段；保留原详细计时开关与 DWT 回绕处理。

调用关系：前台命令 → `foc_fsm_start_identification()` 组织准备与驱动唤醒 → `STATE_RSLS_CALIBRATION` →（完整流程）`STATE_FLUX_CALIBRATION` → 停机并回到 IDLE；硬件故障进入 FAULT。`foc_fsm_request_calibration()` 请求 Rs/Ls 或磁链时同样调用准备入口，避免仅修改枚举却没有辨识上下文。

驱动唤醒会延时，必须在前台完成。准备上下文和请求标定状态在同一临界区发布，驱动唤醒在开中断的前台执行，最后确认上下文、状态和驱动仍有效才允许 ISR 测量。唤醒期间 ISR 不输出辨识电压；期间的取消、故障或新状态请求会使提交失败，不覆盖新请求。完整流程切换到磁链状态继续同一轮数据，不重新初始化。

`foc_fsm_next_state()` 仅设置目标状态及待进入标志，不检测或取消辨识，不改写调用者的目标。`foc_fsm_loop()` 用 `fsm_active_state` 记录已进入状态，在执行器中统一调用 `on_exit → on_enter → on_run`；保留原 `fsm_enter_pending`，保证同一拍内 IDLE→RUNNING 的重新进入仍会重置 PID、触发首拍外环。

辨识模块的 `prepare/begin/run_isr/on_disarm` 不调用 FSM、MC 命令层或驱动启停 API。前两个由前台启动请求调用；`run_isr` 只推进测量并返回阶段，终止阶段由 FSM 在同一中断内关断；`on_disarm` 是唯一的上下文释放入口，清除 owner/ready 和电压请求，保留已完成结果或失败原因。原来的 `foc_ident_stop()` 及适配器内部关断路径已删除。

启动请求统一检查 KTH71 标定互斥，`mc_start_calibration` 的辨识类型直接转交该入口，避免 MC 和适配器重复准入。适配器只检查当前电机状态、参数、采样与电气条件。驱动唤醒未成功会报告 `FAILED / EXTERNAL`；期间收到的取消/故障结果不会被覆盖。

| 路径 | 关断与状态归属 |
|---|---|
| 正常完成、算法失败 | `run_isr` 返回终止阶段 → FSM 当拍 `motor_disarm` → `on_disarm` 释放一次 → 请求 IDLE |
| 显式停止 | `foc_fsm_stop_identification` 关断活动任务并请求 IDLE/FAULT；重复停止或无活动辨识时不干扰 RUNNING |
| 公共故障 | 原 `foc_on_fault_latched` 调用 `motor_shutdown` → `on_disarm` 释放 → 请求 FAULT；辨识不另建故障停机链 |
| 状态退出到 IDLE | `on_exit` 不重复关断，由原 IDLE 进入动作统一执行 |
| 状态退出到其他非辨识状态 | `on_exit` 仅在仍持有辨识上下文时关断；保留调用者的目标状态 |
| Rs/Ls→磁链 | 沿用同一上下文，不关断、不重新准备 |

保留两类有目的的幂等保护：显式停止后进入公共 IDLE 时，原安全入口仍会确保输出关闭，但不会再次释放辨识上下文；驱动唤醒期间若收到停止/故障，唤醒返回后仍需关断一次，因为底层唤醒可能在停止之后完成。公共电压保护的即时关断和故障入口的休眠关断也保持原职责。未为了减少调用次数改动正常控制及 sweep 的公共安全路径。

上位机停止和维护指令使用 `foc_fsm_stop_identification()`，即时撤销输出并请求 IDLE（锁存故障则 FAULT）。底层状态设置器不承担使能准入策略，仍原样登记目标。执行器只允许已提交 READY 且硬件使能的 RUNNING 执行输出；裸状态赋值缺少前台准备时会回到 IDLE，不会唤醒驱动。面向应用的 `mc_enable/foc_fsm_request_running` 仍拒绝从标定态直接使能。不要把裸状态赋值当作辨识启动或急停接口。

保留的跨模块接口仅用于实际协作：`motor_disarm/shutdown` 通知活动任务释放输出，CAN 分发扫频协议、暂停竞争调试流并调用批量发送接口，普通电流目标到达时中止活动 sweep。扫频启用宏、录波判定、20 Hz 监督频率策略和每次 3 帧发送预算归 sweep 模块；公共 CAN 源文件不再包含 sweep 条件编译。公共 `mc_interface.h` 也不再引入辨识内部头文件。

当前 sweep 适配器仍只实现 CST 电流环测量，其启动条件由 `foc_sweep.c` 自己检查。共享控制模式 API 不再因为启用 sweep 而拒绝速度/位置模式，但这不意味着当前 sweep 已实现速度/位置环测量。后续扩展这些测量只需修改 sweep 的执行及准入逻辑，不必修改全局模式列表或辨识模块。两种分支复用同一电流 PID 和调制实现。

首次使用：电流零偏和电角对齐 → 手动启动参数辨识 → 检查并应用 → 按需保存 → 显式使能正常控制。

异常后：停机并处理故障 → 清除故障回到 IDLE → 必要时重新对齐 → 通过同一辨识指令重试。清故障、上电和普通使能均不会自动开始辨识；故障仍锁存时拒绝启动，重新辨识失败不会覆盖原参数。

参考职责划分：`dex-con-firmware-v5/motor_control/src/app/FOC/DFOC.c` 的 `FOC_IRQ()` 在 `CALIB_RUNNING` 时调用 `calib_foc_irq()` 后返回；`foc_jnzim/stm32-servo-drive/src/main.c` 通过 `RUN_MODE` 选择 `foc_sysid_step()` 或 `foc_trajectory_step()`。本次采用其运行入口组织方式，保留本工程已有 Rs/Ld/Lq/磁链算法、20 kHz 时基及保护阈值，不直接搬用参考工程的 25 kHz 标定常量。

## 源码对照与取舍（2026-11-30）

以下按 GitHub 当日默认分支源码核对，并结合本工程的中断调度方式取舍：

| 参考 | 源码中可见的做法 | 本工程取舍 |
|---|---|---|
| [ODrive `Axis::run_state_machine_loop`](https://github.com/odriverobotics/ODrive/blob/master/Firmware/MotorControl/axis.cpp) | 请求组成任务序列，由轴状态机调度电机标定，并根据返回结果推进或回到 IDLE | FSM 调度已有标定状态并解释完成/失败，不在通用 setter 内做辨识策略；本工程无 RTOS，不照搬阻塞任务链 |
| [SimpleFOC `characteriseMotor`](https://github.com/simplefoc/Arduino-FOC/blob/master/src/common/base_classes/FOCMotor.cpp) | 显式执行 Rs/Ld/Lq 测量，检查电流采样条件，测量过程包含延时 | 保留显式测量入口；20 kHz ISR 每拍只推进一次，不把阻塞测量循环放进 ISR |
| [VESC `mcpwm_foc_measure_resistance / measure_res_ind`](https://github.com/vedderb/bldc/blob/master/motor/mcpwm_foc.c) | 测量操作锁定控制接口，检查故障，退出时停止输出并恢复临时设置 | 由显式标定操作占用输出，取消/故障/退出释放资源；本工程不临时改写正常 PID，结果先保留、显式应用再保存 |
| [moteus `ISR_DoControl / ISR_DoMeasureInductance`](https://github.com/mjbots/moteus/blob/main/fw/bldc_servo_control.h) | 电感测量有独立模式及 ISR 分发，和普通电流/位置控制分支分开 | 使用已有标定状态分发，同一拍只有一个输出执行者；其启动校准与电感测量用途不同，不混同为完整电参数辨识 |

前述 dex-con 的标定 IRQ 分支与 foc_jnzim 的 sysid/trajectory 分发支持同样的单执行者边界；结合本工程已有 FSM，归宿是“正常固件内的显式维护状态”。sweep 仍只在 RUNNING 控制入口切换分支，不参与辨识生命周期。

## 前提与范围

- 三相 PMSM，已知极对数，电流采样方向/增益正确，电流零偏校准完成。
- 本次上电后必须先完成电角对齐，使 `motor_runtime(m)->electrical_align_done` 为真。仅在存储中存在 offset 不满足此条件。
- 从 IDLE、功率级未使能且无故障状态启动。与 KTH71 自校准、扫频、正常运行互斥。
- 磁链阶段需要空载自由旋转。速度单位始终是**电机轴 rad/s**，不乘减速比；例如 20 rad/s 约为 191 rpm。
- Rs/Ld/Lq 阶段仍会施加电压，q 轴交流注入会产生振荡转矩。转子位移超过 0.12 电角 rad，或轴速超过 1 rad/s 时退出，不会继续使用移动后的数据。
- 本实现不自动识别极对数、编码器方向、惯量 J、摩擦或齿槽转矩。`MC_CAL_SEQUENCE` 表示完整电参数辨识；编码器与抗齿槽的旧占位入口仍返回 `ERR_NOT_IMPL`。

## 流程和计算

1. **Rs**：d 轴电流依次为 `current_a / 2`、`current_a`。无须已知 Rs/L/PID，使用限幅电压积分器建立电流；每级等待 0.8 s，随后平均 0.2 s，计算 `Rs = (Ud2-Ud1)/(Id2-Id1)`。同方向两电流点可减小固定导通压降造成的偏差；电流跟踪误差和波动超过门限即失败。
2. **Ld、Lq**：分别向对应轴注入正弦电压，等待 32 个整周期，测量 64 个整周期。电压与电流均取基波幅值，计算 `L = sqrt((U1/I1)^2-Rs^2)/(2πf)`。实际频率为 `fs/round(fs/f_requested)`；注入幅值不超过 `min(injection_v, 0.5*Rs*current_a)`。要求电流基波超过 5 mA、电抗可分辨，并排除过大非基波成分。幅值法不依赖 PWM/ADC 固定相移，但不能消除实际采样和功率级的幅频误差。
3. **磁链**：使用辨识得到的 Rs/Ld/Lq 构建独立的限流电流调节器，轴速给定在 2 s 内爬升；速度稳定后积分 1 s。计算 `ψf = [∫(Uq-Rs*Iq-ωe*Ld*Id)dt - Lq*ΔIq] / ∫ωe dt`，其中 `ωe = pole_pairs*ωshaft`。总流程最多 30 s，旋转建立阶段最多 8 s；转速不稳定、限压或堵转均拒绝结果。

输出为等效相电阻 Ω、dq 电感 H、永磁磁链 Wb，采用与现有 Park 变换一致的相峰值 dq 约定。对于表贴式、低凸极电机，可用 `(Ld+Lq)/2` 作为 Ls；有凸极性时应保留独立 Ld/Lq。

电压由**调制后的占空比差值和母线电压**重构，再转换到转子 dq 坐标；没有直接用未经限幅的 PID 请求作为辨识电压。它仍是估算的端电压，尚未补偿死区、MOSFET/驱动器导通电阻、线缆电阻和电流传感器增益误差。低阻电机尤其需要台架对照，不能把仿真精度当成实机精度。

公式背景：[Microchip PMSM dq 电压方程](https://onlinedocs.microchip.com/oxy/GUID-AAAF8F97-D139-4A93-A154-AA3C6EE6BB22-en-US-1/GUID-007091E0-0021-4359-A50B-127AF65C0B1C.html)。

## 固件 API

前台启动/停止头文件：`project/APP/FOC/foc_fsm.h`；配置默认值、查询与应用头文件：`project/APP/FOC/identification/foc_identification.h`。

```c
motor_handle_t *m = motor_get_handler();
ident_config_t cfg;
foc_ident_status_t status;

foc_ident_defaults(m, &cfg);
/* 按电机实际能力设置电流、限压、转速及跳闸阈值。 */
error_t err = foc_fsm_start_identification(m, IDENT_ALL, &cfg);

/* 前台轮询，不等待阻塞辨识；控制中断自动推进流程。 */
foc_ident_status(&status);
/* status.stage == IDENT_DONE 且 status.result.valid == 3 时，检查结果后： */
err = foc_ident_apply(m);  /* 仅更新 RAM 中的 config.param */
/* 需要掉电保存时再执行原 motor_config_save(&m->config) / CAN 0x4D。 */

foc_fsm_stop_identification(m);        /* 可随时请求停止；无活动辨识时无副作用 */
```

默认设置仅作为起始值：0.3 A 测试电流、3 V 电压上限、0.2 V 注入峰值、200 Hz 注入、20 rad/s 目标轴速、1 A 电流跳闸、30 rad/s 轴速跳闸。**默认值仍必须通过现有配置限值校验**，不满足时返回错误，不会扩大保护阈值。

普通应用入口为 `mc_start_calibration(MC_CAL_SEQUENCE)`：使用板级默认值一次完成 Rs→Ld/Lq→磁链。`MC_CAL_RSLS/MC_CAL_FLUX` 可分步执行。先单独 Rs/Ld/Lq，再单独磁链时，需要先应用前一轮结果；`IDENT_ALL` 在同一轮内部直接使用新辨识的 Rs/Ld/Lq，无须中途应用。

辨识期间原配置与正常运行 PID 不变。只有完成并显式应用后才更新参数，不自动重整定正常运行 PID。若从启动到应用期间电机本体配置被改变，则拒绝应用，以免混用旧配置下的结果。

## CAN-FD v1

沿用 `[序号, 命令, payload...]` 帧头，以下偏移均相对 **payload**。所有新命令只接受节点单播，忽略广播。

| 命令 | 功能 | 请求 payload |
|---|---|---|
| `0xC0` | 启动/停止 | 2 字节：version=1、action，使用板级默认配置；或至少 16 字节的完整配置，见下表 |
| `0xC1` | 查询阶段、错误及结果 | version=1 |
| `0xC2` | 应用成功结果到 RAM | version=1；只能 IDLE、未使能、无锁存故障时执行 |

`0xC0` action：0=停止，1=Rs/Ld/Lq，2=磁链，3=完整流程。停止只需 `[1,0]`。常用完整辨识直接发送 `[1,3]`；启动的扩展配置形式保持兼容，7 个参数必须全部提供。短启动必须恰好 2 字节，完整形式允许 CAN-FD DLC 尾部填充。以下均指命令 payload，不包含已有 CAN 协议头。

最小操作序列：`C0 [1,3]` 启动 → `C1 [1]` 查询至完成 → `C2 [1]` 应用 → 按需使用原 `4D` 保存。停止使用 `C0 [1,0]`；异常处理后重新发送同一启动指令即可，无须切换固件或修改编译宏。

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u8 | version=1 |
| 1 | u8 | action |
| 2 | u16 BE | 测试电流 mA |
| 4 | u16 BE | 电压上限 mV |
| 6 | u16 BE | 注入峰值 mV |
| 8 | u16 BE | 注入频率 Hz |
| 10 | u16 BE | 目标轴速，0.01 rad/s |
| 12 | u16 BE | 瞬时电流跳闸 mA |
| 14 | u16 BE | 轴速跳闸，0.01 rad/s |

例如完整流程默认参数 payload：

```text
01 03 01 2C 0B B8 00 C8 00 C8 07 D0 03 E8 0B B8
```

三个命令均返回 28 字节 payload（加 2 字节帧头后填充至 CAN-FD 32 字节）：

| 偏移 | 类型 | 含义 |
|---|---|---|
| 0 | u8 | version=1 |
| 1 | u8 | 此次 API 调用结果 `error_t`；0 表示请求成功，不代表辨识已经完成 |
| 2 | u8 | 阶段：0 IDLE、1 RS_LOW、2 RS_HIGH、3 LD、4 LQ、5 SPIN、6 FLUX_SAMPLE、7 DONE、8 FAILED、9 CANCELLED |
| 3 | u8 | 辨识错误：0 OK、1 BAD_CONFIG、2 CURRENT、3 MOTION、4 TIMEOUT、5 SIGNAL、6 NONFINITE、7 VOLTAGE、8 EXTERNAL、9 TIMING |
| 4 | u8 | 有效位：bit0=Rs/Ld/Lq，bit1=磁链；中途、失败、取消均为 0 |
| 5..7 | u8[3] | 保留 0 |
| 8 | u32 BE | 已执行的辨识采样时间 ms |
| 12 | float32 BE | Rs，Ω |
| 16 | float32 BE | Ld，H |
| 20 | float32 BE | Lq，H |
| 24 | float32 BE | ψf，Wb |

`0xC0` 启动成功受理后不立即返回操作结果，`0x7E` 仅确认命令分发。FSM 完成、失败或取消并关闭功率级后，前台发送一次 `0xC0` 最终应答，与电角对齐 `0xAB` 一致。启动被拒绝则立即返回 `0xC0` 错误；主机不得自动重发启动。

等待期间以 `0xC1` 查询进度和最近结果（建议 10 Hz）；它不消费最终应答。最终应答的 byte 1 为成功 0、取消 26、锁存故障 20、算法超时 4、其他辨识失败 9；byte 3 保留具体辨识错误。`0xC1` 的 byte 1 仍表示查询操作是否成功，应同时检查阶段与辨识错误。发送队列拥塞时保留最终结果，入队后不再自动重复发送；故障清除不会改写已冻结的结果。

上位机停止优先使用原失能命令 `0x40 [0]`，同时保留原 `0xC0` 请求等待最终应答，避免同命令应答歧义。兼容 `0xC0 [1,0]` 停止：有待完成事务时只发送原事务的一份终态，没有事务时即时回复当前状态。主机结果等待上限建议 35 s（算法内部总超时 30 s）；丢失结果可查询，但不得视作成功或自动重新启动。通信没有新增心跳条件。

## 保护和资源

- 采样中断检查相电流/dq 幅值、静止位移、轴速、非有限值、母线电压裕量和周期偏差；DWT 先按无符号周期数求差再换算时间，正确跨越 CYCCNT 回绕。
- 保留现有硬件故障、过温、母线及软件保护路径。若配置了不适用于静止电流分布的缺相检测阈值，可能提前触发现有保护，需结合实机电流波形确认原因。
- 完成、取消、失败、外部 disarm/shutdown 都撤销辨识的 PWM 控制权并关闭功率级；故障状态保持锁存。成功结束也不恢复原运行模式的输出。
- 启动时驱动唤醒在前台执行，避免将毫秒唤醒延时放进 ADC ISR；结果快照、停止和应用使用短临界区。
- 参数写入/保存入口改为要求 IDLE 且硬件未使能，避免把标定状态当作“已失能”。进入 IAP 时先停止辨识。
- 没有扩展 `motor_config_t` 或更改 Flash 格式、Bootloader 和分区。共享标定三角函数实现以减少代码重复，正常控制仍保留内联计算。

## 验证与实机步骤

2026-11-30 FSM 统一调度验证：

- 普通和 sweep 构建各重新编译链接 66 个 ARM 对象，均通过。ROM 分别 46,736 / 54,300 B（上限 55,296 B）；sweep 普通 RW 区仍为 `0x3778 / 0x3830`，余量 184 B，总 RW+ZI 14,240 B，未增加静态 RAM 占用。
- 两配置下真实辨识引擎、适配器、FSM 和协议回归通过：Rs/Ld/Lq/磁链数学模型，保护与时序错误，PWM 电压重构，显式应用，故障后手动重试，FSM 单拍推进及 Rs/Ls→磁链转换。
- 新增生命周期回归通过：状态 setter 无测量/停机副作用且不改写目标；通用执行器退出辨识；无上下文状态不能启动测量；硬件停止通知不跳转 FSM；唤醒期间 100 次 ISR 不测量、不写 PWM；唤醒期间停止、故障和其他状态请求使启动失败；同拍停止再启动可重新准备。
- 精简回归还编译真实 `mc_start_calibration/mc_stop_calibration` 函数：完成、算法失败、停止及故障只释放一次上下文；同一路径不连续重复关断；重复停止、无辨识时停止不影响 RUNNING；驱动唤醒失败区别于用户取消；已有非辨识标定停止保留故障优先级。
- 与统一调度前的 ARM 对象比较，正常三环算法、电流/调制、开环控制以及全部 sweep 模块的相应代码段/重定位保持一致；控制入口和 FSM 调度已调整。
- 新增前台/中断边界回归通过：唤醒期间及硬件已唤醒但尚未提交时 ISR 均不输出；停止、故障、外部关断和不同状态请求可取消使能；唤醒失败不会留在 RUNNING；重复使能不重复唤醒；外部失能和裸 RUNNING 请求均不会触发 ISR 自动启动。真实 `mc_disable` 的测试覆盖即时停机、KTH71 停止和不执行控制循环。
- 验证同拍“运行停止→辨识启动”和“辨识停止→运行使能”不被旧状态退出动作打断，sweep 当拍结束不会继续执行其他控制分支。详细 CST 计时开启和关闭两配置的原耗时字段断言通过。
- 普通三环、CST、安全准入、PID 重置和同拍停机再使能回归通过；sweep 互斥分发、零电流等待、前台发送调度回归通过。
- ARM 对象核对：普通/sweep 的电流控制和调制代码相同；辨识三个对象和 FSM 对象在普通/sweep 两配置下完全相同（忽略编译命令元数据）；`foc_identification.o` 无 FSM/MC 调用，也不调用驱动启停 API；状态 setter 仅调用运行时句柄查询，无辨识/硬件生命周期调用；辨识 ISR 仅由 FSM 调用。
- 原有 `check_sweep_isolation.py` 最后的“ISR 不含除法”检查仍在未修改的 `sweep_engine_step` 的 `VDIV.F32` 处失败；不能声明整个旧脚本通过。新增的结构/对象隔离检查均通过。
- 未烧录，未进行实机辨识精度、中断最坏耗时、临界区耗时或驱动唤醒交错的硬件验证。

2026-11-27 软件验证：

- `tests/run_identification_tests.py`：真实 C 引擎的连续 dq 电机模型、独立 Ld/Lq、PWM 更新延迟、磁链、过流、NaN、位移、无信号和堵转；真实适配器/FSM/协议的拒绝启动、停止、故障、时序、母线、PWM 电压重构、查询及显式应用均通过。
- `tests/run_control_mode_tests.py --cc C:/Qt/Tools/mingw1310_64/bin/gcc.exe`：CST、模式切换、速度限制与故障互锁通过。
- 电角对齐回归、PWM 输出保护测试通过；采样窗口测试的调制、ADC IRQ、板级 PWM 检查通过，末尾原电流测试程序执行被 Windows 拒绝，不能声明整个采样套件通过。
- 实际 Keil ARM Compiler 5.06 工程 66 个对象重新编译链接通过，默认扫频配置保留。ROM 55,072 / 55,296 B，余量 224 B；普通数据区 14,200 / 14,384 B，余量 184 B，另有原编码器状态区。后续扩展必须继续检查资源。
- 原扫频回归未通过：transport 的丢帧断言失败；后续 integration 测试仍引用已移除的 `SWEEP_MULTISINE` / `foc_sweep_start` / `sweep_result_t` 等旧接口，运行脚本还引用不存在的 `sweep_prepare.c`。这些测试及扫频实现未在本次修改中修复。
- 未连接硬件、未烧录，也未证明真实电机上的辨识精度和新增 ISR 最坏执行时间。

从仓库根目录复现新增测试：

```powershell
python motor_controller/tests/run_identification_tests.py --build-dir D:/temp/foc-ident-tests
python motor_controller/tests/run_control_mode_tests.py --build-dir D:/temp/foc-mode-tests --cc C:/Qt/Tools/mingw1310_64/bin/gcc.exe
python motor_controller/tests/build_sweep_firmware.py --build-dir D:/temp/foc-ident-arm
```

首次实机：确认电流零偏与电角对齐 → 按额定电流配置注入及跳闸阈值 → 单独 Rs/Ld/Lq，检查参数重复性和 LCR/电阻测量对照 → 应用结果 → 空载低速磁链辨识 → 检查不同转速下的磁链一致性 → 应用并按需保存。先检查中断耗时、电流波形及 `TIMING` 状态；辨识失败时保留原配置，依据错误原因调整测试条件。
