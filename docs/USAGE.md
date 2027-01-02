# 智能搬运机器人工程使用说明（USAGE）

> 本文件随功能与脚本变更同步维护，供现场调试及 GitHub 同步发布使用。

## 1. 硬件安全门禁（操作实车前必读）

所有涉及串口连接、电机通信检查、烧录或实车动作的自动化流程均受 `collab/HARDWARE_GATE.md` 保护：
- 默认状态为 `authorized: no`，程序将自动拒绝打开 `COM` 串口。
- 现场允许只读检查或实车调试前，请**由操作者本人**确认急停与净空状态，编辑 `collab/HARDWARE_GATE.md`：
  ```text
  authorized: yes
  expires: 2027-01-02 02:00
  ```
- 调试结束或离开车辆后，务必改回 `authorized: no`。

## 2. 全车 7 电机 + OPS50 只读零动作通信体检

在不使能、不解锁、不下发任何运动指令的前提下，一次性核验：
- **STM32 主控与总线**：固件版本（`V1013` / `LENC1OPS50`）、CAN1 `ESR`、CAN2 `ESR`（`UL?`）、故障锁存（`UF?`）；
- **CAN1 四轮麦克纳姆底盘（500 kbps）**：`ID1` 左后、`ID2` 左前、`ID3` 右前、`ID4` 右后（`0x35` 实时零速 + `0x36` 编码器回读，查完自动 `C` 关桥）；
- **CAN2 三轴机构（1 Mbps）**：`ID5` 升降（X35）、`ID6` 伸缩（X28）、`DM-J4310` 回转（模式核验 + `UNR3C` 实时 24 V 母线电压回读）；
- **OPS50 定位模块（USART3 921600）**：50 Hz 帧递增、校准有效位与静止位姿。

运行命令（需已开启 `HARDWARE_GATE.md` 且车辆主电源 24 V 已上电）：

```powershell
& D:\python\python.exe -I -B -X utf8 .\tools\check_all_motors_readonly.py --port COM9
```

### 仅检查底盘与 OPS50

在有效门禁下运行以下只读命令。默认的全车体检仍会在 CAN2 错误锁存时中止。

```powershell
& D:\python\python.exe -I -B -X utf8 .\tools\check_all_motors_readonly.py --port COM9 --ignore-can2 --json
```

此选项把 CAN2 的 ESR 锁存记为警告，跳过 ID5、ID6、回转电机和回转电压查询。主控忙、已解锁或 CAN1 故障仍会阻止开桥。四轮分别读取零速、编码器和可选的 0x24 电压，电压单位为 mV。缺少电压回复时会显示警告。程序用主控时间戳和设备序号核验约 10 秒内的 50 Hz 定位流，电脑抽读快照。结束后核对 `C` 应答和 `E` 中的 `FLAGS=00000001`。通过仅代表本次底盘与定位检查通过。

## 3. 离线全量回归与任务预演（零硬件依赖）

- **全工程 C / Python / 历史回放离线回归**：
  ```powershell
  .\Run_Offline_Tests_NO_HARDWARE.ps1
  ```
- **仅运行 7 电机只读检测单测**：
  ```powershell
  & D:\python\python.exe -I -B -X utf8 .\tests_offline\test_check_all_motors_readonly.py -v
  ```
- **仅运行自主 OPS 位姿与分段控制单测（`pc_remote/ops_navigator.py`）**：
  ```powershell
  & D:\python\python.exe -I -B -X utf8 .\tests_offline\test_ops_navigator.py -v
  ```
  - `SegmentRunner(direction, distance_mm)`：无按键自主单段控制，复用 `PrecisionLine.translate()` 与 200 ms OPS + 四轮编码器停稳确认；
  - `PoseNavigator(forward_mm, left_mm, prefer_cardinal=True, align_start_yaw_deg=None, target_yaw_deg=None)`：支持起步航向对齐（`TurnRunner`）、高抓地正交分段、段间实测 OPS 位姿残差重投影及终点航向转向。
- **仅运行 OPS50 原地闭环航向对齐单测（`pc_remote/ops_turn.py`）**：
  ```powershell
  & D:\python\python.exe -I -B -X utf8 .\tests_offline\test_ops_turn.py -v
  ```
- **仅运行比赛两批任务状态机单测（`pc_remote/competition_mission.py`）**：
  ```powershell
  & D:\python\python.exe -I -B -X utf8 .\tests_offline\test_competition_mission.py -v
  ```
- **比赛任务码两批 24 条逻辑转移预演**：
  ```powershell
  .\Preview_Task_NO_HARDWARE.ps1 -Code '452+321+254+312'
  ```

## 4. 上位机遥控与离线轨迹复盘

### 仅底盘模式

双击 `启动_底盘OPS50_忽略CAN2.cmd`，相当于给 `pc_remote/keyboard_drive.py` 同时传入 `--ops50 --ignore-can2`。窗口不会自动连接或解锁。使用前确认现场允许相应操作，机构已独立固定，周围净空且能随时急停。只读授权期间仅使用上一节的体检命令。

- 此模式不查询三轴状态、回转电压或 CAN2 健康度，也不能检测升降、伸缩或回转的意外运动。机构面板、J/K/L 联动和单轮测试禁用。主控独立保护仍可拒绝使能或运动，遇到拒绝应停用并排查。
- 连接后等待四轮连续零速、编码器停稳和 OPS 零偏更新。四轮提供 0x24 读数时，电压必须完整、新鲜且在 20–28 V 内。无读数时显示未测。只有取得运动授权后才能按 Enter。若首次按键仅请求使能，需等待新反馈后再按 Enter。默认精细挡，松键制动，失焦或空格、Esc 触发停车。运动授权结束前锁定并断开。

- **OPS50 实时遥控与轨迹界面**：双击 `启动_整车遥控_OPS50.cmd`（初始未连接；断开时可点「轨迹复盘与路线」查看历史实测与仿真）。
- **离线复盘入口**：双击 `启动_离线复盘.cmd`（不访问串口）。
- **双智能体实时交互监控窗口**：双击 `collab\打开实时交互窗口.cmd`。

## 5. 底盘 OPS50 受控往返试验

### 纯 CAN1 固件

在项目根目录运行 `./Build_Firmware_ONLY_NO_FLASH.ps1 -DisableCAN2` 只生成固件，不烧录。此构建保留 EN1 和 OPS50，关闭升降诊断，并通过零波特率配置跳过 CAN2 外设初始化。三轴不可用，机构必须独立固定。此选项与 `-WithOPS` 互斥。直接用 CMake 配置时，`RC_DISABLE_CAN2=ON` 要求 `RC_ENCODER_MANUAL=ON`、`RC_EN1_OPS=ON`、`RC_LIFT_TRACE=OFF`。重新运行不带参数的构建脚本会恢复常规 CAN2 编译选项，板上固件保持不变。

烧录后核对整片回读，再按第 2 节仅检查底盘与 OPS50。检查 `U?` 中的 `ready=00` 和 `fault=0`。版本号与常规版相同，仅凭版本号无法确认 CAN2 已禁用。

### 选组、启动与中止

在项目根目录执行 `& D:\python\python.exe -I -B -X utf8 .\tools\run_chassis_ops_trial.py` 可离线预览路线。追加 `--probe-only` 需要硬件门禁，只在指定的 COM9 主控上读取版本、能力和诊断锁存，最后发送 C 并用 E 核验关桥。该步骤不打开 CAN1，也不使能电机。

**实跑会自动使能及运动。** 仅在人员撤出、机构固定、现场急停就绪且已测量场地时使用 `--live --clear-mm 前 后 左 右`。四个数分别为从同一起点出发，扣除车身旋转扫掠范围、制动距离和现场安全余量后的车心许可行程，单位为毫米。依次执行前后 600 mm、左右 500 mm、两对对角线各 400 mm、正反 90°。理想轨迹前伸 600 mm、左伸 500 mm、右伸约 283 mm，程序另留 26 mm 偏差余量。600 × 500 mm 场地无法执行全套路线。

可用 `--groups 1 2` 仅选直行与横移。组号 `3A`、`3B` 分别为右前和左前出发的对角线往返，`4` 为转向，须先确认直行与横移制动正常。选组始终按原顺序执行整对，省略时执行全部。每次启动以当前位置为新起点，分组前须复核实际位置、朝向和剩余净空。

脚本先检查诊断锁存，遇到非零 ESR 即退出。四轮模式运行期间不监控机构。使能前须取得四轮 20–28 V 电压、零速、同步编码器和 OPS 静止证明。主控需要约 3 秒静止学习，主机继续观察 400 ms，静止等待上限 9 秒。每段结束后复核停稳，任一保护触发即中止整套试验，不自动返航。轮端电压越界在本次连接内锁存，后续正常读数不能解锁。重复越界须停用并排查供电与驱动器。Ctrl+C 中止时程序尝试发零速、急停、失能并关桥。串口异常或未确认停车时，现场立即急停并核查车辆。

原始串口和逐帧数据保存在 `recordings/<会话>/events.jsonl`。查看 `trial_sample` 的四轮转速、位置、偏线和对角线推进比，查看 `trial_result` 的停稳误差与耗时，故障见 `trial_abort`。推进比由同一时间窗内的 OPS 沿线位移与出力轮推算位移相除得到，低速或样本不足时不据此判定打滑。

## 6. 树莓派视觉通信桥与对位滤波（离线模块）

- `pc_remote/pi_vision_bridge.py` 提供与 `Core/Src/pi_link.c`、`Core/Src/app.c` 逐字节一致的 18 字节 USART2 任务帧编解码（`encode_pi_task_frame` / `PiStreamDecoder` 滑动窗口重同步、5 字节 `OK` ACK 识别与 `Q?` 应答解析），以及像素到车体坐标映射（`camera_pixel_to_body_mm`）和多帧中值/跳变剔除/抖动锁定滤波器（`VisualOffsetFilter`）。
- 离线验证命令：`D:\python\python.exe -I -B -X utf8 tests_offline\test_pi_vision_bridge.py -v`（已纳入 `Run_Offline_Tests_NO_HARDWARE.ps1`）。

## 7. 三路料仓红外传感器（接线预留）

按主控板 H1 上的 **PB11 → PE15 → PE13 → PE11 → PE9** 定位。PB11 是 OPS 接收脚，跳过它，沿同一列朝 PE9 方向依次接三路数字输出。翻面时按丝印和针号识别。

| 车载料仓 | 传感器信号 | H1 针号 | STM32 引脚 |
| --- | --- | --- | --- |
| 1 | DO1 | 24 | PE15 |
| 2 | DO2 | 26 | PE13 |
| 3 | DO3 | 28 | PE11 |

- 编号对应比赛任务的车载位 1–3，随容器固定，不按颜色编号。GPIOE 还规划用于限位，后续限位分配需避开这三脚。
- 接线前将信号线与主控断开，分别测空仓和有料时的 DO 对共地电压，确认电平兼容及有效极性。开漏输出可上拉到 3.3 V，先核对模块自带上拉。仅有 AO 模拟输出时要另选 ADC 引脚。
- 建议每 5 ms 采样，先以连续稳定 50 ms 为确认条件。上电先记录初始状态。目标仓从空变有料表示放入，从有料变空表示离仓。离仓不能单独证明夹持成功。实测时分别用各色物料逐仓检查，确认其他两路不变。
- 本节仅记录选脚和判定建议，尚未启用固件采样。

## 8. 唯一控制界面启动入口与 V5.9 耦合算法

- **唯一控制入口**：工程根目录仅保留 `启动_小车控制界面.cmd`（以 `--easy` 顺畅统一模式启动 `pc_remote/keyboard_drive.py`），原 5 个分散 `.cmd` 文件已全部合并清理。
- **顶部模式切换（未连接时选择）**：
  - `整车控制（四轮+机械臂）`（默认）：基于 `EN1` 快速解锁四轮 + 机械臂三轴，非阻塞实时显示 OPS50 定位（不再因 OPS 零偏暖机死锁解锁），默认 `联动` 挡（20/30/40 RPM，可切换 `精细` / `原挡`），窗口失焦时仅平滑零速保持不拆三轴准备，`空格` / `Esc` 随时硬急停。
  - `仅底盘控制`：按一次 `Enter` 快速解锁四轮 `WASD / QE`，不碰 `CAN2` 机械臂。
  - `严格OPS50门禁`：保留原 `LG` 双重保护模式供正式赛速试验。
- **V5.9 运动学与再生制动保护**：`pc_remote/v59_kinematics.py` 记录了 V5.9 STEP 实测几何尺寸、三工位转盘 120° 索引与机械臂姿态耦合底盘限速；`pc_remote/ops_navigator.py` 新增 25.5–27.2 V 母线软减速保护，抑制高速制动过压。

