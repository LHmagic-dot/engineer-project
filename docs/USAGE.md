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
  - `PoseNavigator(forward_mm, left_mm, prefer_cardinal=True)`：默认采用高抓地正交分解（避开弱推进 2 轮斜行）并在段间用实测 OPS 位姿重投影消除前段过冲/偏线残差。
- **比赛任务码两批 24 条逻辑转移预演**：
  ```powershell
  .\Preview_Task_NO_HARDWARE.ps1 -Code '452+321+254+312'
  ```

## 4. 上位机遥控与离线轨迹复盘

- **OPS50 实时遥控与轨迹界面**：双击 `启动_整车遥控_OPS50.cmd`（初始未连接；断开时可点「轨迹复盘与路线」查看历史实测与仿真）。
- **离线复盘入口**：双击 `启动_离线复盘.cmd`（不访问串口）。
- **双智能体实时交互监控窗口**：双击 `collab\打开实时交互窗口.cmd`。
