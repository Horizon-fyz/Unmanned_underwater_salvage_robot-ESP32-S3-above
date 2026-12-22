# ESP32-S3 水上机器人主控制节点

> **ESP32-S3 AUV Surface Controller**
>
> 角色：核心控制 + 数据处理 + 指令分发  
> 硬件：**Waveshare ESP32-S3-ETH**（板载 W5500）+ 惯导模块（亚博 GPS+10 轴 IMU 一体）+ 4 ESC + 1 L298N + 2 舵机(PCA9685) + 云台 MPU6050

---

## ⚠️ 必读：操作前请先阅读参数总览文档

**本文档为快速入口，所有工程参数、协议、引脚定义、构建细节的唯一权威来源为：**

📄 **[ESP32-S3水上机器人项目参数总览.md](./ESP32-S3水上机器人项目参数总览.md)**

> 📌 **规则**：每次与本仓库交互（代码修改、配置调整、调试、烧录、问题排查）之前，必须先阅读上述参数总览文档，确保所有改动与文档一致。

配套远端（水下执行节点）文档：
📄 [`../ESP32-S3-below/ESP32-S3水下机器人项目参数总览.md`](../ESP32-S3-below/ESP32-S3水下机器人项目参数总览.md)

---

## 当前固件形态

> ⚠️ 当前固件为 **调试模式（仅电机 PWM + 渐变换向）**：`MOTOR_ENABLE = 1`、`REV_ESC_ENABLE = 1`、`MOTOR_L298N_ENABLE = 0`、`TEST_MODE = 0`；其余功能临时关停：`W5500_ENABLE = 0`（以太网/TCP Server 8080/8081）、`SERVO_ENABLE = 0`（PCA9685/云台舵机/云台规划）、`MPU6050_ENABLE = 0`（云台 MPU）、`NAV_ENABLE = 0`（惯导 UART2）、`NAV_GIMBAL_FB_ENABLE = 0`。

- **已启用（电机）**：4 路电调 PWM —— 推进 `ESC1=IO41(左) / ESC2=IO42(右)`：油门线 `0%=1100µs` 停、`1~100%=1141~1940µs`；反推方向档位 `REV1=IO39(左) / REV2=IO40(右)`：**只有两档** `1340µs=完全正 / 1790µs=完全负`（不算油门，油门完全由推进线决定）。输出由 `esc_ramp_task` 50Hz 渐变状态机执行：同向缓变（加速 50%/s、减速 80%/s）；**换向时先渐缓降到 0（1100µs）→ 零油门切换 1340↔1790 → 保持 100ms → 再按斜率升到目标油门**。控制入口：摇杆 TCP `speed/yaw`（代码保留，当前 `W5500_ENABLE=0` 暂不可用）与控制台 `l/r <-100~100>`、裸数字共用同一目标入口。`pw`/`cal` 手动直出会暂停渐变任务；TCP 失联保护（恢复 W5500 后生效）为立即停机。
- **暂时关停**（调试开关，见 `main.c` 顶部与参数总览 §0）：**W5500 以太网 + TCP Server 8080/8081**（`W5500_ENABLE=0`）、**PCA9685 舵机 + 云台运动规划 + PID 闭环**（`SERVO_ENABLE=0`）、**云台 MPU6050 + 姿态解算**（`MPU6050_ENABLE=0`）、**惯导模块**（`NAV_ENABLE=0`，`NAV_GIMBAL_FB_ENABLE=0`）、**L298N 滚筒**（`MOTOR_L298N_ENABLE=0`）。代码与接口均保留，恢复时把对应总开关置回 `1`。
- **已实现但当前依赖上述模块的功能**：UDP/TCP 上位机控制与远端转发、PID 实时监视工具 [tools/pid_monitor.py](./tools/pid_monitor.py)（`mon 1` 遥测 + 云台 PID 调参）、惯导船体方位显示、云台 4 秒标定后自稳闭环。恢复 W5500/舵机/MPU/惯导后即可使用，详见参数总览 **§0 / §1 / §2 / §3 / §5 / §6 / §7.7 / §7.9 / §7.10**。
- **暂未启用**：`status_report_task`（v5.12 已删实现，无数据源）。⚠️ **下潜/上升为纯手动**：上位机 `cmd=0x13` 沉浮手动推力 + 水面 L298N 滚筒 `cmd=0x10`；`cmd=0x11` 目标深度解析/转发保留但深度环不动作；水下**无失联保护**。

---

## 快速参考

| 项目 | 值 |
|---|---|
| 板卡 | Waveshare **ESP32-S3-ETH**（ESP32-S3R8, 8MB Octal PSRAM, 16MB Flash） |
| Flash / 分区 | **16MB**（W25Q128FS）；分区表 `SINGLE_APP`（app 1MB，当前占用约 305KB，剩余约 70%） |
| 固件形态 | **当前调试模式**：仅启用 4 路电调 PWM（推进 IO41/42 + 反推方向档位 IO39/40，`MOTOR_ENABLE=1`、`REV_ESC_ENABLE=1`、`MOTOR_L298N_ENABLE=0`）；关停 W5500、PCA9685/舵机、MPU6050、惯导、L298N（`SERVO/MPU6050/NAV/W5500_ENABLE=0`）；完整开关状态以 `main.c` 顶部及参数总览 §0 为准 |
| 默认 IP | `192.168.29.10` （静态；当前 `W5500_ENABLE=0`，恢复后 link up 由串口打印） |
| 默认网关 | `192.168.29.1` （静态；同上） |
| TCP Server 端口 | `8080`（上位机，`tools/tcp_console.py` 连接） / `8081`（水下远端转发，v9.3）；代码已实现，**当前 `W5500_ENABLE=0` 暂关停** |
| 失联保护 | **500ms**：收到过控制帧后超时无新帧 ⇒ 电调立即停机（`tcp_check_link_timeout()` → `esc_stop_all_immediate()`）+ 滚筒归零。⚠️ **只针对 8080 上位机**；水下侧无此保护；当前 W5500 关停不生效 |
| 状态回传（主→PC） | 云台 MPU6050 原始 6 轴 `type=0x01` **20Hz**（v8.1；当前 `MPU6050_ENABLE=0` 无数据源自动停发）+ **GPS `type=0x04` 定位 / `type=0x05` 运动+精度+时间 各 2Hz**（v9.1，数据来自惯导模块；当前 `NAV_ENABLE=0`）+ **远端沉浮状态 `type=0x03` 2Hz 透传**（v9.3，需水下在线）；当前 W5500 关停不发送 |
| 水下远端转发 | **代码已启用（v9.3，8081，当前 W5500 关停不运行）**：上位机帧按 `flags bit1` 转 **8B 子帧**下发（`0x10` 电机 / `0x11` 沉浮目标 / `0x13` 沉浮手动推力 / `0x20` 急停），远端 16B 状态帧 `type=0x02`/`0x03` **原样透传**回上位机；⚠️ 远端未接入时**丢弃不缓存**；控制台 `net` 看接入状态 |
| 沉浮手动推力 | **已实现（v9.4，cmd=0x13，当前 W5500 关停 / 仅电机测试）**：上位机「沉浮手动推力」面板下发三路沉浮推力 + 手动/自动开关；远端 `manual=1` 暂停沉浮 PID 只认该推力。⚠️ **远端无超时归零**，收工前要点「停 0」或取消「手动模式」 |
| 板载 W5500 SPI | SCK=GPIO13，MOSI=GPIO11，MISO=GPIO12，CS=GPIO14，RST=GPIO9，INT=GPIO10 （20MHz polling，100M FULL；**当前 `W5500_ENABLE=0` 暂关停**） |
| 云台 MPU6050 | I2C1，SDA=GPIO16，SCL=GPIO17（与 PCA9685 **共线**，0x68）；**⏸ 当前关停**（`MPU6050_ENABLE=0`：不初始化/不自检/不读有效性，`attitude_task` 不创建）；启用时作为云台 PID 闭环反馈源，开机约 4s 零偏标定 |
| 云台舵机手动 | 代码支持两条路：串口控制台 `p`/`g`/`n`/`z`，或上位机 `tools/tcp_console.py`「云台手动」两个拖动条（`cmd=0x12`，ch0 0~360° / ch1 38.58~141.43° = 700~1900µs）；**当前 `SERVO_ENABLE=0` 暂关停** |
| 惯导模块 UART2 | **UART2**，ESP32 RX=**GPIO1** ← 模块 TX，ESP32 TX=**GPIO2** → 模块 RX，**9600**；亚博 **GPS + 10 轴 IMU 一体**模块，**维特 WIT `0x55` 协议主动上报**（驱动 `components/nav`，初始化自动扫描波特率 9600~230400），取代了旧 GPS（NMEA/UART1 2/1/3）与旧亚博 10 轴 IMU（`7E 23`）；**当前 ⏸ 关停**（`NAV_ENABLE=0`），启用时用于**船体方位测定/显示**（不喂云台 PID） |
| PCA9685 | I2C1，SDA=GPIO16，SCL=GPIO17（0x40）；**⏸ 当前关停**（`SERVO_ENABLE=0`，不初始化 I2C1/PCA9685） |
| 云台舵机（PCA9685） | **⏸ 当前关停**（`SERVO_ENABLE=0`）；启用时 ch0=360°（平面旋转），ch1=180°（俯仰）；实测标定见参数总览 §7.6 |
| 推进/反推 ESC | 推进 GPIO41(左) / GPIO42(右)：**油门线**，0%=1100µs 停，1~100%=1141~1940µs（正/反推速度都由它决定）；反推方向档位 GPIO39(左) / GPIO40(右)：**只有两档**，1340µs=完全正，1790µs=完全负（不算油门，油门完全由推进线决定）；实际输出经 50Hz 渐变状态机：同向缓变（加速 50%/s、减速 80%/s），换向先渐缓降到 0 → 切 1340↔1790 → 保持 100ms → 再升到目标油门（**v9.0 左右对调: 42 = 右**）；50Hz |
| L298N | IN1=GPIO48，IN2=GPIO47，ENA=GPIO38；**⏸ 当前关停**（`MOTOR_L298N_ENABLE=0`，不初始化）；启用时滚筒收放，控制台 `m <-100~100>` 或 TCP `bucket_speed` |
| 串口控制台 | **板载原生 USB（USB-Serial/JTAG）** 115200，插**原生 USB** 那个 Type-C 口即可，提示符 `gimbal>`。**裸数字 = 左右同时推进/反推**；`l/r <-100~100>` 正=推进、负=反推（方向档位 1790，油门由推进线给，渐变输出）；`pw`/`cal` 手动直出会暂停自动渐变，输入 `l/r` 或裸数字恢复；命令见参数总览 §7.9 |
| 状态灯 | ❌ 已删除（新板无板载 LED） |
| ⚠️ 不可用引脚 | **GPIO33–37**（Octal PSRAM）；GPIO4–7（MicroSD）；GPIO19/20（USB）；GPIO43/44（UART0 console）；strapping：GPIO0/3/45/46 |
| 引脚依据 | [ESP32-S3-ETH-pinout.md](./ESP32-S3-ETH-pinout.md) |
| 视觉/AI 节点 | ROCK 5C（推流 + AI 推理），AI 推理后视频流经内网直接访问，与主控无直接链路 |

---

## 目录结构

```
ESP32-S3-above/
├── main/                       # 应用入口
│   └── main.c                  # 任务创建、启动流程、当前模式逻辑 (含串口控制台)
├── components/
│   ├── wiznet/                 # 板载 W5500 以太网驱动 (ioLibrary) —— ⏸ 当前关停 (W5500_ENABLE=0); TCP Server 8080 + 8081 代码保留
│   ├── imu/                    # 云台 MPU6050 (I2C1, 与 PCA9685 共线) —— v6.0 起只剩这一颗; ⏸ 当前关停 (MPU6050_ENABLE=0)
│   ├── nav/                    # 惯导模块 (亚博 GPS+10 轴 IMU 一体, UART2 RX=IO1 / TX=IO2 @9600, 维特 WIT 0x55 主动上报) —— ⏸ 当前关停 (NAV_ENABLE=0), 启用时作船体方位测定
│   ├── servo/                  # PCA9685 舵机驱动 (I2C1 IO16/17) + 标定体系 —— ⏸ 当前关停 (SERVO_ENABLE=0)
│   ├── gimbal/                 # 云台运动规划 + 姿态闭环 PID 自稳 —— 当前 SERVO/MPU 关停不初始化
│   ├── motor/                  # 电调 (推进 41/42: 1100~1940µs + 方向档位 39/40: 两档 1340/1790µs) + L298N 滚筒 (38/48/47, ⏸ 当前关闭); 50Hz 渐变/换向状态机在 main.c
│   └── control/                # 16B 控制/状态帧协议解析 (v3.0 沉浮) —— 已启用 (只解析, 回调交 main.c 执行)
├── tools/
│   └── pid_monitor.py          # 串口 PID 实时曲线/调参 GUI (pyserial + tkinter; 配合固件 mon 1)
├── docs/legacy/                # 历史归档 (换板/换方案前的内容留档)
├── sdkconfig.defaults          # 默认 Kconfig (console 走原生 USB-Serial/JTAG 等)
├── CMakeLists.txt              # 项目构建入口
├── idf.ps1                     # 便携式 ESP-IDF 启动脚本 (自动探测, 兼容多台电脑)
├── ESP32-S3-ETH-pinout.md      # 新板排针与板载外设占用引脚速查
├── ESP32-S3水上机器人项目参数总览.md   # ⚠️ 权威参数文档
└── README.md                   # 本文件
```

---

## 构建与烧录

### 环境要求

- ESP-IDF **v5.5.4**（本工程以此版本编译）

### 构建 / 烧录 / 监视（推荐）

项目根目录的 `idf.ps1` 会**自动探测本机的 ESP-IDF 安装位置**，加载其环境后转发给 `idf.py`，
脚本内不含任何写死的绝对路径，**多台电脑可共用**：

```powershell
.\idf.ps1 build                    # 编译
.\idf.ps1 -p COM3 flash monitor    # 烧录并监视
.\idf.ps1 -p COM3 monitor          # 只监视
```

探测顺序（取第一个有效项）：

1. 环境变量 `$env:IDF_PATH`
2. 下列根目录下的 `esp-idf*`、`frameworks\esp-idf*`、`*\esp-idf*`、`*\*\esp-idf*`：
   `C:\Espressif`、`D:\Espressif`、`E:\Espressif`、`C:\esp`、`D:\esp`、`%USERPROFILE%\esp`

多版本共存时优先 **v5.5**。若自动探测失败，手动指定后重试：

```powershell
$env:IDF_PATH = 'D:\your\esp-idf'
.\idf.ps1 build
```

> ⚠️ `idf.ps1` 含中文，必须保存为 **UTF-8 with BOM**，否则 PowerShell 5.1 会按 GBK 误读导致乱码。

### VS Code / Trae 编辑器环境

- `.vscode/settings.json`：`idf.currentSetup` 指向本机 ESP-IDF **v5.5.4** 安装目录，`idf.customExtraVars.IDF_TOOLS_PATH` 指向本机工具根目录（本机为 `C:/Espressif`）。换机器后把这两个路径改成该机实际路径即可。
- 默认构建任务（`Ctrl+Shift+B`）在 `.vscode/tasks.json` 中，调用 `idf.ps1 build`，不再使用单文件编译任务。
- IntelliSense：`.vscode/c_cpp_properties.json` 与 `.clangd` 均读取 `build/compile_commands.json`，需先成功 `build` 一次生成该文件。

### 手动方式（与上面等价）

```powershell
. $env:IDF_PATH\export.ps1
idf.py build
```

> ⚠️ 若系统环境变量 `IDF_PATH` 指向别的版本（例如 v6.0），上述手动方式会加载错误版本；请改用 `idf.ps1`（会优先选 v5.5），或先把 `$env:IDF_PATH` 指向 v5.5.4 的 `esp-idf` 目录。

> 烧录与日志走**板载原生 USB（USB-Serial/JTAG）**——插板子**原生 USB** 那个 Type-C 口，端口在设备管理器里是 `VID_303A` 的「USB 串行设备」，115200（`sdkconfig.defaults` 已配 `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` + `CONFIG_ESP_CONSOLE_SECONDARY_NONE=y`；UART0 已不再输出日志）。
> ⚠️ 板载 USB-UART 桥（CH340）口在同样能插，但**当前 console 不在那条通道上**，插它看不到日志也敲不进命令。
> ⚠️ 改这两个 console 选项后必须**删掉 `sdkconfig` 重新 build**，否则 `sdkconfig.defaults` 不生效。

### PID 实时监视 / 调参工具

固件控制台输入 `mon 1` 会以 20Hz 输出 `$PID,...` CSV 遥测流（云台 MPU6050 姿态、惯导船体方位、ch0/ch1 闭环状态与 PID 参数）。用系统 Python（需 `pyserial` 与 `tkinter`）运行实时曲线工具：

```powershell
python tools\pid_monitor.py --port COM3 --baud 115200
```

连接后自动发送 `mon 1`；界面可开/关闭环、设目标角、下发 PID、翻转反馈方向，并实时显示目标/实测/误差/输出曲线。注意云台 MPU6050 开机后需要约 4 秒陀螺零偏标定（保持云台静止），标定完成前 `ge` 会提示无有效反馈。

### Flash 尺寸 / 分区 / 构建注意

- 板载 Flash **16MB**（W25Q128FS）；`sdkconfig.defaults` 已配 `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`。
- ⚠️ **`sdkconfig.defaults` 只对不含在 `sdkconfig` 里的项生效**：若 `sdkconfig` 是旧生成（含 `..._2MB`），改 defaults **不会覆盖**，必须删 `sdkconfig`/`sdkconfig.old` 后重新 build，16MB 才生效（`build/flasher_args.json` 的 `--flash_size` 随之变为 `16MB`）。
- 分区表 `SINGLE_APP`（默认 `partitions_singleapp.csv`，app 固定 1MB）；当前 app ≈ `0x4c4e0`（~305KB），剩余约 70%。
- ⚠️ `build/` 与工程绝对路径绑定：工程目录换盘符/路径后需删除 `build/` 重编，否则报 `Build directory ... configured for project ... not ...`。
- 若 `.\idf.ps1` 报 `No module named 'click'`，说明 PATH 上的 `python` 不是 IDF venv；用 `<IDF_TOOLS_PATH>\tools\python\v5.5.4\venv\Scripts\python.exe` 运行 `idf.py`，或把该 `Scripts` 目录置于 PATH 最前。
- 电机 LEDC 通道分配（4 ESC 用 Timer0/Channel0~3，L298N 用 Timer1/Channel4）见参数总览 **§4.1**。

---

## 状态指示灯含义

❌ **已删除**（v5.10.0）：新板 ESP32-S3-ETH 无板载 LED，`components/status_led` 组件与相关调用已全部移除。
如需状态指示，请外接 LED 并另行约定引脚（当前引脚表已排满，且 GPIO33–37 / 4–7 / 19–20 / 43–44 不可用）。

---

## 关键约定

1. **参数总览文档优先**：任何修改以 `ESP32-S3水上机器人项目参数总览.md` 为准。
2. **代码与文档一致**：若代码与文档冲突，优先按文档更新代码（除非用户另有说明）。
3. **当前固件形态**：当前为 **调试模式（仅电机 PWM + 渐变换向）**——`MOTOR_ENABLE=1`、`REV_ESC_ENABLE=1`（IO41/42 推进油门，IO39/40 方向档位仅 1340/1790 两档，不承担油门；`esc_ramp_task` 50Hz 渐变：同向缓变、换向先降油门到 0 再切档、保持 100ms 再升到目标）、`MOTOR_L298N_ENABLE=0`；其余临时关停：`W5500_ENABLE=0`、`SERVO_ENABLE=0`、`MPU6050_ENABLE=0`、`NAV_ENABLE=0`、`NAV_GIMBAL_FB_ENABLE=0`、`TEST_MODE=0`。参数总览 §0 及各章节已如实标注；恢复相应功能时把对应总开关置回 `1` 并同步撤掉这些标注。
4. **差速混合位置**：v5.12 起 `control` 组件**只解析协议**（`control_set_local_callback()`），差速混合与电机驱动在 `main.c` 的 `tcp_apply_local_command()`（原因见参数总览 §2.7）。
5. **W5500 PHY 模式**：软件强制 100M FULL，SPI 时钟上限 80MHz，当前使用 20MHz。
6. **版本同步**：修改参数总览文档版本号时，同步检查 README.md、远端文档及代码注释。
7. **版本号规则（v6.0 起）**：🔴 **破坏性变更**（删组件 / 删对外命令或 API、改引脚或接线、改协议字段或语义、整机形态大范围停用启用）⇒ **第一位 +1**（6.0 → 7.0）；🟡 非破坏的新增/增强 ⇒ 第二位 +1（6.0 → 6.1）；🟢 修复/文档/内部重构 ⇒ 第三位 +1（6.0 → 6.0.1）。⚠️ **历史 v5.x 不重排**（已被远端文档与代码注释引用），逐条回溯判定表见参数总览 **§10 开头**。

---

## 配套项目

- **远端执行节点（水下机器人）**：[`../ESP32-S3-below/`](../ESP32-S3-below/)（当前 v3.2）
