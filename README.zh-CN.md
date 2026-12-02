# CAN 总线测试台

[English version](README.md) | 中文版

本测试台用于测试三路 CAN 总线（CAN1 经典 CAN，CAN2/CAN3 CAN FD）挂载多台电机时的实时总线负载。

主控板为达妙科技（DAMIAO）设计的 DM-MC-02。

本仓库提供一个 DM-MC-02 示例固件供参考，其中包含 RoboMaster 比赛常用电机的基础 CAN 协议。

还提供一个 Rust 编写的图形界面，用于配置总线上的电机，并实时显示总线负载、丢包率和转速曲线。

- 固件：Rust + Embassy，`thumbv7em-none-eabihf`，STM32H723VGTx。
- GUI：Rust + eframe/egui + serialport，Windows、Linux 和 macOS 共用一个二进制。
- 主机连接：板载 USB-C 口，USB CDC ACM。
- 总线：CAN1 经典 CAN 1 Mbit/s；CAN2/CAN3 CAN FD，1 Mbit/s 仲裁 + 5 Mbit/s 数据段。
- 数据：每路 100 Hz 遥测（超过 16 台电机时 50 Hz），1 kHz 控制与计数，CSV 日志。



## 支持的电机

| 厂商 | 型号 | 模式 |
|---|---|---|
| DJI | GM6020 | 电流、电压 |
| DJI | M3508 + C620、M2006 + C610 | 电流 |
| DAMIAO | J4310、J4310P、J4340、J4340P、J6248P、J8009、J8009P | MIT、位置-速度、速度、力-位置、一对四电流（实验性） |
| LingKong | MG4005、MG4010、MG5010、MG6010、MG8016、MG10015、MF9015、MF9025、MS9015、MS9025 | 扭矩、速度、多圈位置、限速多圈、单圈、增量、MS 开环、MG/MF 广播扭矩 |

CAN1 接受表内全部型号。CAN2/CAN3 是 CAN FD 总线，只提供已确认支持 FD 的 DAMIAO 型号：
DM4310、DM4310P、DM4340、DM4340P、DM6248P、DM8009、DM8009P，模式为 MIT、位置-速度、速度、
力-位置。


**若使用的电机不在支持列表中，可查阅其 CAN 协议，并在“Custom CAN protocol”中配置（仅 CAN1）。**

各帧布局、缩放系数以及与手册不一致之处见 [docs/protocols.md](docs/protocols.md)。

自定义描述符见 [docs/custom-protocol.md](docs/custom-protocol.md)。

## 仓库结构

```text
can-bus-test/
├── can-bus-core/       无 std 的协议目录、槽位表、PID、统计、遥测
├── firmware/           DM-MC-02 镜像；USB、CAN 与 1 kHz 循环，不含电机协议
├── gui/                eframe/egui 串口控制台
├── vendor/             从 fleet-2027 引入的 crate：can-frame、validate、devices、dm-mc02
├── docs/               协议、自定义描述符、接线
└── .github/workflows/  主机与固件检查、发布产物
```


## 环境要求

- Rust 1.100.0，版本由 `rust-toolchain.toml` 固定；需要 `rustfmt`、`clippy` 和
  `thumbv7em-none-eabihf` 目标。
- `probe-rs` 以及 CMSIS-DAP、ST-Link 或 J-Link 调试器。
- 无需单独 checkout：`can-frame`、`validate`、`devices` 和 `dm-mc02` 已内置在 `vendor/` 下，
  对应版本记录在 [vendor/UPSTREAM.md](vendor/UPSTREAM.md)。

Linux GUI 依赖：`libudev-dev`、`libxkbcommon-dev`、`libwayland-dev`、`libx11-dev`、
`libgl1-mesa-dev`、`pkg-config`。macOS 和 Windows 不需要额外安装。

## 构建并烧录固件

```sh
cd firmware
./build_flash.command        # macOS/Linux
```

```powershell
cd firmware
.\build_flash.ps1            # Windows
```

等价的命令：

```sh
cargo build --release
probe-rs download --chip STM32H723VGTx --verify \
  target/thumbv7em-none-eabihf/release/can-bus-test
probe-rs reset --chip STM32H723VGTx
```


## 下载预编译版本

每个 GitHub Release 都提供对应系统的包：

| 系统 | 包名 | 使用方式 |
|---|---|---|
| Windows | `can-bus-gui-<version>-windows-x64.zip` | 解压后运行 `CAN Bus Bench.exe` |
| macOS | `can-bus-gui-<version>-macos-universal.zip` | 解压后打开 `CAN Bus Bench.app` |
| Linux | `can-bus-gui-<version>-linux-amd64.deb` | `sudo apt install ./can-bus-gui-*.deb`；串口被拒时把用户加入 `dialout` 组 |

程序会按开发板的 USB 标识（`0xC0DE:0xCAFE`）自动选择端口并在启动时连接；如果板子是后插的，
点 `Refresh` 再点 `Connect`。包未做代码签名，首次运行可能被 SmartScreen 或 Gatekeeper 拦截，
处理方式见压缩包内的 `USAGE.txt`。

## 从源码运行 GUI

```sh
cd gui
./run.command                 # macOS/Linux
```

```powershell
cd gui
.\run.ps1                     # Windows
```

也可以在仓库根目录运行：

```sh
cargo run --release -p can-bus-gui
```



## 使用

1. 通过 **USB 或 外部电源** 给板子上电，并把板载 USB-C 口连接到电脑。
2. 在 GUI 中点击 `Refresh`，选择板子的 `usbmodem`/`ttyACM`/`COM` 端口，然后点击 `Connect`。
   在顶部 `Buses` 勾选要启用的总线。固件会返回 `CAPS` 和 `STATUS`，并自动下发已启用总线的
   电机列表。
3. 打开 `Motors...`，先选择总线标签页。为每台电机选择 CAN ID、型号和控制模式；CAN2/CAN3
   只列出已确认的 DAMIAO FD 型号和模式。`Apply config` 下发列表；测试运行期间会拒绝修改。
4. 设置各电机的目标值，或使用 `Target all`（作用于当前指标标签页的总线）。选择闭环或开环，
   然后点击 `START`（启动全部已启用总线）。
5. 观察 `Bus load`、`Session loss`、每台电机的 `Age`/`Loss`、TEC/REC 以及转速曲线。
   `STOP` 和 `ZERO` 会发送该模式对应的解除使能或零指令。
6. 停止状态下，`Clear stats` 重置计数器。`Save`/`Load` 会在 `profiles/` 下保存和加载命名
   JSON 配置档案。
7. 连接状态下运行测试会写入 `logs/can-bus_<epoch>.csv`，每条遥测一行。

只有所有已配置电机都在 200 ms 内回复后，固件才会启动。运行过程中，如果 3 秒没有收到主机命令、
100 ms 没有收到任何反馈，或主机断开连接，固件会停止。反馈缺失的电机会被下发零指令；位置和
混合模式会丢弃设定值，而不是继续斜坡上升。

## 为什么固件不是按电机列表生成的

板子内置全部协议，电机列表是运行时数据。因此同一个固件镜像可以适配任意受支持电机的组合，
用户修改电机时也不需要 Rust 工具链。GUI 的 `Save` 写入的是 JSON 配置档案，而不是新的镜像；
板子复位后可以重新应用该配置。

如果缺少某个协议，可以用自定义编辑器描述它（一个命令值、最多四个反馈字段），或者在
`can-bus-core/src/protocol` 中新增驱动；多字段命令无法用描述符表达。

## 限制

- CAN1 有 64 个电机槽位，CAN2/CAN3 各 32 个。1 Mbit/s 经典 CAN、1 kHz 下实际可挂载的电机数
  远低于此，通常为 4 到 7 台；以 GUI 和负载数值为准。
- CAN2/CAN3 使用 8 字节 DAMIAO FD 帧，1 Mbit/s 仲裁、5 Mbit/s 数据段。电机必须配置为相同数据
  率的 CAN FD；配置成经典 CAN 的电机发送 FD 帧时会破坏总线。超过 8 字节的 FD 反馈不支持。
- FD 模式使用达妙官方 8 字节布局；没有定义 64 字节应用层协议。DM4310P 依据达妙选型资料纳入，
  但其说明书只承诺经典 CAN；在 FD 总线上使用前请确认该电机的固件版本。
- GM6020 电压指令按 24 V 供电计算：±25000 对应 ±24 V。
- DAMIAO MIT 的缩放必须与电机寄存器中的 PMAX/VMAX/TMAX 一致。GUI 下发的是型号默认值；
  如果寄存器被改过，需要逐台修改。
- LingKong 的速度/位置指令是转子侧数值；驱动会按型号的减速比换算。回复的轴侧没有文档说明，
  团队固件按输出侧读取。
- 自定义描述符只支持一个命令值；多字段命令需要写驱动。
- 64/32 个槽位只是固件数组的大小，不代表这些电机都能同时跑在 1 kHz 总线上。

## 验证

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo build --release -p can-bus-gui

cd firmware
cargo clippy --release -- -D warnings
cargo build --release
```

CI 在 Windows、Linux 和 macOS 上运行主机检查，并在 Linux 上构建固件。本项目已在 macOS 上完成
构建并通过主机测试；**由于没有可用的电机、总线或调试器，固件尚未在硬件上运行。** 提交信息
末尾也有同样的说明。

## 提交

使用 Conventional Commits，每个提交只做一件事，正文说明改了什么、为什么改以及如何验证。
在完成台架测试之前，固件相关提交的末尾写 `Not run on hardware.`。
