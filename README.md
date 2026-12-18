# fly1 F411机载基础工程

本工程面向深圳大学RobotPilots V1.0.2参考板的STM32F411RET6，使用CMake、Arm GNU Toolchain及STM32CubeF4 HAL，支持在CLion打开、编译和调试。

实现范围是视觉通信、IMU采集、相对姿态解算、状态与错误记录、舵机接口及台架命令。`app_on_sample()`保留上层扩展入口，默认不把视觉结果转换成舵机动作。本版没有实现自动发射判断、飞行制导或实际舵面位置反馈。

## 1 工程结构

```text
App/Inc/fly_config.h       安装轴向、采样周期与各舵机启用开关
App/Src/app.c             裸机协作调度、自检、标定、命令与健康状态
App/Src/openmv.c          原OpenMV协议解析与握手
App/Src/bmi088.c          可移植BMI088寄存器驱动
App/Src/attitude.c        六轴四元数姿态与欧拉角
App/Src/servo.c           逐路授权、限幅、超时与硬件接口
Core/Src/board.c          时钟、GPIO、SPI、UART、EXTI、TIM、IWDG
Core/Src/console_tx.c     USART2 非阻塞发送队列
Core/Src/main.c           初始化及主循环
Drivers/                  本地STM32CubeF4 V1.28.0的HAL与CMSIS
cmake/                    Arm GCC工具链文件
tests/                    模块与集成的主机测试
docs/                     引脚、协议、框架来源及验收说明
```

应用与驱动不动态申请内存。串口ISR只入队与发送字节，IMU中断只记录就绪标志。SPI读取、解析、姿态更新与命令处理均在前台执行。

## 2 CLion配置

项目在 `.run/` 保存了以下开发与台架入口。CLion 打开本项目后，可在顶部运行配置下拉菜单选择：

| 配置 | 用途 |
|---|---|
| **F411 - DAPLink 烧录与调试 (OpenOCD)** | 点 Run 一键编译并经 DAPLink (OpenOCD 100 kHz) 烧录运行；点 Debug 进入在线断点单步调试并 Watch `g_fly` / `g_board_stats`。 |
| **F411 - DAPLink 附着查看状态 (不烧录)** | 不重新烧录也不复位，直接附着查看运行中或启动卡死时的 `g_board_stats.boot_stage` / `boot_hal_status` 和 `g_fly`。 |
| **flash**（CMake 目标） | 编译 `fly1` 并通过 `tools/flash.py` (pyOCD，使用 `E:\pyocd-cache\data` 离线 Pack) 快速烧录复位。 |
| **F411 - 编译 Release** | 使用 `arm-release` 预设一键编译发布固件到 `build/arm-release/`。 |
| **F411 - 主机编译与测试** | 使用独立的 `host-tests` 预设编译并运行 CTest。结果位于 `build/host-tests`。 |
| **F411 - 识别 DAPLink 和串口** | 列出 Windows COM 设备和 pyOCD 可枚举的探针。 |
| **F411 - DAPLink 链路检查** | 通过 USB CMSIS-DAP 读取 SWD 调试端口 ID，不暂停也不烧录。 |
| **F411 - UART 交互控制台** | 全双工 115200 8N1 控制台（自动推荐唯一 USB 串口），支持收发 `help`/`status`/`imu_status`/`imu_cal`/`att_reset`/`cam_status` 等全部命令。 |
| **F411 - UART 监听 / 状态查询** | 只读监听日志，或单次发送 `imu_status` / `status` / `stream off/on` 诊断查询。 |

> **启动诊断（SWD）**：`board_init()` 先调用 `HAL_Init()` 并检查 `SysTick` 就绪，再配置 25 MHz HSE → 100 MHz PLL 及外设。初始化进度与最近一次 HAL 返回值记录在 `g_board_stats.boot_stage` 和 `g_board_stats.boot_hal_status` 中（`0=HAL_OK, 1=HAL_ERROR, 3=HAL_TIMEOUT`）。`cmake/f411-daplink.cfg` 默认采用 `100 kHz` 稳妥速率（短线稳定后可升至 `400`–`1000`）。板端电平和接线见 [U8 调试口](docs/硬件与原始OpenMV协议.md#4-供电与调试连接)。

1. 用CLion打开本目录的`CMakeLists.txt`，导入`arm-debug`或`arm-release`预设。
2. 选择可运行CMake/Ninja的工具链环境。工程的`cmake/arm-none-eabi.cmake`负责选用ARM编译器，不使用MinGW编译MCU固件。
3. 若Arm GCC不在PATH，在该CMake配置的选项中填入：

   ```text
   -DARM_GCC_BIN=E:/CubeCLT/STM32CubeCLT_1.20.0/GNU-tools-for-STM32/bin
   ```

4. 确认CMake显示GNU ARM编译器，目标为`fly1.elf`。输出在`build/arm-debug/`或`build/arm-release/`，同时生成BIN、HEX和MAP。
5. 在断开执行机构的台架上查看 SWD 状态时，使用与板上程序同一次构建的 ELF 符号，并将 CLion 的下载选项设为 None。探针后端取决于无线设备的连接协议。

本机验证使用CubeCLT 1.20.0随附GCC 13.3.1、CMake 3.28和Ninja。未要求安装其他构建工具，也未连接探针烧录。

PowerShell构建：

```powershell
cmake --preset arm-debug
cmake --build --preset arm-debug
cmake --preset arm-release
cmake --build --preset arm-release
```

也可以执行`tools/build.ps1 -Configuration Debug`。主机测试使用独立编译目录，不能复用ARM构建缓存。

## 3 板级默认配置

| 项目 | 配置 |
|---|---|
| MCU | STM32F411RET6，512KB Flash / 128KB RAM，Cortex-M4 hard-float |
| 时钟 | HSE 25MHz，SYSCLK 100MHz，APB1 50MHz，APB2 100MHz |
| IMU | SPI1 mode 3、3.125MHz，PC11/PC12 DRDY上升沿锁存 |
| 传感器 | 加计±24g/400Hz；陀螺±2000°/s/400Hz |
| 软件采集 | 约200Hz读取最新寄存器对，无FIFO、无两芯片硬件同步 |
| 视觉 | USART6 PC6/PC7，115200 8N1 |
| 调试 | USART2 PA2/PA3，115200 8N1，3.3V TTL |
| 舵机 | 四路50Hz、1µs计数，全部默认禁用 |
| 计时 | TIM5 1MHz 32位计数，差值按无符号回绕计算 |
| 看门狗 | IWDG约2s，实际时间随LSI偏差变化；调试halt时冻结 |

PWM具体通道与电源引脚见[硬件与协议](docs/硬件与原始OpenMV协议.md)。参考板舵机中间脚不是稳压5V，U8第1脚也不是探针3.3V参考脚，接线应先核对该文档。

## 4 首次台架运行

先不连接舵机负载，核对硬件版本及供电后再进行如下验证。

1. 编译并自行下载F411固件；串口工具连接USART2，115200 8N1。
2. 上电后自动初始化IMU并发送OpenMV模式选择字节。每秒有状态行，也可发送`status`加换行。
3. 确认`fault=0`、`samples`递增、两路`irq`递增。只有芯片ID读到不等于DRDY采样正常。
4. 保持板卡静止，发送`imu_cal`。连续200个符合门限的样本完成陀螺零偏估计并建立相对姿态；运动时会重新累计。若一直不能完成，用`imu_init`退出并重新检查。
5. 核对原始值及已知方向转动。`g_fly`可在CLion观察，包含原始IMU、body坐标量、bias、四元数、欧拉角、视觉、舵机命令和错误计数。
6. 将实际传感器安装关系填写进`fly_config.h`的`FLY_SENSOR_TO_BODY`。当前单位矩阵只是占位，未确认与你们机体一致。

### 调试命令

每条命令以LF或CRLF结束，通道在命令中使用1～4，在C接口中使用0～3。

| 命令 | 作用 |
|---|---|
| `help` | 查看命令 |
| `status` | 当前状态与主要数据 |
| `imu_status` | 样本数与年龄、现有姿态有效标志、IMU读数状态、读取错误、漏采样、两类饱和计数及 `reset_pend` |
| `stream off` / `stream on` | 关闭或开启每秒状态推送，手动查询仍可用 |
| `imu_init` | 重新初始化IMU，清零旧bias，停止舵机并取消姿态有效状态 |
| `imu_cal` | 在IDLE启动静态陀螺标定，停止舵机 |
| `att_reset` | bias有效且IDLE时登记请求，50 ms内等到第一帧新鲜、静止（扣零偏）、未饱和样本后重建相对姿态；重复请求不延长超时 |
| `cam_init` | 发送模式选择并等待READY；本队H743应用支持重复会话 |
| `cam_start` | READY后发送AB，再延时100ms发送55，启动一轮采集 |
| `cam_status` | 通信状态名、READY/忽略回包/帧/错误计数、矩形及接收年龄 |
| `servo_arm 1` | 显式启动第1路，前提是配置已启用 |
| `servo 1 1500` | 第1路请求1500µs，按该通道配置限幅 |
| `servo_off` | 关闭所有PWM输出 |

舵机默认配置`enabled=false`，因此直接输入arm会返回禁用错误。先核准实际供电、通道、零位和机械范围，再修改`fly_config.h`启用所需通道，并在`servo_bench_defaults`或应用配置中填写该舵机的范围。1000/1500/2000µs只是禁用的台架模板，不是本机已标定的行程。

每通道命令超过500ms未更新会关闭输出；需要重新arm，晚到的命令不会自行恢复。重复台架输出需在期限内刷新各自通道。`applied_us`表示成功写入的命令，不是实际角度反馈；停止PWM也不等于已经切断舵机电源或舵面回到中位。

## 5 姿态与状态语义

- 采用六轴重力比例校正和陀螺积分，四元数`[w,x,y,z]`表示body→world右手旋转；静止加计+Z为水平基准，欧拉角顺序ZYX，API单位rad。
- yaw是相对初始方向，会漂移；本工程不输出绝对位置或绝对航向。
- 加计模长不在重力可信范围时关闭重力校正，仅进行陀螺传播。模长接近1g本身不能证明测量只有重力，因此动态试验仍需验证。
- `attitude.valid`只表示最近一次更新通过数值检查，需同时查看`bias_valid`、`attitude_needs_reset`、样本时间和饱和标志。失效时保留的旧四元数不能当作新观测。
- 饱和或dt异常会要求重新建立姿态；IMU总线失败或断流进入FAULT并停止PWM，不自动重新初始化。
- 初始化后500ms没有首样本、后续超过100ms没有样本，进入IMU_STALE故障。
- `FLY_IDLE`表示台架模块可操作，不等于已检测到飞行条件。没有发射、顶点或撞击状态判据。

`state`枚举：0 SELFTEST、1 IDLE、2 CALIBRATING、3 FAULT。`fault`枚举：0 NONE、1 IMU_INIT、2 IMU_READ、3 IMU_STALE、4 SERVO。

原始OpenMV协议未提供图像采集时间、远端序号、校验或显式无目标结果。`local_sequence`是本地计数，`received_ms`是F411接收时间，`fresh`只反映接收新鲜度。通信细节与ROI限制见协议文档。

2026-11-15通信复查修正了重复READY覆盖WAKE_WAIT/STREAM的时序问题：READY只在WAIT_READY或READY确认握手，其余阶段计入`ignored_ready_packets`并保留当前会话状态。TIMEOUT或COMPLETE之后用`cam_init`开始新握手。整体逻辑与分步实测方法见[三份工程与通信检查](../三份工程逻辑与H743_F411通信检查_20261115.md)。

## 6 调度与扩展入口

应用使用裸机协作调度。TIM5决定采样间隔，中断不执行姿态计算；错过采样周期时记录`missed_periods`，不以多次读取相同寄存器追赶。传感器输出400Hz、软件读取约200Hz意味着中间样本可能跳过，不是400Hz数据完整记录。

`app_on_sample(const fly_app_t*)`是弱函数，可由新增应用文件覆盖。回调应短小、非阻塞；需要复制数据做异步处理时使用自己管理的有界缓冲。本版不在该入口默认启用舵机。

USART2 使用 512 字节非阻塞发送队列，可用容量为 511 字节。队列空间不足时整条消息丢弃，并累计 `console_drops`。`imu_status` 的加计与陀螺饱和计数从应用启动累计，也可在 SWD 中查看 `g_fly.accel_sat_count` 和 `g_fly.gyro_sat_count`。console不是完整飞行日志，也没有可靠落盘或机载黑匣子。后续存储/遥测接口须另行验证时序和数据完整性。

看门狗反映主循环能否继续运行，不证明传感器、识别或控制效果正确；主循环仍能运行的FAULT状态不会靠看门狗反复复位。

## 7 验证与后续工作

见[验证记录与上板检查](docs/验证记录与上板检查.md)。主机测试覆盖协议、寄存器与换算、姿态数学、舵机授权/限幅/超时，以及应用调度的模拟条件。真实SPI波形、DRDY、PWM、串口、供电和安装轴向仍需硬件验收。

完整保留原参考目录；未修改H750脚本、原PCB或原开源机械资料。ST HAL/CMSIS及启动文件保留原许可，详见[第三方来源](docs/第三方来源.md)。
