# Gimbal（云台固件工程）

轮足机器人**云台控制**嵌入式固件工程，目标芯片 **STM32H723VGTx**（Cortex-M7，LQFP100），基于 **FreeRTOS + CMSIS-RTOS2**，使用 **CMake + Ninja + arm-none-eabi-gcc** 构建。

> **工程定位**：本目录是云台 MCU 侧的可编译、可烧录工程本体，与同级仓库配套：
> - `Z_Code_Generation_Station` —— CubeMX 代码生成站，专门生成可复制的外设初始化代码；
> - `Chassis` —— 底盘固件工程，与本工程共用同一套分层架构与平台骨架。
>
> **当前状态**：本工程已搭好与 `Chassis` 一致的完整骨架（应用入口、任务启动框架、OSAL、BSP、平台外设初始化、构建与烧录脚本），但云台专属业务（俯仰/偏航电机控制、姿态解算、目标跟踪等）尚未实现——`A_APP/Control`、`B_RobotAL`、`C_Device`、`E_Common` 下的业务目录目前为 `.gitkeep` 占位。工程已脱离 `.ioc` / CubeMX 重新生成流程，平台源码作为普通源码纳入版本管理，**禁止再用 CubeMX 重新生成覆盖 `Robot_Neo/` 下的文件**。

## 技术栈

| 项目 | 内容 |
| --- | --- |
| MCU | STM32H723VGTx，Cortex-M7（`-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`） |
| 系统 | FreeRTOS（CMSIS-RTOS2 接口），HAL 时基使用 TIM7 |
| 构建 | CMake ≥ 3.22 + Ninja + `arm-none-eabi-gcc`（需加入 PATH） |
| 链接脚本 | `Robot_Neo/D_Platform/BSP/Port/STM32H7/Target/Startup/STM32H723XG_FLASH.ld` |
| 调试/烧录 | OpenOCD + CMSIS-DAP（SWD） |
| 语言标准 | C11，启用 `-u_printf_float` 支持浮点格式化 |

> 与 `Chassis` 共用技术栈与平台配置：两者 `CMakeLists.txt`、`CMakePresets.json`、工具链文件、OSAL/BSP 接口与实现、烧录脚本内容一致，便于在两个控制器间复用与对照。

## 目录结构

```text
Gimbal/
├── CMakeLists.txt / CMakePresets.json   # 顶层构建配置与预设（Debug/Release）
├── cmake/                                # 工具链文件 + stm32cubemx 平台子构建
│   ├── gcc-arm-none-eabi.cmake           # GCC 工具链（默认）
│   ├── starm-clang.cmake                 # clang 工具链（备选）
│   └── stm32cubemx/CMakeLists.txt        # 显式编译平台层/启动/HAL/FreeRTOS
├── Robot_Neo/                            # 业务与平台源码（分层架构，见下）
├── USER_Debug_Function/                  # 烧录脚本与 OpenOCD 配置
│   ├── flash.bat / flash.ps1             # 构建 + 烧录 + 复位运行
│   └── cmsis-dap.cfg                     # CMSIS-DAP / SWD 目标配置
├── .clangd                               # clangd 索引指向 build/Debug 编译数据库
├── .mxproject                            # CubeMX 元数据残留（不用于重新生成）
└── build/Debug/                          # 构建产物（.elf/.map/build.ninja，已 gitignore）
```

### 分层架构（`Robot_Neo/`）

源码按 `A → B → C → D_Platform → E_Common` 单向依赖分层，OS 能力经 `OSAL` 获取、硬件经 `BSP` 获取：

| 层 | 职责 | 当前状态 |
| --- | --- | --- |
| `A_APP` | 应用入口、任务调度、控制策略、状态机 | 入口与启动任务框架已实现；`Control/`、`Algorithm/` 占位 |
| `B_RobotAL` | 机器人功能抽象（云台电机、姿态、遥控、通信等） | 目录占位（`.gitkeep`），待云台定制 |
| `C_Device` | 设备/协议驱动（电机、IMU、遥控、CAN/RS485 等） | 目录占位（`.gitkeep`），待云台定制 |
| `D_Platform` | 平台抽象：`OSAL`（接口 + FreeRTOS 适配）与 `BSP`（接口 + STM32H7 适配）平级 | 已实现：OSAL 全套接口、BSP GPIO/CAN/UART/SPI/PWM/DMA、板级映射、中断入口 |
| `E_Common` | 公共基础：配置、纯算法、协议、工具、CMSIS 共享头 | 目录占位（`.gitkeep`） |

> 完整的分层规则、依赖约束、OSAL/BSP 规范、全局变量与宏规则、启动/中断链路，见 **[Robot_Neo/README.md](Robot_Neo/README.md)**；新增业务任务流程见 **[Robot_Neo/A_APP/README.md](Robot_Neo/A_APP/README.md)**（与 `Chassis` 工程内的对应文档一致）。

## 编译

前置条件：安装 `arm-none-eabi-gcc`、`ninja`、`cmake`（≥3.22），并确保 `arm-none-eabi-*` 在 `PATH` 中。

```bash
# 配置（生成 build/Debug，默认 Ninja + GCC 工具链）
cmake --preset Debug

# 构建（产物：build/Debug/Wheeled-Legged-Robot.elf）
cmake --build --preset Debug

# Release 构建同理
cmake --preset Release
cmake --build --preset Release
```

- 顶层 `CMakeLists.txt` 通过 `SCAN_AUTO_DIRS` 自动递归扫描 `A_APP / B_RobotAL / C_Device / E_Common` 下的 `.c`，并自动提取头文件目录；扫描宏会排除 `/(Vendor|ThirdParty|Target|Runtime)/`。
- `D_Platform` 全部源码及平台第三方/启动代码由 `cmake/stm32cubemx/CMakeLists.txt` 显式编译，不参与上述自动扫描，避免重复定义。
- 生成 `compile_commands.json`（`CMAKE_EXPORT_COMPILE_COMMANDS TRUE`），`.clangd` 已指向 `build/Debug`，编辑器可直接获得跳转与补全。
- 目标名沿用 `Wheeled-Legged-Robot`（与 `Chassis` 相同），两个工程同时打开时注意产物目录区分。

## 烧录

使用 `USER_Debug_Function/flash.bat`（Windows 双击或命令行），内部调用 `flash.ps1`：

```bat
flash.bat             :: 构建 Debug + 烧录 + 复位运行
flash.bat -NoBuild    :: 跳过构建，直接烧录已有的 ELF
```

`flash.ps1` 等效命令（PowerShell）：

```powershell
.\flash.ps1                    # 构建 + 烧录
.\flash.ps1 -NoBuild           # 仅烧录
.\flash.ps1 -BuildType Release # 指定构建类型
```

流程：`cmake --build` → OpenOCD `program <elf> verify reset exit`（校验后自动复位运行，不进入 GDB 调试会话）。

> **注意**：`flash.ps1` 中 OpenOCD 路径为硬编码的本地路径
> `E:/openOCD/openocd-20260121/OpenOCD-20260121-0.12.0/bin/openocd.exe`，
> 换机器使用时需按实际安装位置修改。调试器配置为 CMSIS-DAP / SWD（`cmsis-dap.cfg`）。
> 云台与底盘各用一块板卡时，请确认 OpenOCD 连接的是正确的调试器。

## 启动流程

```text
startup_stm32h723xx.s:Reset_Handler
  → SystemInit / .data 拷贝 / .bss 清零
  → A_APP/Tasks/main.c: main()
      → Bsp_Board_Init()    板级初始化（HAL、时钟、各 MX_*_Init）
      → Osal_Kernel_Init()  osKernelInitialize
      → App_Tasks_Init()    仅创建启动任务 StartDefaultTask
      → Osal_Kernel_Start() 启动调度器
          → StartDefaultTask 按 s_app_task_table 创建全部业务任务，成功后删除自身
```

业务任务目前尚未在 `s_app_task_table` 中登记，新增方法见 `Robot_Neo/A_APP/README.md`。

## 编码约定速览

- 单向依赖，高层可调低层，低层禁止反向包含或调用上层 API；同层子域禁止互调。
- OS 调用一律走 `OSAL`（`Osal_*`），外设调用一律走 `BSP`（`Bsp_*`/`bsp_*`）；业务层禁止直接包含 FreeRTOS/HAL/LL 头。
- 任务创建与周期调度只在 `A_APP/Tasks`；周期任务用 `Osal_Time_DelayUntilMs` 绝对节拍，避免漂移。
- 功能开关与控制参数放 `E_Common/Config`，引脚/外设映射放 `D_Platform/BSP/Board`，同一物理常量单一来源。
- 跨模块数据走接口（快照读取），禁止 `extern` 其他层内部变量；中断入口统一在 `D_Platform/BSP/Port/STM32H7/IRQ/bsp_irq_port.c`。
