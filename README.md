# 2026届 RoboCup 农业采摘机器人

**RoboCup 智慧农业赛道 · 自主采摘机器人（2026 赛季）**

STM32F407 + FreeRTOS · 五轴机械臂 · 四轮差速底盘 · K230 视觉 · TOF / IMU

2026 赛季 RoboCup 智慧农业赛道全国三等奖。这套代码是比赛版本：从启动、导航、视觉识别、抓取到语音播报，全程无人干预。

## 视频

- [赛场运行（5 分 20 秒）](docs/media/赛场运行.mp4)
- [完整流程测试（3 分 52 秒）](docs/media/full_flow_test_3m52.mp4)
- [机械臂前期测试（46 秒）](docs/media/arm_early_test.mp4)
- [竖直移动精度测试（18 秒）](docs/media/vertical_precision_test.mp4)

## 相关项目推荐：TinyArmIK

本项目的机械臂运动学后来被抽成了独立开源库 **[TinyArmIK](https://github.com/cos37/TinyArmIK)**：纯 C、零依赖、静态内存，支持树形运动链、标准 / 改进 DH、几何闭式逆解与 DLS/LM 数值逆解，适合在中低算力 MCU 上复用。

`Src/libs/arm` 是它的前身。如果只需要运动学，而不要整套机器人代码，可以直接用 TinyArmIK。

## 硬件

| 部分 | 配置 |
| --- | --- |
| 主控 | STM32F407VET6 @ 168 MHz，FreeRTOS，12 个任务 |
| 底盘 | 四轮差速（左右各两轮），CAN 总线电机，轮式编码器 + IMU 陀螺仪 |
| 机械臂 | 五轴 + 关节编码器 |
| 视觉 | K230（MaixPy）：果实种类 / 成熟度 / 坏果 / 二维码 |
| 测距 | TOF200F 激光测距（对墙校准） |
| 交互 | 语音播报模块、OLED |

## 软件结构

```
Src/
├── libs/        可复用驱动与算法
│   ├── arm/         机械臂运动学（DH + 4×4 矩阵 + 几何逆解）
│   ├── controler/   底盘里程计、导航状态机、TOF 校准、栅格地图
│   ├── peripheral/  CAN、K230 协议、TOF、IMU 等外设
│   ├── hal/         STM32 HAL
│   ├── rtos/        FreeRTOS
│   ├── lvgl/        LVGL
│   ├── shell/       LetterShell
│   ├── gui/ oled/   界面与显示
│   └── voice/       语音
├── service/     业务层：navservice（导航）、grabservice（抓取）
├── task/        任务编排：application 状态机、shell 命令
├── sys/         系统初始化
└── usr/         入口 main.c
K230/            K230 视觉端主程序（MaixPy）
docs/            导航与校准手册、运行视频
.eide/           EIDE 工程配置
```

设计原则是分层：改机械臂不用碰导航，改导航不用碰视觉；各层只依赖下一层，向上暴露清晰接口。

## 关键实现

**机械臂运动学**

- 自写 4×4 齐次变换矩阵 + 运动学树，按父子链递归更新末端位姿。
- 标准 / 改进 DH 参数集中在 `ArmFKInit()` 一处定义。
- 几何法逆解（余弦定理）+ 矩阵法正解；另有一个独立的几何法正解，两种 FK 输出不一致就说明 DH 参数错了。
- 工具坐标系相对运动（沿机械臂自身方向移动），以及夹爪、关节限位与错误处理。

**底盘导航**

- 编码器脉冲里程计 + 陀螺仪航向：`Src/libs/controler/src/chass_odem.c`。
- 同侧双轮融合与滑移检测：两轮脉冲差超过阈值时取更连续的一轮。
- 点到点导航状态机：对准 → 直线巡航 → 到达微调；目标在车尾 120° 内自动切倒车。
- 航向控制 PD + 前馈，连续稳定 100 ms 才判对准；对准阈值放宽到 0.02 rad，避免掉进电机低速死区。
- TOF 对墙校准 + 占用栅格地图，离里程计预期太远的校准直接拒绝。
- C 区环形路点用双向环形链表建模，取顺/逆时针较短路径，叉积判共线后只保留拐角。

**视觉与抓取**

- MCU ↔ K230 自定义串口帧协议（`0x25 + CMD + ...`），中断里逐字节状态机解析。
- 抓取是一条状态机：移动 → 下降 → 识别 → 微调 → 抓取 → 抬升 → 释放；坏果走单独分支。
- B 区单目无深度，用目标框面积反解距离：`r = k / sqrt(area)`，`k` 可用 shell 现场标定，上下限夹住。

**可靠性**

- 每个动作都有超时；导航状态机另有 25 s 强制回 IDLE 兜底。
- 二维码超时后用默认数据继续跑；每次运行前清理信号量里的残留完成信号。
- 参数通过串口 Shell（LetterShell）在线调：抓取半径/高度/姿态、滑移阈值、导航点、各类标定值。

更多导航细节见 [docs/导航与校准手册.md](docs/导航与校准手册.md)。

## 构建与烧录

工程使用 VS Code + Embedded IDE（EIDE）：

1. 安装 Embedded IDE（`cl.eide`）与 GCC ARM 工具链；
2. 打开 `Arm.code-workspace`；
3. 选择 `Debug` target 构建，输出 `build/Debug/Arm.elf` / `Arm.hex`；
4. 烧录用 OpenOCD（CMSIS-DAP）或 ST-Link，配置见 `.eide/eide.yml`。

工具链设置为 Cortex-M4、单精度硬浮点、newlib-nano；链接脚本为 `STM32F407VETx_FLASH.ld`。

K230 端 `K230/main.py` 是 MaixPy 程序，需在 K230 的固件与 SDK 环境下运行，不由本工程的 ARM 构建系统编译。

## 调试开关

`Src/task/src/application.c` 顶部：

| 宏 | 默认 | 作用 |
| --- | --- | --- |
| `_NORUN_A` | 0 | =1 跳过 A 区 |
| `_NORUN_B` | 0 | =1 跳过 B 区 |
| `_B_RECOG_ONLY` | 0 | =1 B 区只识别播报、不抓取 |
| `_DEBUG_APP_C_1_` | 0 | =1 C 区用固定二维码数据，跳过视觉 |
| `APP_RUN_POINT_NO_GRAB` | 0 | =1 只跑点位与校准，不抓取 |
| `_DEBUG_STEP_` | 0 | =1 单步调试，shell 发 `step` 推进 |

默认是全流程（A/B/C 区都跑）。点位、抓取半径/高度、PID、轮径等参数都是针对 2026 赛季场地与这台车标定的，换场地或换车需要重新标定。

## 第三方库与致谢

串口命令行使用 **[LetterShell](https://github.com/NevermindZZT/letter-shell)**（作者 Letter，MIT 许可证）。本项目的命令在 `Src/task/src/myshell.c` 中通过 `SHELL_EXPORT_CMD` 注册，LetterShell 的 LICENSE 保留在 `Src/libs/shell/LICENSE`。

| 库 | 用途 | 许可证 | 版权 / 来源 |
| --- | --- | --- | --- |
| FreeRTOS Kernel V11.1.0 | RTOS | MIT | Amazon.com, Inc. / FreeRTOS |
| LVGL 8.3 | GUI | MIT | LVGL Kft |
| LetterShell 3.2.4 | 串口 Shell | MIT | Letter（NevermindZZT） |
| STM32F4 HAL | HAL 驱动 | BSD-3-Clause | STMicroelectronics |
| ARM CMSIS | Cortex-M 头文件 | Apache-2.0 | Arm Limited |

各库的许可证文件或文件头保留在 `Src/libs`、`Src/sys` 下，二次开发请遵守对应许可证。

## 贡献者

Cos37 与队友，完整提交记录见 git 历史。

## License

本仓库原创代码采用 [MIT License](LICENSE)。`Src/libs`、`Src/sys` 中的第三方代码仍遵循各自原始许可证。
