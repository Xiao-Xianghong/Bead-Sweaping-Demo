# Bead-Sweaping-Demo · PiPER 视觉扫珠

PiPER 用末端薄板把 37 颗散落的珠子扫进红圈。每次抬板后，机械臂根据俯视相机的新画面决定下一次从哪里扫、往哪里推。

[![PiPER 自动扫珠演示，点击查看完整视频](media/bead-sweeping.gif)](media/bead-sweeping.mp4)

[完整演示视频（MP4，4 倍速）](media/bead-sweeping.mp4) · [场景全景](Overview.png)

左侧是 Isaac Sim 实际运行画面，右侧是每次扫动前的决策图。箭头表示推扫方向，绿色线段表示薄板停止的位置。

## 打开场景

使用 Linux、NVIDIA GPU、Isaac Sim 6.1 和 curl。克隆后在项目根目录执行以下命令，下载 [松灵 PiPER 模型](https://github.com/agilexrobotics/agx_arm_sim/tree/10eb262ca3456da124c9eac08410277eece9b319)。模型约 38 MB，已下载的文件会复用。

```bash
./download_assets.sh
```

在 Isaac Sim 中打开 `scene/BeadSweeping.usda`，选择 `/World/Overview` 查看全景，或选择 `/World/Overhead` 查看俯视画面（4:3）。如弹出脚本信任提示，确认是本项目后允许执行。直接按 **Play** 自动扫珠。暂停后可以继续，**Stop** 后再按 **Play** 会从保存的布局重新开始。无需另开终端运行策略。

### 串流中的决策窗口

窗口 **Bead Sweeping | Decisions** 随场景打开，关闭后可以从 **Window** 菜单找回。上方显示当前执行进度，下方保留每次下板前的视觉判断。**Previous / Next** 回看各次决策，**Follow latest** 恢复跟随。回看不会改变机械臂动作。

![第一次扫动的决策画面](Decision.png)

- 橙色表示超出视觉判定边界的珠子区域。紫色标出本次方向评分用到的区域，精细阶段则标出最外侧目标。
- 深蓝线和绿线分别表示落板、停板位置。箭头给出推扫方向，阴影表示板宽覆盖范围。图中向下为机器人 +X，向右为 +Y。
- 圈外占比按蓝色像素面积计算，使用 1.5 mm 的内缩余量。批量阶段比较 24 个方向，优先覆盖沿该方向超出圆圈距离总和最大的区域。
- 成功时显示 **37/37 inside for 2 seconds**。停止后仍可回看，下一次 Play 清空历史。

## 独立运行 V1（可选）

从项目根目录运行。将 `ISAAC_SIM_PATH` 指向含 `python.sh` 的 Isaac Sim 目录，并按机器选择 GPU。

```bash
export ISAAC_SIM_PATH=/path/to/isaac-sim
export CUDA_VISIBLE_DEVICES=0
./run.sh                         # 独立窗口，使用已保存的布局
./run.sh --headless --seed 7     # 无窗口，临时随机布局，不修改 USD
```

机械臂移开后，程序用连续俯视 RGB 图像判断珠子是否稳定，拟合红圈并提取蓝色区域。圈外蓝色面积较大时，从 24 个方向选出能将较多远处珠子推向圆心的方向。圈外面积小于约 5 颗珠子时，瞄准最外侧珠子，向圆心低速扫动。每次下板前规划完整轨迹，执行时通过关节驱动跟踪，抬板回撤后再观察。

日志中的 `eval_inside` 和 `outer_mm` 仅用于评估。视觉判断完成后，仿真独立检查全部 37 颗珠子是否完整留在圈内 2 秒，成功输出 `SWEEP_PASS`。默认最多扫 25 次。视觉面积检查无法可靠识别单颗掉落。实际部署前需要标定相机、桌面和工具，接入真机关节控制并验证轨迹。

## 更换布局与验证

在项目目录中运行以下命令会重新生成并覆盖场景文件。已经打开场景时，重新加载后才能看到新布局。

```bash
export ISAAC_SIM_PATH=/path/to/isaac-sim  # 指向包含 python.sh 的目录
export CUDA_VISIBLE_DEVICES=0             # 按机器选择 GPU
./build.sh                   # 换一组随机布局
./build.sh --seed 42         # 恢复示例布局
./build.sh --seed 42 --verify  # 同时运行场景测试并保存两张预览图
```

![俯视画面](Overhead.png)

每次生成时在以红圈为中心、半径 191.1 mm 的圆盘中随机放置 37 颗直径 14 mm 的球。停止再播放会复用当前布局。红线中心半径 63.7 mm，线宽 3 mm，无碰撞。桌面沿 X 深 400 mm、沿 Y 宽 500 mm，圆心在底座正前方 312 mm，底座安装面高于桌面 85 mm。

PiPER 资产沿用 Rolling-object catch 的松灵模型。新场景禁用了原夹爪和腕部相机。薄板宽 120 mm、高 50 mm、厚 3 mm，沿法兰局部 +Z 到下缘中点为 80 mm，宽度沿局部 Y。工具总质量暂估 75 g。球质量、阻尼和接触参数需要按实物标定。

验证脚本会在内存里临时重排珠子，测试碰撞和一次直线推扫。只在测试中读取仿真状态。姿态采样仅验证逆解和关节限位，不保证整条轨迹无碰撞。测试用的初始关节跳转和驱动增益仅供仿真检查。
