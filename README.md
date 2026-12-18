# Bead-Sweaping-Demo · PiPER 扫珠场景

![场景全景](Overview.png)

## 打开场景

使用 Linux、NVIDIA GPU、Isaac Sim 6.1 和 curl。克隆后在项目根目录执行以下命令，下载 [松灵 PiPER 模型](https://github.com/agilexrobotics/agx_arm_sim/tree/10eb262ca3456da124c9eac08410277eece9b319)。模型约 38 MB，已下载的文件会复用。

```bash
./download_assets.sh
```

在 Isaac Sim 中打开 `scene/BeadSweeping.usda`，选择 `/World/Overview` 查看全景，或选择 `/World/Overhead` 查看俯视画面（4:3）。按 Play 开始物理仿真。当前阶段没有自动聚拢策略。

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
