# 传送带复现

按[精密操作指南](../../README.md)安装依赖后，在仓库根目录运行 `python precision/replay.py belt`。该命令用同一组记录指令对比四种控制器。SuperServo（CTC + NDO）的扰动观测器使用限幅后的关节指令力矩。

[Mac 固定轨迹复核](../../../docs/reproduction.md#controller-inputs-and-validation)中，带速为 32 mm/s，两件均入箱，TCP 跟踪 RMSE 为 0.023506 mm。以下步骤用于单独重放和生成视频。

在 macOS 从仓库根目录打开本任务文件夹后进入 code 目录，使用 Python 3.11、Tk 和 Xcode 命令行工具。prepare.py 复制随仓库提供的 Panda 模型并解压参考轨迹。

```bash
python3.11 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python prepare.py
.venv/bin/python compare_bin.py ../data/route 1 results/replay
.venv/bin/python render_bin_compare.py results/replay
mkdir -p results/videos
.venv/bin/python present_bin.py results/videos route=../data/route jog=../data/jog-1 jog-fast=../data/jog-3
.venv/bin/python render_jog_inputs.py ../data results/videos results/inputs
```

每次重放用新输出目录。参考 CSV 仅保留时间、末端期望位置、速度、加速度和夹爪指令。四种控制器独立步进，无外力。视频重绘使用各试次原始关节和物体姿态。绿线根据当时已接受的计划重建，校验每次更新前的参考位置。

From the repository root, run `python precision/replay.py belt` for the recorded trial.


加快版按键视频见 results/inputs/jog-fast.mp4。按键只由该次试验的 events.jsonl 和 buttons.csv 读取。每帧显示仿真时间对应的方向键状态。黄色为单次点击的 0.36 秒提示，方向键和夹爪点击分开计数。
