# 双销重放

按[精密操作指南](../../README.md)安装依赖后，在仓库根目录运行 `python precision/replay.py double`。该命令用同一组记录指令对比四种控制器。SuperServo（CTC + NDO）的扰动观测器使用限幅后的关节指令力矩。

[Mac 固定轨迹复核](../../../docs/reproduction.md#controller-inputs-and-validation)中，单边间隙 0.1 mm，双销均落座，TCP 跟踪 RMSE 为 0.023696 mm。以下步骤用于单独重放和生成视频。

macOS 下使用 Python 3.11、Tk、Git 和 Xcode 命令行工具。从仓库根目录打开本任务文件夹后进入 code。prepare.py 复制随仓库提供的 Panda 模型并解压原始规划的期望轨迹。每次重放请用新输出目录。

```bash
python3.11 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python prepare.py
src=../data/1797429471009666000
out=results/double010
.venv/bin/python double_guarded.py "$src" "$out" --clearance-mm 0.1
.venv/bin/python double_report.py "$src" "$out"
.venv/bin/python double_inset.py "$out"
.venv/bin/python double_closeup.py "$out"
.venv/bin/python double_demo.py "$out"
```

仅重放双销任务。四个控制器共用同一组 500 Hz 参考与夹爪命令。所有执行时刻都来自原始指令，视频按仿真时间原速重绘。末端跟踪误差取每个控制周期开始时的读数。角落的特写仅为事后观察，未作为输入。输出 metrics.csv、四组逐周期轨迹、接触记录和三段视频。不同硬件上的浮点数与墙钟耗时可能不同。

原始规划条件为单边间隙 0.5 mm，来自 Skydive 的桌面试次。重放采用收紧后的夹爪软限位，两种间隙下均限制最大开度 80 mm。原试次全开读数为 85.22 mm，不能直接拿原试次与 0.1 mm 组作单因素比较。对照数据见 data/guarded-050.csv。要重跑对照，设新目录并传入 --clearance-mm 0.5。桌面推理成本不可获取，见原始 summary.csv。重放没有新增模型调用。
