# 在 macOS 复现八边形插销

按[精密操作指南](../../README.md)安装依赖后，在仓库根目录运行 `python precision/replay.py pin`。该命令用同一组记录指令对比四种控制器。SuperServo（CTC + NDO）的扰动观测器使用限幅后的关节指令力矩。

[Mac 固定轨迹复核](../../../docs/reproduction.md#controller-inputs-and-validation)中，摆位 5、单边间隙 0.1 mm，插销落座，TCP 跟踪 RMSE 为 0.018136 mm。以下步骤用于单独重放和生成视频。

从仓库根目录打开本任务文件夹后进入 code 目录。需要 Python 3.11、Tk、Git 和 Xcode 命令行工具。prepare.py 复制随仓库提供的 Panda 模型并解压参考指令。

```bash
python3.11 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python prepare.py
src=../data/1797424505630106000
out=results/pin010
.venv/bin/python paired_pin.py "$src" "$out" --clearance-mm 0.1
.venv/bin/python pin_pair_audit.py "$out" "$src"
.venv/bin/python render_bin_compare.py "$out"
.venv/bin/python pin_alignment_video.py "$out"
```

每次改用新输出目录。摆位 5、4、6 对应 1797424505630106000、1797425262672345000、1797425416433153000。可把间隙改为 0.5。输出 paired.csv、pin_audit.csv 和 pin-alignment.mp4。按仿真时间 1 倍重绘，最后 13 帧判定落座。通过要求销心偏差和肩面高度误差均不超过单边间隙，角点不越孔壁（数值余量 0.00001 mm），夹爪至少张开 75 mm。撤回距离单列。

参考 CSV 只保留时间、末端期望位置、速度、加速度和夹爪指令。布局文件用于重建仿真环境。positions.npy 及接触哈希用于离线复核。相同运行环境下 0.5 mm NDO 会校验原试次的每帧姿态和接触记录，跨平台浮点差异可能触发校验失败。桌面 UI 来自 payload-route c8bf1dd 与本地适配。打包版以布局数值替代大体积二进制场景，复现仅支持单个八边形销。

键盘视频在原始传感器录像上叠加 events.jsonl 的按键事件，文字亮起时长不改变实际命令。压缩包保留事件和轨迹，不含原始桌面录像。桌面耗时含启动、等待和推理，摆位 6 在首次提交前还包含启动器恢复等待。模型调用、Token 和费用无法读取时记 NA。重放不调用模型。桌面 CSV 中路径提交包含已接受的在线更新，两者不可相加。试次编号的前缀 t 用于避免表格软件截断长整数。
