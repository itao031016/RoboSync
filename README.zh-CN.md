# RoboSync

[English](README.md) · [RoboSHM 双向示例](examples/roundtrip.py) · [自动化测试](tests/test_session.py)

RoboSync 保存多路传感器的原始数组和时间戳。录制一次后，你可以反复调整对齐容差，查看每张相机图像对应的关节和触觉数据，判断它们是否足够接近。

核心依赖为 Python 3.10 及以上版本和 NumPy。你可以把采集程序读到的数组交给它。示例使用合成数据，无需连接相机或机器人。

## 快速体验

```bash
git clone https://github.com/itao031016/RoboSync.git
cd RoboSync
python3 -m venv .venv
source .venv/bin/activate
python -m pip install .
robosync-sensors demo recordings/demo
robosync-sensors inspect recordings/demo --reference camera --limit-ms 25
```

以 5 帧 RGB-D 图像为基准，允许最大时间偏差为 25 毫秒。

| 数据流 | 原始样本数 | 超出容差的匹配次数 | 最大绝对偏差 |
| --- | ---: | ---: | ---: |
| 相机 | 5 | 0 | 0 毫秒 |
| 关节 | 10 | 0 | 10 毫秒 |
| 触觉 | 2 | 3 | 70 毫秒 |

例如，第 90 毫秒的图像距离最近的触觉样本（第 160 毫秒）相差 70 毫秒。这个样本会保留，同时标记为 `stale=True`。可以修改 `--limit-ms` 重跑 `inspect`。为保护已有数据，`demo` 只接受尚不存在的目录。

## 录制与对齐

```python
import numpy as np
from robosync import Recorder, Session

with Recorder("recordings/example") as rec:
    rec.write("arm", 0, {"q": np.array([0.1, 0.2])})
    rec.write("camera", 10_000_000, {"depth_mm": np.ones((48, 64), np.uint16)})
    rec.write("arm", 20_000_000, {"q": np.array([0.3, 0.4])})

session = Session("recordings/example")
limits = {"camera": 0, "arm": 10}
for frame in session.frames("camera", limits, linear=("arm",)):
    arm = frame.matches["arm"]
    print(arm.stamps_ns, arm.arrays["q"], arm.stale)
    # (0, 20000000) [0.2 0.3] False
```

- 所有数据流必须使用同一时钟基准，时间戳为非负整数纳秒，每路严格递增。可以交错写入多路数据。请用单线程写入，关闭录制器后再读取。
- 每个基准样本对应一帧。默认选择时间最近的样本，距离相等时优先较早者。偏差为最近样本时间减去基准时间，正值代表样本较晚。恰好等于容差时仍有效。
- 每路都要指定容差，单位为毫秒。用 `session.streams` 核实所有预期的传感器都有记录。完全没有上报的传感器不会出现在统计表里。
- 只对形状和字段一致的连续浮点信号开启线性插值。前后两点都在容差内时才插值，结果为 float64，同时保留两个源时间戳和元数据。其他情况取最近样本。偏差始终按最近原始样本计算。
- 离线匹配可能使用基准时刻之后的数据。工具不校准硬件时钟，也不补偿时钟漂移。

## 通过 RoboSHM 回放

在 Linux 上安装可选的 [RoboSHM](https://github.com/itao031016/RoboSHM) 后运行示例。示例会在临时目录中创建独立输入和输出通道。

```bash
python -m pip install 'git+https://github.com/itao031016/RoboSHM.git@eb0a49dd0a1a4261f502add641d57687c7e6339a'
python examples/roundtrip.py
```

`Recorder.write_packet` 要求数据包元信息包含 `stamp_ns`。调用 `Session.replay` 时，`speed=1` 尽量按原节奏回放，`speed=2` 为两倍速，默认值 0 表示不等待。读取端可从 `packet.arrays["camera.depth_mm"]` 获取图像，从 `packet.meta["sources"]` 获取各路对齐信息。请按整帧大小分配槽位，慢读者可能跳帧。

## 文件和测试

每次录制生成一个 `index.jsonl` 索引和一组未压缩的 NPZ 样本。请使用常见定长数值数组、布尔数组和 JSON 元数据。仅打开可信的录制文件。长时间录制前应预估磁盘容量和可用文件数量。

运行 `python -m pip install '.[test]'` 和 `python -m pytest -q` 即可测试。反馈问题时请附上 Python、NumPy 版本和可复现的合成数据示例。

本项目采用 [Apache-2.0](LICENSE) 许可证。
