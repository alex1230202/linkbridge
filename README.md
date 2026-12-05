# LinkBridge v1.1 · AirLink × StreamDDC

端到端离线联调：AirLink 生成 OFDM 包并合成中频信号，StreamDDC 的 SystemVerilog 下变频并四倍降采样，AirLink 再从输出 I/Q 中盲同步解码。三条前端读取相同的 16 位量化输入：无滤波直接抽样、浮点半带滤波、定点 RTL 半带滤波。

[实验报告](evidence/report.html) · [设计、上游来源与限制](docs/DESIGN.md) · [原始计数](evidence/results.csv)

## 验证结果

- **带外干扰：**+24 dB 带外干扰叠加 2.9 个子载波间隔的频偏时，无滤波恢复 0/16，浮点与 RTL 均为 16/16。
- **带内单音：**v1.1 在 RTL 后加入可选的软件抵消。对同一份 +20 dB 稳定单音 I/Q，恢复从 0/16 到 16/16。需要已知空闲片段；单音中途跳频时拒绝抵消。

实验为离线 RTL/软件联调，未连接 FPGA、ADC 或 SDR。

## 复现

Linux / Windows WSL。需要 Python 3.10+、C++20 编译器、GNU Make 和 Icarus Verilog。仓库已固定上游源码版本，不需要另行克隆。

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
make -j3 report
```

报告生成到 `build/report.html`。下列命令可单独验证带内单音抵消：

```sh
python tools/tone_cancel.py evidence/in-band-rtl.cf32 build/in-band-clean.cf32
./build/airlink decode build/in-band-clean.cf32 197 --track-clock
```
