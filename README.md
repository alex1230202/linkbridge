# LinkBridge v1.1 · AirLink × StreamDDC

集成验证：C++20 AirLink 生成自定义 OFDM 数据包，把它插值、搬移到中频并施加损伤；Icarus 执行 StreamDDC 的 SystemVerilog 下变频/四倍降采样；AirLink 从 HDL 产生的 IQ 盲同步接收，逐字节验收。三条比较线路读取完全相同的 16 位 ADC 量化输入，分别为跳过滤波、浮点半带滤波和 RTL 半带滤波。

v1.1 在 RTL 输出后增加可选的软件单音抵消。对 +20 dB 稳定带内单音，同一份 IQ 从 0/16 恢复到 16/16；干扰中途跳频时拒绝抵消。未更改 StreamDDC RTL 或 AirLink 接收机。

[离线报告](evidence/report.html) · [实验与边界](docs/DESIGN.md) · [原始计数](evidence/results.csv)

## 复跑

Linux 或 Windows WSL；需 Python 3.10+、NumPy、支持 C++20 的编译器、GNU Make、Icarus Verilog。两个上游的必要源码已随包固定，不需要二次克隆。

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
make -j3 report
```

浏览器打开 `build/report.html`。只想验证附带的组合场景，可运行：

```sh
make -j3 all
./build/airlink decode evidence/combined-rtl.cf32 197 --track-clock
```

预期序号和字节见 `evidence/expected-packets.tsv`。这是离线 RTL/软件联调，没有连接 FPGA、ADC 或 SDR 硬件。

## 稳定带内单音的快速复现

```sh
python tools/tone_cancel.py evidence/in-band-rtl.cf32 build/in-band-clean.cf32
./build/airlink decode build/in-band-clean.cf32 197 --track-clock
```

这个文件来自原 RTL；不经过第一条命令直接解码时得到 0/16。该抵消器需要已知空闲片段，只对持续单音成立。
