# MaixCAM Pro OCR 与 MSPM0G3507 双向串口通信

本目录可单独复制到 MaixCAM Pro。`main.py` 使用系统 PP-OCR 模型识别数字 1～8，接收 M0G3507 控制命令，并以 10 Hz 发送稳定识别结果。OCR 现在始终在本地运行，未连接主控时也会在屏幕画出识别框；UART 的 `ENABLE/DISABLE` 只控制结果发送。

## 不接主控先测试识别和画框

先运行：

```bash
python ocr_preview.py
```

该程序不初始化 UART，也不需要小车或 MSPM0：

- 红框：OCR 检测到了文字区域，但结果不是合格的 1～8 或置信度不足。
- 绿框：识别为 1～8 且置信度不低于 0.60，与主控锁定阈值一致。
- `RAW:0`：检测器没有找到任何文字框，应检查模型文件、镜头对焦、距离、反光和卡片占画面比例。

原先 `main.py` 上电默认关闭 OCR，必须收到主控 `ENABLE` 才执行识别，因此单独测试时不会出现任何框；该问题已经修正。

## 硬件接线

| MaixCAM Pro | MSPM0G3507 | 说明 |
| --- | --- | --- |
| A19 / UART1_TX | PA22 / UART2_RX | MaixCAM 发、M0 收 |
| A18 / UART1_RX | PB15 / UART2_TX | M0 发、MaixCAM 收（PA21/PA23 为 VREF，改用已引出的 PB15） |
| GND | GND | 必须共地 |

MaixCAM2 使用 B0/B1 时，MSPM0 端保持不变：

| MaixCAM2 | MSPM0G3507 | 说明 |
| --- | --- | --- |
| B0 / UART2_TX | PA22 / UART2_RX | MaixCAM2 发、M0 收 |
| B1 / UART2_RX | PB15 / UART2_TX | M0 发、MaixCAM2 收 |
| GND | GND | 必须共地 |

`main.py` 会通过 `device_id()` 自动选择 MaixCAM2 的 `/dev/ttyS2` 和 B0/B1，或 MaixCAM Pro 的 `/dev/ttyS1` 和 A18/A19。

- 串口参数：115200、8 数据位、无校验、1 停止位（8N1）。
- 两侧 UART 都是 3.3 V 逻辑电平，不能接 5 V TTL。
- MaixCAM Pro 建议使用独立稳定的 5 V 电源，电源地与小车控制板地相连。
- LP-MSPM0G3507 上 PA22 默认连接光线传感器；使用 PA22/UART2_RX 前请断开 J16。
- PB15 改作 UART2_TX 后，原超声波 ECHO 已在 SysConfig 中移到 PA16，TRIG 仍为 PB16。

## 部署到 MaixCAM Pro

1. 确认 MaixPy 版本不低于 4.6，且模型文件 `/root/models/pp_ocr.mud` 存在。
2. 用 MaixVision、SSH/SCP 或 U 盘把本目录复制到板端，例如 `/root/maixcampro_ocr_uart`。
3. 在该目录运行 `main.py`。代码会把 A18/A19 映射到 UART1，并打开 `/dev/ttyS1`。
4. 程序启动后本地 OCR 和画框立即运行，UART 结果发送默认关闭；M0 每 500 ms 发送一次 `ENABLE`，收到首个心跳后停止重试。

## 通信协议

所有帧均为：

```text
0xAA | payload_length(uint16 little-endian) | payload | checksum | 0x55
```

`checksum` 是“长度的两个字节 + payload 所有字节”的 8 位累加和。当前双向负载固定为 16 字节，即四个 little-endian `int32`。

MaixCAM Pro → M0G3507：

| int32 序号 | 字段 | 含义 |
| --- | --- | --- |
| 1 | digit | 0=没有稳定结果，1～8=识别数字 |
| 2 | score_milli | 置信度乘 1000 |
| 3 | center_x | OCR 四边形中心 X；无结果为 -1 |
| 4 | center_y | OCR 四边形中心 Y；无结果为 -1 |

M0G3507 → MaixCAM Pro：

| int32 序号 | 字段 | 含义 |
| --- | --- | --- |
| 1 | command_id | 命令号 |
| 2 | arg0 | 命令参数 |
| 3 | reserved | 固定为 0 |
| 4 | sequence | M0 递增命令序号 |

命令号：

- `1 ENABLE`：开启 OCR 和 10 Hz 结果心跳。
- `2 DISABLE`：关闭 OCR，并停止结果心跳。
- `3 RESET`：清除目标过滤和稳定识别状态，保持当前启停状态。
- `4 SET_TARGET`：`arg0` 为 1～8，只接受指定数字。

M0 端可调用：

```c
maixcam_comm_enable();
maixcam_comm_disable();
maixcam_comm_reset();
maixcam_comm_set_target(5U);
```

## 识别策略

- 只接受 OCR 文本严格等于 `"1"`～`"8"` 的对象。
- 未设置目标时选择置信度最高的数字；设置目标后忽略其他数字。
- 同一数字连续 3 帧才成为稳定结果。
- 稳定数字连续 3 帧丢失或变化后清除；无稳定结果时发送 `(0, 0, -1, -1)`。
- 屏幕显示 OCR 框、启停状态、目标、稳定数字、置信度、中心点、收发计数、错误计数和 FPS。

## 离线协议测试

在电脑上进入本目录后运行：

```powershell
python protocol_test.py
python vision_logic_test.py
python -m py_compile main.py serial_protocol.py protocol_test.py
```

测试覆盖正常帧、逐字节拆包、连续粘包、前导噪声、错误长度、错误校验、错误帧尾、错误后的自动恢复，以及数字过滤、框绘制调用、目标过滤和三帧稳定投票。

## 硬件联调顺序

1. 先不放数字卡片上电，M0 非 TASK3 界面应从 `OCR:DISCONNECTED` 变为 `OCR:0 S:0`。
2. 依次展示数字 1～8，保持至少 3 个相机帧，OLED 应显示对应数字和 0～1000 的置信度。
3. 调用 `maixcam_comm_set_target(n)`，确认其他数字不再成为稳定结果。
4. 调用 `maixcam_comm_disable()`，确认心跳停止并在 500 ms 后显示失联；再次 `ENABLE` 后恢复。
5. 分别测试 M0 先上电、MaixCAM 先上电，以及拔插串口线后的自动恢复。
