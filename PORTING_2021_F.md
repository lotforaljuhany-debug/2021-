# 2021 F 题移植状态

这个目录是从 2022 年小车工程复制出的独立工作副本。旧工程的电机、编码器、
八路灰度、IMU、超声波、OLED 和 MaixCAM UART 驱动都保留，原 2022 任务逻辑
暂时仍在 `imu660rb-fusion-oled-hardware-spi/main.c` 中。

## 已完成的第一阶段

- `medicine_car.c/.h`：与硬件无关的送药流程状态机。
- `medicine_car_maixcam.c/.h`：状态机和现有 MaixCAM OCR UART 驱动之间的适配层。
- `medicine_car_vision_action.c/.h`：把目标数字的画面位置转换为一次性路口左/右转事件。
- `medicine_car_interaction.c/.h`：供 `main.c` 使用的视觉、状态机和路口决策总入口。
- `tests/medicine_car_test.c`：可在电脑上运行的状态机测试。

视觉与主控的接入示例见 `VISION_MAIN_INTERACTION.md`。

状态顺序为：

```text
WAIT_TARGET -> WAIT_LOAD -> OUTBOUND -> WAIT_UNLOAD
            -> RETURNING -> COMPLETE
```

- 连续 3 个有效 OCR 包且置信度不低于 600，才锁定 1～8 号目标病房。
- 装药和卸药状态分别连续稳定 300 ms 才改变状态。
- 等待阶段和故障阶段始终请求停车。
- 到达病房请求红灯，返回药房后请求绿灯。
- OCR 适配层只消费一次每个新 UART 包，并自动在“任意数字、指定目标、关闭”
  三种识别模式之间切换。

## 为什么还没有替换 `main.c`

现有 `main.c` 是 2022 年圆形赛道的四任务跟车程序。直接把新状态机半接入旧
主循环会留下两套逻辑同时控制电机，存在误启动风险。因此，在确认以下硬件信息
前，新状态机保持为已测试但不驱动电机的独立模块：

1. 药品检测传感器类型、有效电平和 MSPM0 引脚。
2. 红灯、绿灯（以及双车阶段黄灯）的 MSPM0 引脚和有效电平。
3. 红线是否继续使用现有八路灰度模块；若使用，需要实测红线、白底和黑线的
   八路 ADC 原始值。
4. 摄像头安装方向，以及识别病房数字时的典型距离。

## 桌面测试

在 MSPM0 工程目录执行：

```powershell
gcc -std=c11 -Wall -Wextra -Werror -pedantic `
    medicine_car.c tests\medicine_car_test.c -I. `
    -o tests\medicine_car_test.exe
.\tests\medicine_car_test.exe
```

预期输出：`medicine_car tests: OK`。
