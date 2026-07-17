# 视觉与主控交互接入

本工程新增 `medicine_car_interaction.c/.h`，把以下步骤合并成一个可在
`main.c` 周期调用的接口：

```text
MaixCAM UART -> 新鲜 OCR 包 -> 目标房间状态机 -> 一次性路口左/右转事件
```

## 1. 全局对象

在 `main.c` 中加入：

```c
#include "medicine_car_interaction.h"

#define CAMERA_SPLIT_X       160
#define CAMERA_DEADBAND_PX    20

static medicine_car_interaction_t medicine_interaction;
static medicine_car_interaction_outputs_t medicine_result;
```

`CAMERA_SPLIT_X` 是画面中车辆前进红线对应的 X 坐标。必须在摄像头装好后
从 OLED 上观察 `vision_center_x` 并重新标定，不能默认使用 160。

## 2. 初始化

在 `maixcam_comm_init()`、`SysTick_Init()` 之后加入：

```c
medicine_car_interaction_init(
    &medicine_interaction,
    (uint32_t)tick_ms,
    CAMERA_SPLIT_X,
    CAMERA_DEADBAND_PX);
```

## 3. 主循环

串口解析必须高频调用；交互控制器建议每 20 ms 更新一次：

```c
maixcam_comm_process();

medicine_car_interaction_inputs_t inputs = {0};
inputs.now_ms = (uint32_t)tick_ms;
inputs.medicine_sensor_valid = MedicineSensor_IsValid();
inputs.medicine_present = MedicineSensor_IsLoaded();
inputs.target_room_reached = MedicineRoute_TargetReachedEvent();
inputs.pharmacy_reached = MedicineRoute_PharmacyReachedEvent();
inputs.fault_active = MedicineRoute_HasFault();

/* 只在小车停在需要读取随机数字的路口时置 true。 */
inputs.junction_decision_requested =
    MedicineRoute_IsWaitingForVision();

medicine_car_interaction_update(
    &medicine_interaction,
    &inputs,
    &medicine_result);
```

上面的 `MedicineSensor_*` 和 `MedicineRoute_*` 是待接入的硬件/路线接口，不能
在最终程序中用按键伪造装药信号。

## 4. 执行动作

`medicine_result.workflow` 给出送药阶段请求：

```c
switch (medicine_result.workflow.motion) {
    case MEDICINE_MOTION_TO_TARGET:
        MedicineRoute_RunOutbound(
            medicine_result.workflow.target_room);
        break;

    case MEDICINE_MOTION_TO_PHARMACY:
        MedicineRoute_RunReturn();
        break;

    case MEDICINE_MOTION_STOP:
    default:
        Motor_Stop();
        break;
}
```

在路口，连续三个匹配的 OCR 包只会产生一次动作：

```c
switch (medicine_result.junction_action) {
    case MEDICINE_VISION_ACTION_TURN_LEFT:
        MedicineRoute_StartTurnLeft90();
        break;

    case MEDICINE_VISION_ACTION_TURN_RIGHT:
        MedicineRoute_StartTurnRight90();
        break;

    case MEDICINE_VISION_ACTION_NONE:
    default:
        /* 保持停车并等待更多视觉包。 */
        break;
}
```

路线控制器在离开当前路口后必须让
`MedicineRoute_IsWaitingForVision()` 返回 `false`。到下一个路口再次由 `false`
变为 `true`，才会重新使能一次视觉决策。

## 5. 初始数字识别

识别到初始病房号时，不应该直接启动电机：

```c
if (medicine_result.target_locked_event) {
    /* 可以在 OLED 显示目标，但车辆继续停止等待装药。 */
    uint8_t target = medicine_result.workflow.target_room;
    MedicineRoute_SetTarget(target);
}
```

装药传感器连续稳定 300 ms 后，状态机才会输出
`MEDICINE_MOTION_TO_TARGET`。

## 6. 安全互锁

灯光输出的优先级必须高于所有路线动作：

```c
if (medicine_result.workflow.lamp != MEDICINE_LAMP_OFF) {
    Motor_Stop();
    MedicineLamp_Apply(medicine_result.workflow.lamp);
    return;
}
```

不要在 UART 中断中转弯。中断只负责把字节放入环形缓冲区，解析、投票和
动作派发都在主循环完成。
