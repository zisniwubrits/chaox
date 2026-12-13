# Core/Inc — 接口层

头文件只放声明与类型，不放实现。新增模块时按这里的顺序改三处：`Inc/<模块>.h` → `Src/<模块>.c` → 根 `CMakeLists.txt` 的 `target_sources`。

## 现有头文件

| 文件 | 内容 | 备注 |
|---|---|---|
| `main.h` | 包含 `stm32g4xx_hal.h`、`Error_Handler()` 声明 | 仅改 `USER CODE` 区；不要把业务声明塞进来 |
| `motor.h` | `LeftMotor` / `RightMotor` / `LeftMotor_Back` / `RightMotor_Back` / `Motor_Stop` | 入参 `int16_t pwm`，0..999 |
| `track.h` | `Track_Read`、`Track_ReadMiddleSensor`、`Track_Error`、`Lost_Flag`、`LastDirection`、`MiddleSensor`、`Track_CrossFlag`、`Track_ClearCrossFlag()` | 路口标志 `extern uint8_t Track_CrossFlag`（锁存，唯一清除入口是 `Track_ClearCrossFlag()`）；`extern uint8_t Lost_Flag;` 写了两次，重复声明无害，清理时可删一行 |
| `PID.h` | `float PID_Calc(float error);` | 不依赖 `main.h`，也没有参数声明；`Kp/Ki/Kd` 在 `PID.c` 里是非 `static` 全局量，但本头文件没有 `extern` 声明，外部无处可引用 |
| `stm32g4xx_hal_conf.h` | HAL 模块开关 | CubeMX 生成，只改 `USER CODE` 区；开模块要同步把对应 `.c` 加进 `cmake/stm32cubemx/CMakeLists.txt` |
| `tim.h` / `gpio.h` | `htim1` / `htim2` / `htim15`、`MX_*_Init()` | CubeMX 生成 |

## 约定

- 头文件用 `#ifndef __XXX_H` 守卫，包含 `main.h` 来拿 HAL 类型。
- 跨模块共享的变量在 `Core/Inc` 里 `extern`，定义留在所属 `.c`；不要在头文件里定义变量。
- 改函数签名时同步改 `Core/Src` 的实现与所有调用点，然后跑一次构建。
- 引脚宏（如 `TRIG_PIN`、`LED_PIN`）现在散在 `Src/main.c` 顶部；要复用时提到 `Inc/` 而不是在多个 `.c` 里各写一份。
