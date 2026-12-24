#pragma once
#include <stdint.h>
struct GPIO_TypeDef {};
struct TIM_HandleTypeDef { uint32_t reload, counter, compare; };
enum GPIO_PinState { GPIO_PIN_RESET, GPIO_PIN_SET };
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin);
uint32_t HAL_GetTick();

// Single-threaded timer model for the motion integration test.
inline uint32_t __get_PRIMASK() { return 0; }
inline void __disable_irq() {}
inline void __set_PRIMASK(uint32_t) {}
inline void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState) {}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
inline void HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t) {}
inline void HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *) {}
#define __HAL_TIM_SET_AUTORELOAD(t, v) ((t)->reload = (v))
#define __HAL_TIM_SET_COUNTER(t, v) ((t)->counter = (v))
#define __HAL_TIM_SET_COMPARE(t, ch, v) ((t)->compare = (v))
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->reload)
#define __HAL_TIM_GET_COUNTER(t) ((t)->counter)
