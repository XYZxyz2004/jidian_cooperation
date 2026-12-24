/**
  ******************************************************************************
  * @file           : xLinearModule.h
  * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
  * @brief          : 单轴滚珠丝杠直线模组驱动（增加实时速度反馈、限位读取与安全急停接口）
  ******************************************************************************
  */
#ifndef __XLINEARMODULE_H
#define __XLINEARMODULE_H

/* ------------------------------ Includes ------------------------------ */

#include "stm32f4xx_hal.h"
#include "xstepper.h"

/* ------------------------------ Class ------------------------------ */

namespace x_linear_module
{
  typedef enum
  {
    MODULE_MODE_IDLE,
    MODULE_MODE_VELOCITY,
    MODULE_MODE_POSITION,
    MODULE_MODE_ERROR,
  } ModuleMode_t;

  class LinearModule
  {
  public:
    /* 丝杠与运动参数 */
    float lead;    // 导程，单位 mm/rev
    int8_t dir;    // 逻辑正向映射（+1 或 -1）
    float max_vel; // 最大速度，单位 mm/s
    float acc;     // 加速度，单位 mm/s^2

    /* 限位接近开关 */
    GPIO_TypeDef *limit_switch1_port;
    uint16_t limit_switch1_pin;
    GPIO_TypeDef *limit_switch2_port;
    uint16_t limit_switch2_pin;

    /* 直线模组状态 */
    volatile ModuleMode_t mode = MODULE_MODE_IDLE;
    xstepper::Stepper stepper;

    LinearModule(TIM_HandleTypeDef *p_htim, uint32_t channel, uint32_t tim_freq,
                 float step_angle, float step_division,
                 GPIO_TypeDef *dir_port, uint16_t dir_pin,
                 GPIO_TypeDef *n_enable_port, uint16_t n_enable_pin,
                 GPIO_TypeDef *limit_switch1_port, uint16_t limit_switch1_pin,
                 GPIO_TypeDef *limit_switch2_port, uint16_t limit_switch2_pin,
                 float lead);

    void MotionConfig(int8_t dir, float max_vel, float acc);
    void SetMode(ModuleMode_t mode);
    void SetPosition(float position);
    void SetTargetPosition(float position);
    void SetTargetPositionWithVelocity(float position, float velocity);
    void SetTargetVelocity(float velocity, const int64_t *stop_step = nullptr);
    void SetTargetVelocityHard(float velocity);
    void StopHard(bool disable_driver = false);

    float GetPosition(void) const;
    int64_t StepsForPosition(float position) const;
    float QuantizedPosition(float position) const;
    float GetVelocity(void) const;
    bool IsLimitMinTriggered(void) const;
    bool IsLimitMaxTriggered(void) const;

    void ControlLoop(void);

  private:
    float PositionFromStep(int64_t steps) const;
  };
} // namespace x_linear_module

#endif
