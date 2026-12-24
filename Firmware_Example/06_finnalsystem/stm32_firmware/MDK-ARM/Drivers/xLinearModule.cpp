/**
  ******************************************************************************
  * @file           : xLinearModule.cpp
  * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
  * @brief          : 单轴滚珠丝杠直线模组驱动实现
  ******************************************************************************
  */

/* ------------------------------ Includes ------------------------------ */

#include "xLinearModule.h"
#include "stm32f4xx_hal.h"
#include <cmath>

/* ------------------------------ Functions ------------------------------ */

namespace x_linear_module
{
  LinearModule::LinearModule(TIM_HandleTypeDef *p_htim, uint32_t channel, uint32_t tim_freq,
                             float step_angle, float step_division,
                             GPIO_TypeDef *dir_port, uint16_t dir_pin,
                             GPIO_TypeDef *n_enable_port, uint16_t n_enable_pin,
                             GPIO_TypeDef *limit_switch1_port, uint16_t limit_switch1_pin,
                             GPIO_TypeDef *limit_switch2_port, uint16_t limit_switch2_pin,
                             float lead)
      : lead(lead), dir(-1), max_vel(10.0f), acc(500.0f),
        limit_switch1_port(limit_switch1_port), limit_switch1_pin(limit_switch1_pin),
        limit_switch2_port(limit_switch2_port), limit_switch2_pin(limit_switch2_pin),
        mode(MODULE_MODE_IDLE),
        stepper(p_htim, channel, tim_freq, step_angle, step_division,
                dir_port, dir_pin, n_enable_port, n_enable_pin)
  {
  }

  void LinearModule::MotionConfig(int8_t dir, float max_vel, float acc)
  {
    float safe_max_vel = fabsf(max_vel);
    float safe_acc = fabsf(acc);
    if (safe_max_vel < 0.5f)
    {
      safe_max_vel = 0.5f;
    }
    if (safe_acc < 1.0f)
    {
      safe_acc = 1.0f;
    }

    uint32_t step_max_vel = (uint32_t)lroundf(safe_max_vel / this->lead * 360.0f * this->stepper.step_division / this->stepper.step_angle);
    uint32_t step_acc = (uint32_t)lroundf(safe_acc / this->lead * 360.0f * this->stepper.step_division / this->stepper.step_angle);
    this->dir = (dir >= 0) ? 1 : -1;
    this->max_vel = safe_max_vel;
    this->acc = safe_acc;
    this->stepper.MotionConfig(this->dir, step_max_vel, step_acc);
  }

  void LinearModule::SetMode(ModuleMode_t mode)
  {
    this->mode = mode;
    switch (mode)
    {
      case MODULE_MODE_IDLE:
        this->stepper.SetMode(xstepper::STEPPER_MODE_IDLE);
        break;
      case MODULE_MODE_VELOCITY:
        this->stepper.SetMode(xstepper::STEPPER_MODE_VELOCITY);
        break;
      case MODULE_MODE_POSITION:
        this->stepper.SetMode(xstepper::STEPPER_MODE_POSITION);
        break;
      case MODULE_MODE_ERROR:
        this->stepper.StopImmediate(true);
        break;
      default:
        break;
    }
  }

  void LinearModule::SetPosition(float position)
  {
    this->stepper.SetAngle(position / this->lead * 360.0f);
  }

  void LinearModule::SetTargetPosition(float position)
  {
    this->stepper.SetTargetAngle(position / this->lead * 360.0f);
  }

  void LinearModule::SetTargetPositionWithVelocity(float position, float velocity)
  {
    this->stepper.SetTargetAngleWithVel(position / this->lead * 360.0f, velocity / this->lead * 360.0f);
  }

  void LinearModule::SetTargetVelocity(float velocity, const int64_t *stop_step)
  {
    this->stepper.SetTargetVelocity(velocity / this->lead * 360.0f, stop_step);
  }

  void LinearModule::SetTargetVelocityHard(float velocity)
  {
    this->stepper.SetVelocityHard(velocity / this->lead * 360.0f);
  }

  void LinearModule::StopHard(bool disable_driver)
  {
    this->stepper.StopImmediate(disable_driver);
    if (disable_driver)
    {
      this->mode = MODULE_MODE_IDLE;
    }
  }

  float LinearModule::GetPosition(void) const
  {
    return PositionFromStep(this->stepper.GetCurrentStep());
  }

  int64_t LinearModule::StepsForPosition(float position) const
  {
    return this->stepper.AngleToStep(position / this->lead * 360.0f);
  }

  float LinearModule::QuantizedPosition(float position) const
  {
    return PositionFromStep(StepsForPosition(position));
  }

  float LinearModule::PositionFromStep(int64_t steps) const
  {
    return (float)((double)steps * (double)this->stepper.step_angle * (double)this->lead /
                   ((double)this->stepper.step_division * 360.0));
  }

  float LinearModule::GetVelocity(void) const
  {
    int32_t step_vel = this->stepper.GetCurrentStepVelocity();
    return (float)step_vel * this->stepper.step_angle * this->lead /
           (this->stepper.step_division * 360.0f);
  }

  bool LinearModule::IsLimitMinTriggered(void) const
  {
    return (HAL_GPIO_ReadPin(this->limit_switch1_port, this->limit_switch1_pin) == GPIO_PIN_SET);
  }

  bool LinearModule::IsLimitMaxTriggered(void) const
  {
    return (HAL_GPIO_ReadPin(this->limit_switch2_port, this->limit_switch2_pin) == GPIO_PIN_SET);
  }

  void LinearModule::ControlLoop(void)
  {
    this->stepper.ControlLoop();
  }
} // namespace x_linear_module
