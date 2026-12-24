/**
  ******************************************************************************
  * @file           : xstepper.cpp
  * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
  * @brief          : 步进电机底层驱动实现
  ******************************************************************************
  */

/* ------------------------------ Includes ------------------------------ */

#include "xstepper.h"
#include "stm32f4xx_hal.h"
#include <cmath>

/* ------------------------------ Helpers ------------------------------ */

namespace
{
  static inline uint32_t EnterIrqCritical(void)
  {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
  }

  static inline void ExitIrqCritical(uint32_t primask)
  {
    __set_PRIMASK(primask);
  }

  static inline int32_t ClampStepVel(int32_t vel, int32_t max_vel)
  {
    if (max_vel <= 0)
    {
      return 0;
    }
    if (vel > max_vel)
    {
      return max_vel;
    }
    if (vel < -max_vel)
    {
      return -max_vel;
    }
    return vel;
  }
} // namespace

/* ------------------------------ Functions ------------------------------ */

namespace xstepper
{
  Stepper::Stepper(TIM_HandleTypeDef *p_htim, uint32_t channel, uint32_t tim_freq,
                   float step_angle, float step_division,
                   GPIO_TypeDef *dir_port, uint16_t dir_pin,
                   GPIO_TypeDef *n_enable_port, uint16_t n_enable_pin)
      : p_htim(p_htim), channel(channel), tim_freq(tim_freq),
        step_angle(step_angle), step_division(step_division),
        dir(1), step_max_vel(0), step_acc(0),
        dir_port(dir_port), dir_pin(dir_pin),
        n_enable_port(n_enable_port), n_enable_pin(n_enable_pin),
        mode(STEPPER_MODE_IDLE), is_running(false),
        step_target_angle(0), step_current_angle(0),
        step_target_velocity(0), step_current_velocity(0),
        step_position_target_velocity(0), last_step_dir(0),
        acc_remainder(0), tim_base_started(false)
  {
  }

  void Stepper::MotionConfig(int8_t dir, uint32_t step_max_vel, uint32_t step_acc)
  {
    uint32_t pm = EnterIrqCritical();
    this->dir = (dir >= 0) ? 1 : -1;
    this->step_max_vel = (int32_t)step_max_vel;
    this->step_acc = (step_acc > 0U) ? (int32_t)step_acc : 1;
    ExitIrqCritical(pm);

    if (!this->tim_base_started)
    {
      __HAL_TIM_SET_AUTORELOAD(this->p_htim, 999U);
      __HAL_TIM_SET_COMPARE(this->p_htim, this->channel, 0U);
      __HAL_TIM_SET_COUNTER(this->p_htim, 0U);
      /* 先以 CCR=0 开启 PWM 通道（含 TIM8 MOE，输出恒低零脉冲），再开启 Base 更新中断；
       * 后续全程不再调用 HAL_TIM_PWM_Stop，避免 __HAL_TIM_DISABLE 清零 CR1.CEN 导致定时器永久停摆 */
      HAL_TIM_PWM_Start(this->p_htim, this->channel);
      HAL_TIM_Base_Start_IT(this->p_htim);
      this->tim_base_started = true;
    }
  }

  void Stepper::SetMode(StepperMode_t mode)
  {
    uint32_t pm = EnterIrqCritical();
    // A timer interrupt between mode change and first target must not
    // resurrect a stale position target from a previous homing/velocity phase.
    if (mode == STEPPER_MODE_POSITION && this->mode != STEPPER_MODE_POSITION)
      this->step_target_angle = this->step_current_angle;
    if (mode != STEPPER_MODE_VELOCITY) this->velocity_bounded = false;
    this->mode = mode;
    if (mode == STEPPER_MODE_IDLE)
    {
      this->step_target_velocity = 0;
      this->step_current_velocity = 0;
      this->acc_remainder = 0;
      this->last_step_dir = 0;
      this->SetPWM(0);
      HAL_GPIO_WritePin(this->n_enable_port, this->n_enable_pin, GPIO_PIN_SET);
    }
    else
    {
      HAL_GPIO_WritePin(this->n_enable_port, this->n_enable_pin, GPIO_PIN_RESET);
    }
    ExitIrqCritical(pm);
  }

  void Stepper::StopImmediate(bool disable_driver)
  {
    uint32_t pm = EnterIrqCritical();
    this->step_target_velocity = 0;
    this->step_current_velocity = 0;
    this->step_target_angle = this->step_current_angle;
    this->velocity_bounded = false;
    this->acc_remainder = 0;
    this->last_step_dir = 0;
    this->SetPWM(0);
    if (disable_driver)
    {
      this->mode = STEPPER_MODE_IDLE;
      HAL_GPIO_WritePin(this->n_enable_port, this->n_enable_pin, GPIO_PIN_SET);
    }
    ExitIrqCritical(pm);
  }

  int64_t Stepper::AngleToStep(float angle) const
  {
    return (int64_t)llroundf(angle * this->step_division / this->step_angle);
  }

  void Stepper::SetTargetAngle(float target_angle_f)
  {
    int64_t target_step = AngleToStep(target_angle_f);
    uint32_t pm = EnterIrqCritical();
    this->step_target_angle = target_step;
    this->step_position_target_velocity = this->step_max_vel;
    ExitIrqCritical(pm);
  }

  void Stepper::SetTargetAngleWithVel(float target_angle_f, float target_velocity_f)
  {
    int64_t target_step = AngleToStep(target_angle_f);
    float raw_vel = fabsf(target_velocity_f * this->step_division / this->step_angle);
    int32_t step_vel = (int32_t)lroundf(raw_vel);
    if (step_vel > this->step_max_vel)
    {
      step_vel = this->step_max_vel;
    }
    if (step_vel < 0)
    {
      step_vel = 0;
    }

    uint32_t pm = EnterIrqCritical();
    this->step_target_angle = target_step;
    this->step_position_target_velocity = step_vel;
    ExitIrqCritical(pm);
  }

  void Stepper::SetTargetVelocity(float target_velocity_f, const int64_t *stop_step)
  {
    int32_t step_velocity = (int32_t)lroundf(target_velocity_f * this->step_division / this->step_angle);
    int32_t clamped = ClampStepVel(step_velocity, this->step_max_vel);
    uint32_t pm = EnterIrqCritical();
    this->velocity_bounded = stop_step != nullptr;
    if (stop_step) this->velocity_stop_step = *stop_step;
    this->step_target_velocity = clamped;
    ExitIrqCritical(pm);
  }

  void Stepper::SetVelocityHard(float target_velocity_f)
  {
    int32_t step_velocity = (int32_t)lroundf(target_velocity_f * this->step_division / this->step_angle);
    int32_t clamped = ClampStepVel(step_velocity, this->step_max_vel);
    uint32_t pm = EnterIrqCritical();
    this->velocity_bounded = false;
    this->step_target_velocity = clamped;
    this->step_current_velocity = clamped;
    this->acc_remainder = 0;
    if (clamped == 0)
    {
      this->last_step_dir = 0;
      this->SetPWM(0);
    }
    ExitIrqCritical(pm);
  }

  void Stepper::SetAngle(float angle_f)
  {
    int64_t step_now = AngleToStep(angle_f);
    uint32_t pm = EnterIrqCritical();
    this->step_current_angle = step_now;
    ExitIrqCritical(pm);
  }

  int64_t Stepper::GetCurrentStep(void) const
  {
    uint32_t pm = EnterIrqCritical();
    int64_t val = this->step_current_angle;
    ExitIrqCritical(pm);
    return val;
  }

  int32_t Stepper::GetCurrentStepVelocity(void) const
  {
    return this->step_current_velocity;
  }

  bool Stepper::AtRest(void) const
  {
    // 写入新目标后的首个定时器中断之前，当前速度仍为零，但可能有待发脉冲。
    uint32_t pm = EnterIrqCritical();
    const bool stopped = !is_running && step_current_velocity == 0 &&
        (mode == STEPPER_MODE_POSITION ? step_current_angle == step_target_angle
                                       : step_target_velocity == 0);
    ExitIrqCritical(pm);
    return stopped;
  }

  void Stepper::SetPWM(uint32_t pwm_freq)
  {
    if (pwm_freq == 0U)
    {
      /* 严禁调用 HAL_TIM_PWM_Stop：该函数内部会执行 __HAL_TIM_DISABLE 清零 CR1.CEN，
       * 会连带杀死更新中断导致回零触限位或任意停机后该轴永久卡死。
       * 在 PWM1 模式下置 CCR=0 即保证 0% 占空比（无脉冲输出），同时保持 1kHz 轮询中断常活。 */
      __HAL_TIM_SET_COMPARE(this->p_htim, this->channel, 0U);
      __HAL_TIM_SET_AUTORELOAD(this->p_htim, 999U);
      if (__HAL_TIM_GET_COUNTER(this->p_htim) >= 999U)
      {
        __HAL_TIM_SET_COUNTER(this->p_htim, 0U);
      }
      this->is_running = false;
      return;
    }

    uint32_t period_ticks = (this->tim_freq + (pwm_freq / 2U)) / pwm_freq;
    if (period_ticks < 2U)
    {
      period_ticks = 2U;
    }
    uint32_t arr = period_ticks - 1U;
    if (arr > 0xFFFFU)
    {
      arr = 0xFFFFU;
    }

    __HAL_TIM_SET_AUTORELOAD(this->p_htim, arr);
    __HAL_TIM_SET_COMPARE(this->p_htim, this->channel, (arr + 1U) / 2U);
    if (__HAL_TIM_GET_COUNTER(this->p_htim) >= arr)
    {
      __HAL_TIM_SET_COUNTER(this->p_htim, 0U);
    }

    if (!this->is_running)
    {
      __HAL_TIM_SET_COUNTER(this->p_htim, 0U);
      this->is_running = true;
    }
  }

  void Stepper::OutputStepVelocity(int32_t step_velocity)
  {
    int32_t real_step_velocity = (int32_t)this->dir * step_velocity;
    if (real_step_velocity == 0)
    {
      /* 零速仅停止脉冲，保持 DIR 电平稳定且清除方向步进标记 */
      this->last_step_dir = 0;
      this->SetPWM(0U);
      return;
    }

    if (real_step_velocity > 0)
    {
      HAL_GPIO_WritePin(this->dir_port, this->dir_pin, GPIO_PIN_SET);
    }
    else
    {
      HAL_GPIO_WritePin(this->dir_port, this->dir_pin, GPIO_PIN_RESET);
    }

    this->last_step_dir = (step_velocity > 0) ? 1 : -1;
    uint32_t abs_freq = (real_step_velocity > 0) ? (uint32_t)real_step_velocity : (uint32_t)(-real_step_velocity);
    this->SetPWM(abs_freq);
  }

  int32_t Stepper::VelocityLoop(void)
  {
    if (this->step_current_velocity == this->step_target_velocity)
    {
      this->acc_remainder = 0U;
      return this->step_current_velocity;
    }

    uint32_t arr_plus_1 = __HAL_TIM_GET_AUTORELOAD(this->p_htim) + 1U;
    uint32_t pwm_freq = (arr_plus_1 > 0U) ? (this->tim_freq / arr_plus_1) : 1000U;
    if (pwm_freq == 0U)
    {
      pwm_freq = 1U;
    }

    /* 使用余数累加器避免 step_acc < pwm_freq 时整除归零导致速度锁死 */
    uint64_t total_acc = (uint64_t)((this->step_acc > 0) ? this->step_acc : 1) + (uint64_t)this->acc_remainder;
    int32_t delta_v = (int32_t)(total_acc / (uint64_t)pwm_freq);
    this->acc_remainder = (uint32_t)(total_acc % (uint64_t)pwm_freq);

    int32_t diff = this->step_target_velocity - this->step_current_velocity;
    if (diff > 0)
    {
      if (delta_v >= diff)
      {
        this->step_current_velocity = this->step_target_velocity;
        this->acc_remainder = 0U;
      }
      else
      {
        this->step_current_velocity += delta_v;
      }
    }
    else
    {
      int32_t abs_diff = -diff;
      if (delta_v >= abs_diff)
      {
        this->step_current_velocity = this->step_target_velocity;
        this->acc_remainder = 0U;
      }
      else
      {
        this->step_current_velocity -= delta_v;
      }
    }

    return this->step_current_velocity;
  }

  int32_t Stepper::PositionLoop(void)
  {
    int64_t diff = this->step_target_angle - this->step_current_angle;
    if (diff == 0)
    {
      this->step_target_velocity = 0;
      this->step_current_velocity = 0;
      this->acc_remainder = 0U;
      return 0;
    }

    int32_t vel_dir = (diff > 0) ? 1 : -1;
    uint64_t pos_diff = (diff > 0) ? (uint64_t)diff : (uint64_t)(-diff);

    /* 64 位无溢出计算梯形减速距离 v^2 / (2a)，彻底消除 >28.96mm/s 时的 32 位有符号溢出 */
    int32_t cur_v = this->step_current_velocity;
    uint64_t abs_v = (cur_v >= 0) ? (uint64_t)cur_v : (uint64_t)(-cur_v);
    uint64_t denom = 2ULL * (uint64_t)((this->step_acc > 0) ? this->step_acc : 1);
    uint64_t acc_len = (abs_v * abs_v) / denom;

    /* 当已朝目标方向运行且进入减速区时目标速度置 0；若当前速度反向则先减速至 0 再反向 */
    bool moving_towards_target = (cur_v == 0) || ((cur_v > 0) == (vel_dir > 0));
    if (!moving_towards_target || (pos_diff <= acc_len))
    {
      this->step_target_velocity = 0;
    }
    else
    {
      int32_t pos_vel = this->step_position_target_velocity;
      if (pos_vel <= 0)
      {
        pos_vel = 1;
      }
      this->step_target_velocity = vel_dir * pos_vel;
    }

    int32_t next_vel = this->VelocityLoop();

    /* 防止在距终点仍有余步时减速至 0 停滞不前，保证最后几步以最小脉冲速率精确收敛 */
    if (next_vel == 0 && pos_diff > 0ULL)
    {
      next_vel = vel_dir * ((this->step_position_target_velocity < 200 && this->step_position_target_velocity > 0)
                                ? this->step_position_target_velocity
                                : 200);
      this->step_current_velocity = next_vel;
    }

    return next_vel;
  }

  void Stepper::ControlLoop(void)
  {
    /* 按上一拍实际输出的脉冲方向计步，避免急停归零时误减步 */
    if (this->is_running && (this->last_step_dir != 0))
    {
      this->step_current_angle += (int64_t)this->last_step_dir;
    }

    switch (this->mode)
    {
      case STEPPER_MODE_IDLE:
        this->OutputStepVelocity(0);
        break;
      case STEPPER_MODE_VELOCITY:
        // 速度寻零时在定时器内截停本轴，避免等待下一次平台调度时继续发脉冲。
        if (velocity_bounded &&
            ((step_target_velocity > 0 && step_current_angle >= velocity_stop_step) ||
             (step_target_velocity < 0 && step_current_angle <= velocity_stop_step)))
        {
          SetVelocityHard(0.0f);
          break;
        }
        this->OutputStepVelocity(this->VelocityLoop());
        break;
      case STEPPER_MODE_POSITION:
        this->OutputStepVelocity(this->PositionLoop());
        break;
      default:
        this->OutputStepVelocity(0);
        break;
    }
  }
} // namespace xstepper
