/**
  ******************************************************************************
  * @file           : xstepper.h
  * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
  * @brief          : 步进电机定时器 PWM 梯形加减速底层驱动（修复 64 位原子性、32 位溢出、TIM3 双中断）
  ******************************************************************************
  */
#ifndef __XSTEPPER_H
#define __XSTEPPER_H

/* ------------------------------ Includes ------------------------------ */

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* ------------------------------ Defines ------------------------------ */

#define STEPPER_PI 3.1415926535897932384626433832795f

/* ------------------------------ Class ------------------------------ */

namespace xstepper
{
  typedef enum
  {
    STEPPER_MODE_IDLE,
    STEPPER_MODE_VELOCITY,
    STEPPER_MODE_POSITION,
  } StepperMode_t;

  class Stepper
  {
  public:
    /* PWM生成定时器 */
    TIM_HandleTypeDef *p_htim;
    uint32_t channel;
    uint32_t tim_freq;

    /* 步进电机参数 */
    float step_angle;    // 步距角（度/全步）
    float step_division; // 细分数

    /* 电机控制参数 */
    int8_t dir;           // 电机物理正向映射：+1 或 -1
    int32_t step_max_vel; // 最大速度（pulse/s）
    int32_t step_acc;     // 梯形加速度（pulse/s^2）

    /* 电机控制引脚 */
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    GPIO_TypeDef *n_enable_port;
    uint16_t n_enable_pin;

    /* 电机运行状态 */
    volatile StepperMode_t mode = STEPPER_MODE_IDLE;
    volatile bool is_running = false;
    volatile int64_t step_target_angle = 0;
    volatile int64_t step_current_angle = 0;
    volatile int32_t step_target_velocity = 0;
    volatile int32_t step_current_velocity = 0;

    /* 构造与配置 */
    Stepper(TIM_HandleTypeDef *p_htim, uint32_t channel, uint32_t tim_freq,
            float step_angle, float step_division,
            GPIO_TypeDef *dir_port, uint16_t dir_pin,
            GPIO_TypeDef *n_enable_port, uint16_t n_enable_pin);

    void MotionConfig(int8_t dir, uint32_t step_max_vel, uint32_t step_acc);
    void SetMode(StepperMode_t mode);

    /* 速度与位置指令接口 */
    // stop_step 为回零速度段的绝对脉冲边界，调用时复制。普通速度控制不设边界。
    void SetTargetVelocity(float target_velocity_f, const int64_t *stop_step = nullptr);
    void SetVelocityHard(float target_velocity_f);
    void SetTargetAngle(float target_angle_f);
    void SetTargetAngleWithVel(float target_angle_f, float target_velocity_f);
    void SetAngle(float angle_f);
    void StopImmediate(bool disable_driver = false);

    /* 中断安全状态查询 */
    int64_t AngleToStep(float angle) const;
    int64_t GetCurrentStep(void) const;
    int32_t GetCurrentStepVelocity(void) const;
    bool AtRest(void) const;

    /* 控制回路（定时器更新中断中调用） */
    void ControlLoop(void);

  private:
    volatile bool velocity_bounded = false;
    volatile int64_t velocity_stop_step = 0;
    volatile int32_t step_position_target_velocity = 0;
    volatile int8_t last_step_dir = 0; // 记录上一拍已输出脉冲的逻辑方向（+1/-1/0），防止零速误计步
    uint32_t acc_remainder = 0;        // 加速度整数除法余数累加器，消除低加速度/高频归零卡死
    bool tim_base_started = false;

    void SetPWM(uint32_t pwm_freq);
    void OutputStepVelocity(int32_t step_velocity);
    int32_t VelocityLoop(void);
    int32_t PositionLoop(void);
  };
} // namespace xstepper

#endif
