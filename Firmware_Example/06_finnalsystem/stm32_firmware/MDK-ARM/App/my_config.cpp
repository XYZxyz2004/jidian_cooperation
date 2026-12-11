/**
 ******************************************************************************
 * @file           : my_config.cpp
 * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
 * @brief          : 硬件对象实例化（对齐 1ms PID 控制周期与 4mm 导程双轴模组）
 ******************************************************************************
 */

#include "my_config.h"
#include "XYplatform.h"
#include "main.h"
#include "tim.h"
#include "xLinearModule.h"
#include "xkey.h"

xkey::Key g_key[4] = {
    xkey::Key(KEY1_GPIO_Port, KEY1_Pin, GPIO_PIN_RESET),
    xkey::Key(KEY2_GPIO_Port, KEY2_Pin, GPIO_PIN_RESET),
    xkey::Key(KEY3_GPIO_Port, KEY3_Pin, GPIO_PIN_RESET),
    xkey::Key(KEY4_GPIO_Port, KEY4_Pin, GPIO_PIN_RESET),
};

x_linear_module::LinearModule g_linearModule[2] = {
    x_linear_module::LinearModule(
        &htim8, TIM_CHANNEL_4, (uint32_t)STIM_FREQ, 1.8f, 32.0f,
        DIR_M1_GPIO_Port, DIR_M1_Pin, nENBL_M1_GPIO_Port, nENBL_M1_Pin,
        SW1_GPIO_Port, SW1_Pin, SW2_GPIO_Port, SW2_Pin, 4.0f),
    x_linear_module::LinearModule(
        &htim3, TIM_CHANNEL_1, (uint32_t)STIM_FREQ, 1.8f, 32.0f,
        DIR_M2_GPIO_Port, DIR_M2_Pin, nENBL_M2_GPIO_Port, nENBL_M2_Pin,
        SW3_GPIO_Port, SW3_Pin, SW4_GPIO_Port, SW4_Pin, 4.0f),
};

/* PID 采样周期对齐 StartDebugTask 的 1ms 节拍（0.001f） */
xy_platform::XYplatform g_xyPlatform(
    &g_linearModule[0], &g_linearModule[1],
    0.1f, 60.0f, 4.0f, 0.0f, 0.0f, 0.001f);
