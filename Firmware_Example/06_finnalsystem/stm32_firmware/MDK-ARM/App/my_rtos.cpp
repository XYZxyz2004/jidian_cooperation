/**
  ******************************************************************************
  * @file           : my_rtos.cpp
  * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
  * @brief          : FreeRTOS 任务调度、互斥保护、USB 帧解析与本地按键安全兜底
  ******************************************************************************
  */

/* ------------------------------ Includes ------------------------------ */

#include "my_rtos.h"
#include "my_config.h"
#include "xusb.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

/* ------------------------------ Variables ------------------------------ */

static osMutexId_t s_platformMutex = NULL;
static volatile uint8_t s_limitExtiLatch = 0U;

/* ------------------------------ Prototypes ------------------------------ */

#ifdef __cplusplus
extern "C" {
#endif

void My_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

void StartDefaultTask(void *argument);
void StartDebugTask(void *argument);
void StartKeyScanTask(void *argument);
void StartUsbRxTask(void *argument);

#ifdef __cplusplus
}
#endif

/* ------------------------------ Interrupts ------------------------------ */

void My_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == g_xyPlatform.x->stepper.p_htim->Instance)
  {
    g_xyPlatform.x->ControlLoop();
  }
  else if (htim->Instance == g_xyPlatform.y->stepper.p_htim->Instance)
  {
    g_xyPlatform.y->ControlLoop();
  }
}

/**
  * @brief  外部中断回调：仅置位边沿锁存标志（绝不在 ISR 中调用 osDelay 或修改共享状态）
  *         实际 5ms 消抖保护与两段回零状态机在 1ms 周期的 g_xyPlatform.ControlLoop() 中无竞态执行。
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == g_xyPlatform.x->limit_switch1_pin)
  {
    s_limitExtiLatch |= (1U << 0);
  }
  else if (GPIO_Pin == g_xyPlatform.x->limit_switch2_pin)
  {
    s_limitExtiLatch |= (1U << 1);
  }
  else if (GPIO_Pin == g_xyPlatform.y->limit_switch1_pin)
  {
    s_limitExtiLatch |= (1U << 2);
  }
  else if (GPIO_Pin == g_xyPlatform.y->limit_switch2_pin)
  {
    s_limitExtiLatch |= (1U << 3);
  }
}

/* ------------------------------ Tasks ------------------------------ */

void StartDefaultTask(void *argument)
{
  (void)argument;

  const osMutexAttr_t mutex_attr = {
    "platformMutex",
    osMutexRecursive | osMutexPrioInherit,
    NULL,
    0U
  };
  s_platformMutex = osMutexNew(&mutex_attr);

  MX_USB_DEVICE_Init();

  /* 解除原 10mm/s 限速，对齐上位机 60mm/s 运动规划；X/Y 物理正方向取 -1 以匹配实机下限位回零方向 */
  g_xyPlatform.MotionConfig(-1, -1, 60.0f, 500.0f);
  g_xyPlatform.x->SetMode(x_linear_module::MODULE_MODE_IDLE);
  g_xyPlatform.y->SetMode(x_linear_module::MODULE_MODE_IDLE);

  osThreadResume(debugTaskHandle);
  osThreadResume(keyScanTaskHandle);
  osThreadSuspend(defaultTaskHandle);

  for (;;)
  {
    osDelay(100);
  }
}

void StartDebugTask(void *argument)
{
  (void)argument;

  for (;;)
  {
    if (s_platformMutex != NULL)
    {
      (void)osMutexAcquire(s_platformMutex, osWaitForever);
    }

    /* USB 拔线/去初始化安全急停兜底 */
    if (usb_consume_disconnect_flag() != 0U)
    {
      g_xyPlatform.HandleUsbDisconnect();
    }

    /* 恢复板载实体按键本地安全控制：KEY1=回零, KEY2=清故障, KEY4=本地急停 */
    if (g_key[3].released())
    {
      g_xyPlatform.Stop();
    }
    else if (g_key[0].released())
    {
      (void)g_xyPlatform.FindHome();
    }
    else if (g_key[1].released())
    {
      (void)g_xyPlatform.ClearError();
    }

    /* 1ms 周期运动控制、限位消抖、两段回零、速度看门狗与轨迹队列推进 */
    s_limitExtiLatch = 0U;
    g_xyPlatform.ControlLoop(HAL_GetTick());

    if (s_platformMutex != NULL)
    {
      (void)osMutexRelease(s_platformMutex);
    }

    osDelay(1);
  }
}

void StartKeyScanTask(void *argument)
{
  (void)argument;

  for (;;)
  {
    for (uint8_t i = 0U; i < 4U; ++i)
    {
      g_key[i].update();
    }
    osDelay(50);
  }
}

void StartUsbRxTask(void *argument)
{
  (void)argument;

  uint8_t cmd = 0U;
  uint8_t *data = nullptr;
  uint8_t data_len = 0U;
  uint8_t packet_buf[64];
  uint32_t packet_len = 0U;
  uint8_t stream_buf[512];
  uint16_t stream_len = 0U;

  for (;;)
  {
    (void)osThreadFlagsWait(USB_RX_THREAD_FLAG_DATA, osFlagsWaitAny, osWaitForever);

    while (USB_CDC_RxPop(packet_buf, sizeof(packet_buf), &packet_len))
    {
      if ((stream_len + packet_len) > sizeof(stream_buf))
      {
        stream_len = 0U;
      }

      memcpy(&stream_buf[stream_len], packet_buf, packet_len);
      stream_len += (uint16_t)packet_len;

      uint16_t parse_pos = 0U;
      while ((stream_len >= parse_pos) && ((uint16_t)(stream_len - parse_pos) >= 5U))
      {
        if (stream_buf[parse_pos] != FRAME_HEADER)
        {
          parse_pos++;
          continue;
        }

        /* 限制最大合法数据长度，防止噪声 0xAA + 超大 LEN 阻塞解析流 */
        uint8_t raw_len = stream_buf[parse_pos + 2U];
        if (raw_len > USB_FRAME_MAX_DATA_LEN)
        {
          parse_pos++;
          continue;
        }

        uint16_t frame_len = (uint16_t)raw_len + 5U;
        if ((stream_len - parse_pos) < frame_len)
        {
          break;
        }

        if (stream_buf[parse_pos + frame_len - 1U] == FRAME_TAIL)
        {
          if (usb_parse_command(&stream_buf[parse_pos], frame_len, &cmd, &data, &data_len))
          {
            if (s_platformMutex != NULL)
            {
              (void)osMutexAcquire(s_platformMutex, osWaitForever);
            }
            usb_handle_command(cmd, data, data_len);
            if (s_platformMutex != NULL)
            {
              (void)osMutexRelease(s_platformMutex);
            }
            parse_pos += frame_len;
          }
          else
          {
            /* 校验和失败时仅滑动 1 字节重同步，防止跳过内嵌有效帧 */
            parse_pos++;
          }
        }
        else
        {
          parse_pos++;
        }
      }

      if (parse_pos > 0U)
      {
        uint16_t remain = (uint16_t)(stream_len - parse_pos);
        if (remain > 0U)
        {
          memmove(stream_buf, &stream_buf[parse_pos], remain);
        }
        stream_len = remain;
      }
    }
  }
}
