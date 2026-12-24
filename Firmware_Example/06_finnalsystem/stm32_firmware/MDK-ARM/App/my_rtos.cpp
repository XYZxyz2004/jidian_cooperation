/**
  ******************************************************************************
  * @file           : my_rtos.cpp
  * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
  * @brief          : FreeRTOS 任务调度、互斥保护、USB 帧解析与断线停机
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

/* STM32F407 的 RNG 与 J18 共用 PLLQ 的 48 MHz 时钟。只在启动时运行，
 * 避免用每次复位都可能相同的 tick 或芯片序列号表示启动会话。 */
static uint32_t BootSession()
{
  __HAL_RCC_RNG_CLK_ENABLE();
  uint32_t session = 0U;
  for (unsigned attempt = 0; attempt < 3U && session == 0U; ++attempt)
  {
    __HAL_RCC_RNG_FORCE_RESET();
    __HAL_RCC_RNG_RELEASE_RESET();
    RNG->CR = RNG_CR_RNGEN;
    const uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < 10U)
    {
      const uint32_t status = RNG->SR;
      if (status & (RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS)) break;
      if (status & RNG_SR_DRDY)
      {
        session = RNG->DR;
        break;
      }
    }
    RNG->CR = 0U;
  }
  __HAL_RCC_RNG_CLK_DISABLE();
  return session;
}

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
  if (s_platformMutex == NULL)
  {
    Error_Handler();
    return;
  }

  /* 解除原 10mm/s 限速，对齐上位机 60mm/s 运动规划；X/Y 物理正方向取 -1 以匹配实机下限位回零方向 */
  g_xyPlatform.MotionConfig(-1, -1, 60.0f, 500.0f);
  g_xyPlatform.x->SetMode(x_linear_module::MODULE_MODE_IDLE);
  g_xyPlatform.y->SetMode(x_linear_module::MODULE_MODE_IDLE);

  /* 先建立启动会话并确保双轴停止，再开放 USB。 */
  const uint32_t session = BootSession();
  if (session == 0U)
  {
    Error_Handler();
    return;
  }
  usb_set_boot_session(session);
  MX_USB_DEVICE_Init();
  osThreadResume(debugTaskHandle);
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
    if (s_platformMutex == NULL || osMutexAcquire(s_platformMutex, osWaitForever) != osOK)
    {
      osDelay(1);
      continue;
    }

    /* USB 拔线/去初始化安全急停兜底 */
    if (usb_consume_disconnect_flag() != 0U)
    {
      g_xyPlatform.HandleUsbDisconnect();
    }

    /* 1ms 周期运动控制、限位消抖、两段回零、路径停滞保护与轨迹队列推进 */
    s_limitExtiLatch = 0U;
    g_xyPlatform.ControlLoop(HAL_GetTick());

    (void)osMutexRelease(s_platformMutex);

    osDelay(1);
  }
}

/* CubeMX emits an extern for this entry point. No key input is sampled. */
void StartKeyScanTask(void *argument)
{
  (void)argument;
  osThreadExit();
}

void StartUsbRxTask(void *argument)
{
  (void)argument;

  uint8_t cmd = 0U;
  uint8_t *data = nullptr;
  uint8_t data_len = 0U;
  /* 只有一个 USB RX 任务。接收缓冲区放入 BSS，给路径预检调用链留出栈空间。 */
  static uint8_t packet_buf[64];
  uint32_t packet_len = 0U;
  static uint8_t stream_buf[512];
  uint16_t stream_len = 0U;
  uint32_t packet_generation = 0U, stream_generation = 0U;

  for (;;)
  {
    (void)osThreadFlagsWait(USB_RX_THREAD_FLAG_DATA, osFlagsWaitAny, osWaitForever);

    while (USB_CDC_RxPop(packet_buf, sizeof(packet_buf), &packet_len, &packet_generation))
    {
      /* 不拼接两次连接的半帧，也不消费断开前已排队的旧控制请求。 */
      if (packet_generation != usb_link_generation()) continue;
      if (stream_generation != packet_generation)
      {
        stream_generation = packet_generation;
        stream_len = 0U;
      }
      if ((stream_len + packet_len) > sizeof(stream_buf))
      {
        stream_len = 0U;
      }

      memcpy(&stream_buf[stream_len], packet_buf, packet_len);
      stream_len += (uint16_t)packet_len;

      uint16_t parse_pos = 0U;
      while (parse_pos < stream_len)
      {
        const uint16_t consumed = usb_stream_step(&stream_buf[parse_pos], stream_len - parse_pos,
                                                  &cmd, &data, &data_len);
        if (consumed == 0U)
        {
          break;
        }
        parse_pos += consumed;
        if (data == nullptr)
        {
          continue;
        }

        /* 与 1ms 控制任务互斥。CDC 发送重试必须放到锁外。 */
        if (s_platformMutex != NULL && osMutexAcquire(s_platformMutex, osWaitForever) == osOK)
        {
          if (usb_consume_disconnect_flag()) g_xyPlatform.HandleUsbDisconnect();
          if (stream_generation != usb_link_generation())
          {
            (void)osMutexRelease(s_platformMutex);
            parse_pos = stream_len;
            break;
          }
          usb_handle_command(cmd, data, data_len);
          (void)osMutexRelease(s_platformMutex);
          usb_flush_response();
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
