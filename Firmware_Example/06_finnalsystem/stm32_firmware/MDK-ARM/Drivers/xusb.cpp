#include "xusb.h"
#include "main.h"
#include "my_config.h"
#include "usbd_cdc_if.h"
#include "cmsis_os2.h"
#include <cmath>

/* 静态发送缓冲区：彻底修复原局部栈变量传入异步 CDC_Transmit_FS 导致数据损坏的 P0 缺陷 */
static uint8_t s_usb_tx_buf[64];
static volatile uint8_t s_usb_disconnect_pending = 0U;

static inline uint8_t usb_cmd_calc_checksum(uint8_t cmd, uint8_t data_len, const uint8_t *data)
{
    uint8_t checksum = (uint8_t)(cmd ^ data_len);
    for (uint8_t i = 0U; i < data_len; ++i)
    {
        checksum ^= data[i];
    }
    return checksum;
}

static inline float read_f32_le(const uint8_t *src)
{
    float val = 0.0f;
    memcpy(&val, src, 4U);
    return val;
}

static inline uint16_t read_u16_le(const uint8_t *src)
{
    uint16_t val = 0U;
    memcpy(&val, src, 2U);
    return val;
}

static inline bool is_finite_f32(float v)
{
    return std::isfinite(v);
}

void usb_notify_disconnect_from_isr(void)
{
    s_usb_disconnect_pending = 1U;
}

uint8_t usb_consume_disconnect_flag(void)
{
    uint8_t flag = s_usb_disconnect_pending;
    if (flag != 0U)
    {
        s_usb_disconnect_pending = 0U;
    }
    return flag;
}

void usb_send_response(uint8_t cmd, const uint8_t *data, uint8_t data_len)
{
    if (data_len > USB_FRAME_MAX_DATA_LEN)
    {
        return;
    }
    if ((data_len > 0U) && (data == nullptr))
    {
        return;
    }

    uint8_t checksum = usb_cmd_calc_checksum(cmd, data_len, data);
    uint16_t idx = 0U;
    s_usb_tx_buf[idx++] = FRAME_HEADER;
    s_usb_tx_buf[idx++] = cmd;
    s_usb_tx_buf[idx++] = data_len;
    if (data_len > 0U)
    {
        memcpy(&s_usb_tx_buf[idx], data, data_len);
        idx += data_len;
    }
    s_usb_tx_buf[idx++] = checksum;
    s_usb_tx_buf[idx++] = FRAME_TAIL;

    /* 带短超时重试，避免 USB IN 端点忙时静默丢弃响应帧 */
    for (uint8_t retry = 0U; retry < 5U; ++retry)
    {
        uint8_t res = CDC_Transmit_FS(s_usb_tx_buf, idx);
        if (res == USBD_OK)
        {
            break;
        }
        if (res != USBD_BUSY)
        {
            break;
        }
        osDelay(1U);
    }
}

static void usb_send_ack(uint8_t acked_cmd, xy_platform::PlatformError_t err)
{
    uint8_t payload[2];
    payload[0] = acked_cmd;
    payload[1] = (uint8_t)err;
    usb_send_response(CMD_ACK_RESPONSE, payload, 2U);
}

static void usb_send_ext_status(void)
{
    xy_platform::ExtendedStatus_t st;
    g_xyPlatform.GetExtendedStatus(&st);

    uint8_t payload[22];
    memcpy(&payload[0], &st.x, 4U);
    memcpy(&payload[4], &st.y, 4U);
    memcpy(&payload[8], &st.vx, 4U);
    memcpy(&payload[12], &st.vy, 4U);
    payload[16] = st.status;
    payload[17] = st.error;
    payload[18] = st.limit_mask;
    payload[19] = st.flags;
    payload[20] = st.queue_used;
    payload[21] = st.queue_cap;

    usb_send_response(CMD_EXT_STATUS_RESPONSE, payload, 22U);
}

int usb_parse_command(const uint8_t *frame, uint16_t frame_len,
                      uint8_t *cmd, uint8_t **data, uint8_t *data_len)
{
    if ((frame == nullptr) || (cmd == nullptr) || (data == nullptr) || (data_len == nullptr))
    {
        return 0;
    }
    if (frame_len < 5U)
    {
        return 0;
    }
    if ((frame[0] != FRAME_HEADER) || (frame[frame_len - 1U] != FRAME_TAIL))
    {
        return 0;
    }

    *cmd = frame[1];
    *data_len = frame[2];
    if ((*data_len > USB_FRAME_MAX_DATA_LEN) || (frame_len != (uint16_t)(*data_len) + 5U))
    {
        return 0;
    }
    *data = (uint8_t *)&frame[3];

    uint8_t expected_checksum = usb_cmd_calc_checksum(*cmd, *data_len, *data);
    uint8_t actual_checksum = frame[3U + *data_len];
    if (expected_checksum != actual_checksum)
    {
        return 0;
    }

    return 1;
}

void usb_handle_command(uint8_t cmd, uint8_t *data, uint8_t data_len)
{
    HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);

    switch (cmd)
    {
        case CMD_HOME:
        {
            xy_platform::PlatformError_t err = g_xyPlatform.FindHome();
            usb_send_ack(cmd, err);
            break;
        }

        case CMD_MOVE_ABS:
        {
            if (data_len == 10U || data_len == 12U)
            {
                float x = read_f32_le(&data[0]);
                float y = read_f32_le(&data[4]);
                float speed = (data_len == 12U) ? read_f32_le(&data[8]) : (float)read_u16_le(&data[8]);
                if (!is_finite_f32(x) || !is_finite_f32(y) || !is_finite_f32(speed))
                {
                    usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                    break;
                }
                xy_platform::PlatformError_t err = g_xyPlatform.SubmitOrExecuteMoveAbs(x, y, speed);
                usb_send_ack(cmd, err);
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            }
            break;
        }

        case CMD_MOVE_REL:
        {
            if (data_len == 10U || data_len == 12U)
            {
                float dx = read_f32_le(&data[0]);
                float dy = read_f32_le(&data[4]);
                float speed = (data_len == 12U) ? read_f32_le(&data[8]) : (float)read_u16_le(&data[8]);
                if (!is_finite_f32(dx) || !is_finite_f32(dy) || !is_finite_f32(speed))
                {
                    usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                    break;
                }
                xy_platform::PlatformError_t err = g_xyPlatform.SubmitOrExecuteMoveRel(dx, dy, speed);
                usb_send_ack(cmd, err);
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            }
            break;
        }

        case CMD_LINE_INTERP:
        {
            if (data_len == 18U || data_len == 20U)
            {
                float x1 = read_f32_le(&data[0]);
                float y1 = read_f32_le(&data[4]);
                float x2 = read_f32_le(&data[8]);
                float y2 = read_f32_le(&data[12]);
                float speed = (data_len == 20U) ? read_f32_le(&data[16]) : (float)read_u16_le(&data[16]);
                if (!is_finite_f32(x1) || !is_finite_f32(y1) || !is_finite_f32(x2) || !is_finite_f32(y2) || !is_finite_f32(speed))
                {
                    usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                    break;
                }
                xy_platform::PlatformError_t err = g_xyPlatform.SubmitOrExecuteLine(x1, y1, x2, y2, speed);
                usb_send_ack(cmd, err);
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            }
            break;
        }

        case CMD_ARC_INTERP:
        {
            if (data_len == 23U || data_len == 25U)
            {
                float xc = read_f32_le(&data[0]);
                float yc = read_f32_le(&data[4]);
                float radius = read_f32_le(&data[8]);
                float a0 = read_f32_le(&data[12]);
                float a1 = read_f32_le(&data[16]);
                bool cw = (data[20] != 0U);
                float speed = (data_len == 25U) ? read_f32_le(&data[21]) : (float)read_u16_le(&data[21]);
                if (!is_finite_f32(xc) || !is_finite_f32(yc) || !is_finite_f32(radius) ||
                    !is_finite_f32(a0) || !is_finite_f32(a1) || !is_finite_f32(speed))
                {
                    usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                    break;
                }
                xy_platform::PlatformError_t err = g_xyPlatform.SubmitOrExecuteArc(xc, yc, radius, a0, a1, cw, speed);
                usb_send_ack(cmd, err);
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            }
            break;
        }

        case CMD_STOP:
        {
            g_xyPlatform.Stop();
            usb_send_ack(cmd, xy_platform::ERR_NONE);
            break;
        }

        case CMD_QUERY_STATUS:
        {
            if (data_len >= 1U && data[0] == 0x01U)
            {
                usb_send_ext_status();
            }
            else
            {
                float curr_x = 0.0f;
                float curr_y = 0.0f;
                uint8_t status = 0U;
                uint8_t err_code = 0U;
                g_xyPlatform.GetStatus(&curr_x, &curr_y, &status, &err_code);

                uint8_t response[10];
                memcpy(&response[0], &curr_x, 4U);
                memcpy(&response[4], &curr_y, 4U);
                response[8] = status;
                response[9] = err_code;
                usb_send_response(CMD_STATUS_RESPONSE, response, 10U);
            }
            break;
        }

        case CMD_SET_VELOCITY:
        {
            if (data_len >= 8U)
            {
                float vx = read_f32_le(&data[0]);
                float vy = read_f32_le(&data[4]);
                if (!is_finite_f32(vx) || !is_finite_f32(vy))
                {
                    usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                    break;
                }
                xy_platform::PlatformError_t err = g_xyPlatform.SetVelocity(vx, vy, HAL_GetTick());
                /* 高频 30Hz 速度流仅在发生故障拦截时返回 ACK 告警，节省 USB 带宽 */
                if (err != xy_platform::ERR_NONE && err != xy_platform::ERR_SOFT_LIMIT)
                {
                    usb_send_ack(cmd, err);
                }
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            }
            break;
        }

        case CMD_SET_SOFT_LIMIT:
        {
            xy_platform::SoftLimitConfig_t cfg = g_xyPlatform.soft_limit;
            if (data_len == 16U)
            {
                cfg.outer_enabled = true;
                cfg.min_x = read_f32_le(&data[0]);
                cfg.max_x = read_f32_le(&data[4]);
                cfg.min_y = read_f32_le(&data[8]);
                cfg.max_y = read_f32_le(&data[12]);
                g_xyPlatform.SetSoftLimits(cfg);
                usb_send_ack(cmd, xy_platform::ERR_NONE);
            }
            else if (data_len >= 34U)
            {
                cfg.outer_enabled = (data[0] != 0U);
                cfg.min_x = read_f32_le(&data[1]);
                cfg.max_x = read_f32_le(&data[5]);
                cfg.min_y = read_f32_le(&data[9]);
                cfg.max_y = read_f32_le(&data[13]);
                cfg.keepout_enabled = (data[17] != 0U);
                cfg.kx0 = read_f32_le(&data[18]);
                cfg.ky0 = read_f32_le(&data[22]);
                cfg.kx1 = read_f32_le(&data[26]);
                cfg.ky1 = read_f32_le(&data[30]);
                g_xyPlatform.SetSoftLimits(cfg);
                usb_send_ack(cmd, xy_platform::ERR_NONE);
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            }
            break;
        }

        case CMD_SET_MOTION_CFG:
        {
            if (data_len >= 14U)
            {
                float max_vel = read_f32_le(&data[0]);
                float acc = read_f32_le(&data[4]);
                float inter_step = read_f32_le(&data[8]);
                int8_t x_dir = (int8_t)data[12];
                int8_t y_dir = (int8_t)data[13];
                if (!is_finite_f32(max_vel) || !is_finite_f32(acc) || !is_finite_f32(inter_step))
                {
                    usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                    break;
                }
                g_xyPlatform.MotionConfig(x_dir, y_dir, max_vel, acc);
                g_xyPlatform.SetInterpolationStep(inter_step);
                usb_send_ack(cmd, xy_platform::ERR_NONE);
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            }
            break;
        }

        case CMD_CLEAR_ERROR:
        {
            xy_platform::PlatformError_t err = g_xyPlatform.ClearError();
            usb_send_ack(cmd, err);
            break;
        }

        case CMD_QUERY_EXT_STATUS:
        {
            usb_send_ext_status();
            break;
        }

        default:
            usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
            break;
    }
}
