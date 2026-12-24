#include "xusb.h"
#include "path_request.h"
#include "main.h"
#include "my_config.h"
#include "usbd_cdc_if.h"
#include "cmsis_os2.h"
#include <cmath>

/* USB RX is the only response producer. Keep the previous accepted buffer
 * untouched until the endpoint accepts the next one, even on BUSY timeout. */
static_assert(USB_FRAME_MAX_DATA_LEN == 14U + xy_platform::kPathRecordBytes,
              "Path payload does not match J18 framing");
static uint8_t s_usb_tx_buf[2][USB_FRAME_MAX_DATA_LEN + 5U];
static uint8_t s_usb_tx_slot = 0U;
static uint16_t s_response_len = 0U;
static volatile uint32_t s_usb_generation = 0U;
static uint32_t s_handled_generation = 0U;
static uint32_t s_response_generation = 0U;
static uint32_t s_boot_session = 0U;
static uint32_t s_task_sequence = 0U;

void usb_set_boot_session(uint32_t session)
{
    if (s_boot_session == 0U) s_boot_session = session;
}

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

static inline uint32_t read_u32_le(const uint8_t *src)
{
    uint32_t val;
    memcpy(&val, src, 4U);
    return val;
}

static bool valid_bounds(float lo, float hi)
{
    return 0.0f <= lo && lo < hi && hi <= 200.0f;
}

static inline bool is_finite_f32(float v)
{
    return std::isfinite(v);
}

uint32_t usb_link_generation(void)
{
    return s_usb_generation;
}

void usb_notify_disconnect_from_isr(void)
{
    ++s_usb_generation;
}

uint8_t usb_consume_disconnect_flag(void)
{
    const uint32_t generation = usb_link_generation();
    if (s_handled_generation == generation) return 0U;
    s_handled_generation = generation;
    return 1U;
}

static void usb_prepare_response(uint8_t cmd, const uint8_t *data, uint8_t data_len)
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
    uint8_t *tx = s_usb_tx_buf[s_usb_tx_slot];
    tx[idx++] = FRAME_HEADER;
    tx[idx++] = cmd;
    tx[idx++] = data_len;
    if (data_len > 0U)
    {
        memcpy(&tx[idx], data, data_len);
        idx += data_len;
    }
    tx[idx++] = checksum;
    tx[idx++] = FRAME_TAIL;
    s_response_len = idx;
}

void usb_flush_response(void)
{
    const uint16_t idx = s_response_len;
    if (!idx) return;
    s_response_len = 0U;
    uint8_t *tx = s_usb_tx_buf[s_usb_tx_slot];
    /* 带短超时重试，避免 USB IN 端点忙时静默丢弃响应帧 */
    for (uint8_t retry = 0U; retry < 5U; ++retry)
    {
        if (s_response_generation != usb_link_generation()) break;
        uint8_t res = CDC_Transmit_FS(tx, idx);
        if (res == USBD_OK)
        {
            s_usb_tx_slot ^= 1U;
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
    usb_prepare_response(CMD_ACK_RESPONSE, payload, 2U);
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

    usb_prepare_response(CMD_EXT_STATUS_RESPONSE, payload, 22U);
}

/* Assemble an explicit wire layout. Task metadata and axis modes are sampled
 * under the same platform mutex that admitted the transaction. */
static void usb_send_task_status(uint8_t cmd, uint32_t request, xy_platform::PlatformError_t result)
{
    const xy_platform::PathStatus &task = g_xyPlatform.LastTask();
    const uint32_t sequence = ++s_task_sequence;
    uint8_t payload[27];
    payload[0] = 2U;
    payload[1] = cmd;
    memcpy(payload + 2, &request, 4U);
    memcpy(payload + 6, &s_boot_session, 4U);
    memcpy(payload + 10, &task.id, 4U);
    memcpy(payload + 14, &sequence, 4U);
    payload[18] = static_cast<uint8_t>(result);
    payload[19] = task.state;
    payload[20] = static_cast<uint8_t>(task.result);
    payload[21] = task.segment;
    payload[22] = task.total;
    payload[23] = static_cast<uint8_t>(g_xyPlatform.mode);
    g_xyPlatform.GetAxisModes(payload[24], payload[25]);
    payload[26] = g_xyPlatform.HomingStages();
    usb_prepare_response(CMD_TASK_RESPONSE, payload, sizeof(payload));
}

static void usb_task_request(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    using namespace xy_platform;
    const uint8_t offset = cmd == CMD_QUERY_TASK ? 0U : 4U;
    const uint32_t request = data && len >= offset + 4U ? read_u32_le(data + offset) : 0U;
    PlatformError_t result = ERR_INVALID_PARAM;
    if (request != 0U && s_boot_session != 0U)
    {
        if (cmd == CMD_QUERY_TASK)
            result = len == 4U ? ERR_NONE : ERR_INVALID_PARAM;
        else if (read_u32_le(data) == s_boot_session)
        {
            PathRequest path = {};
            if (s_handled_generation != usb_link_generation())
                result = ERR_USB_DISCONNECT;
            else if (DecodePath(data + 8U, len - 8U, path))
                result = g_xyPlatform.SubmitPath(path);
        }
    }
    usb_send_task_status(cmd, request, result);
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

uint16_t usb_stream_step(const uint8_t *stream, uint16_t available,
                         uint8_t *cmd, uint8_t **data, uint8_t *data_len)
{
    *data = nullptr;
    if (available < 5U)
    {
        return 0U;
    }
    if (stream[0] != FRAME_HEADER)
    {
        return 1U;
    }
    const uint16_t length = stream[2] + 5U;
    if (available >= length && usb_parse_command(stream, length, cmd, data, data_len))
    {
        return length;
    }

    *data = nullptr;
    // Short foreign packets can contain a complete HOME in their tail or
    // advertise a false length that stalls a following STOP. Discard a whole
    // such packet only when the length cannot belong to a J18 motion frame.
    // Never truncate a legitimate, partially received single-command frame.
    const uint8_t op = stream[1], len = stream[2];
    if ((op == CMD_HOME && len != 0U) ||
        ((op == CMD_MOVE_ABS || op == CMD_MOVE_REL) && len != 10U && len != 12U) ||
        (op == CMD_LINE_INTERP && len != 18U && len != 20U))
    {
        if (available < 8U) return 0U;
        if (stream[7] == FRAME_TAIL &&
            (op ^ len ^ stream[3] ^ stream[4] ^ stream[5]) == stream[6])
            return 8U;
    }
    // Do not inspect the interior of a potentially valid path while waiting
    // for the rest of the declared frame. A shorter prefix can have a valid
    // checksum and trailer of its own when a float begins with 0xFF.
    if (op == CMD_SUBMIT_PATH && available < length)
    {
        switch (len)
        {
            case 23: case 32: case 41: case 50: case 59:  // 9-byte point/line records
            case 36: case 45: case 54: case 58:           // one or two arcs
                return 0U;
            default:
                break;
        }
    }

    // Old 08 data can contain a complete nested motion command. With a
    // matching checksum and broken/missing trailer, skip just the envelope
    // and keep the header of a real STOP immediately following it.
    if (op == 0x08 && len == 8U && available >= length &&
        usb_cmd_calc_checksum(op, len, stream + 3U) == stream[length - 2U])
    {
        if (stream[length - 1U] != FRAME_HEADER) return length;
        if (available == length) return 0U;
        return stream[length] == FRAME_HEADER ? length : length - 1U;
    }

    // A damaged transaction can contain a complete HOME (AA 01 00 01 FF).
    // Discard its entire envelope even if its opcode or size was corrupted.
    struct Layout { uint8_t cmd, len; };
    static const Layout layouts[] = {
        {0x08, 8U}, {0x0D, 5U}, {CMD_QUERY_TASK, 4U}, {0x0F, 9U}, {0x10, 17U}
    };
    for (const Layout &layout : layouts)
    {
        if (op != layout.cmd && len != layout.len) continue;
        const uint16_t bytes = layout.len + 5U;
        if (available < bytes) return 0U;
        if (stream[bytes - 1U] == FRAME_TAIL &&
            ((op == layout.cmd && len == layout.len) ||
             usb_cmd_calc_checksum(layout.cmd, layout.len, stream + 3) == stream[bytes - 2U]))
            return bytes;
    }

    // Each legal payload has 14 header bytes and a sequence of 9/22-byte records.
    // Never search for embedded commands in a failed path, including at a split.
    if (op == CMD_SUBMIT_PATH)
    {
        uint16_t cursor = 3U + 14U;
        while (cursor + 2U <= USB_FRAME_MAX_DATA_LEN + 5U)
        {
            if (cursor >= available) return 0U;
            const uint8_t record = stream[cursor];
            // Count 02 even in an illegal position so a rejected frame cannot
            // expose nested commands during resynchronization. DecodePath checks order.
            if (record != CMD_MOVE_ABS && record != CMD_LINE_INTERP && record != CMD_ARC_INTERP) break;
            cursor += record == CMD_ARC_INTERP ? 22U : 9U;
            if (cursor + 2U > USB_FRAME_MAX_DATA_LEN + 5U) break;
            if (cursor + 2U > available) return 0U;
            const uint8_t bytes = static_cast<uint8_t>(cursor - 3U);
            if (stream[cursor + 1U] == FRAME_TAIL &&
                usb_cmd_calc_checksum(CMD_SUBMIT_PATH, bytes, stream + 3) == stream[cursor])
                return cursor + 2U;
            if (bytes == len)
            {
                if (stream[cursor + 1U] == FRAME_HEADER) return cursor + 1U;
                if (stream[cursor] != CMD_MOVE_ABS && stream[cursor] != CMD_LINE_INTERP &&
                    stream[cursor] != CMD_ARC_INTERP)
                    return cursor + 2U;
            }
        }
    }
    if (len <= USB_FRAME_MAX_DATA_LEN && available >= length)
    {
        if (op == CMD_SUBMIT_PATH) return stream[length - 1U] == FRAME_HEADER ? length - 1U : length;
        if (len >= 23U && stream[length - 1U] == FRAME_TAIL) return length;
    }
    // Preserve byte-wise resynchronization for truncated frames and noise.
    return (stream[2] > USB_FRAME_MAX_DATA_LEN || available >= length) ? 1U : 0U;
}

void usb_handle_command(uint8_t cmd, uint8_t *data, uint8_t data_len)
{
    s_response_len = 0U;
    s_response_generation = usb_link_generation();
    if (cmd == CMD_QUERY_TASK || cmd == CMD_SUBMIT_PATH)
    {
        usb_task_request(cmd, data, data_len);
        return;
    }
    // Reject retired commands before access to live platform or link state.
    if (cmd == 0x08 || cmd == 0x0D || cmd == 0x0F || cmd == 0x10)
    {
        usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
        return;
    }

    // Reject unexpected payloads before any platform method is called.
    if (((cmd == CMD_HOME || cmd == CMD_STOP || cmd == CMD_CLEAR_ERROR ||
          cmd == CMD_QUERY_EXT_STATUS) && data_len != 0U) ||
        (data_len != 0U && data == nullptr))
    {
        usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
        return;
    }

    HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);

    // STOP and telemetry must remain accessible, including during a USB reset.
    if (cmd != CMD_STOP && cmd != CMD_QUERY_STATUS && cmd != CMD_QUERY_EXT_STATUS)
    {
        if (s_handled_generation != usb_link_generation() || !s_boot_session)
        {
            usb_send_ack(cmd, xy_platform::ERR_USB_DISCONNECT);
            return;
        }
        if ((cmd == CMD_SET_MOTION_CFG || cmd == CMD_SET_SOFT_LIMIT) && !g_xyPlatform.CanConfigure())
        {
            usb_send_ack(cmd, xy_platform::ERR_BUSY_FAULT);
            return;
        }
    }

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
                if (data[20] > 1U || !is_finite_f32(xc) || !is_finite_f32(yc) || !is_finite_f32(radius) ||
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
            if (data_len == 1U && data[0] == 0x01U)
            {
                usb_send_ext_status();
            }
            else if (data_len == 0U)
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
                usb_prepare_response(CMD_STATUS_RESPONSE, response, 10U);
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
            }
            else if (data_len == 34U)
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
            }
            else
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                break;
            }
            if ((data_len == 34U && (data[0] > 1U || data[17] > 1U)) ||
                !valid_bounds(cfg.min_x, cfg.max_x) || !valid_bounds(cfg.min_y, cfg.max_y) ||
                (cfg.keepout_enabled &&
                 (!valid_bounds(cfg.kx0, cfg.kx1) || !valid_bounds(cfg.ky0, cfg.ky1))))
            {
                usb_send_ack(cmd, xy_platform::ERR_INVALID_PARAM);
                break;
            }
            g_xyPlatform.SetSoftLimits(cfg);
            usb_send_ack(cmd, xy_platform::ERR_NONE);
            break;
        }

        case CMD_SET_MOTION_CFG:
        {
            if (data_len == 14U)
            {
                float max_vel = read_f32_le(&data[0]);
                float acc = read_f32_le(&data[4]);
                float inter_step = read_f32_le(&data[8]);
                int8_t x_dir = (int8_t)data[12];
                int8_t y_dir = (int8_t)data[13];
                if (!(max_vel >= 1.0f && max_vel <= 100.0f && acc >= 10.0f && acc <= 5000.0f &&
                      inter_step >= 0.02f && inter_step <= 2.0f) ||
                    (x_dir != -1 && x_dir != 1) || (y_dir != -1 && y_dir != 1))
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
