#ifndef __USB_CMD_PARSER_H
#define __USB_CMD_PARSER_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 协议常量定义 ===== */

#define FRAME_HEADER            0xAAU
#define FRAME_TAIL              0xFFU
#define USB_FRAME_MAX_DATA_LEN  59U

typedef enum {
    CMD_HOME                = 0x01, /* 回零：无负载 */
    CMD_MOVE_ABS            = 0x02, /* 绝对位移：10B <ffH (兼容) 或 12B <fff (浮点速度) */
    CMD_MOVE_REL            = 0x03, /* 相对位移：10B <ffH (兼容) 或 12B <fff (浮点速度) */
    CMD_LINE_INTERP         = 0x04, /* 直线插补：18B <ffffH (兼容) 或 20B <fffff (浮点速度) */
    CMD_ARC_INTERP          = 0x05, /* 圆弧插补：23B <fffffBH (兼容) 或 25B <fffffBf (浮点速度) */
    CMD_STOP                = 0x06, /* 紧急停止：无负载（清空队列立即停机） */
    CMD_QUERY_STATUS        = 0x07, /* 查询状态：0B 回复 0xF0；1B(0x01) 回复 0xF1 */
    /* 0x08 已退役，保持其余命令号不变。 */
    CMD_SET_SOFT_LIMIT      = 0x09, /* 电子围栏：16B <ffff 外框 或 34B <BffffBffff 外框+禁区 */
    CMD_SET_MOTION_CFG      = 0x0A, /* 在线运动参数：14B <fffbb (max_vel, acc, inter_step, x_dir, y_dir) */
    CMD_CLEAR_ERROR         = 0x0B, /* 故障复位清除：无负载 */
    CMD_QUERY_EXT_STATUS    = 0x0C, /* 查询扩展遥测：无负载，回复 0xF1 */
    CMD_QUERY_TASK          = 0x0E, /* <I request */
    CMD_SUBMIT_PATH         = 0x11, /* <IIIH session,request,task,speed + 1..5 records */

    CMD_STATUS_RESPONSE     = 0xF0, /* 兼容状态响应：10B <ffBB (x, y, status, error) */
    CMD_EXT_STATUS_RESPONSE = 0xF1, /* 扩展遥测响应：22B <ffffBBBBBB (x,y,vx,vy,st,err,lim,flg,qu,qc) */
    CMD_ACK_RESPONSE        = 0xF2, /* 指令回执响应：2B <BB (acked_cmd, err_code) */
    CMD_TASK_RESPONSE       = 0xF3  /* v2 27B 最近已受理的路径、平台和双轴快照 */
} UsbCommandType_t;

#define USB_RX_THREAD_FLAG_DATA (1UL << 0)

/* ===== 函数声明 ===== */

int usb_parse_command(const uint8_t *frame, uint16_t frame_len,
                      uint8_t *cmd, uint8_t **data, uint8_t *data_len);

/* Consume one verified frame or discard malformed input. Zero means wait
 * for more bytes. A non-null data pointer marks a verified command, even
 * when its payload length is zero. */
uint16_t usb_stream_step(const uint8_t *stream, uint16_t available,
                         uint8_t *cmd, uint8_t **data, uint8_t *data_len);

/* One USB RX task. Execute under the platform mutex, flush after release. */
void usb_handle_command(uint8_t cmd, uint8_t *data, uint8_t data_len);
void usb_flush_response(void);

/* Set once at startup before enabling the USB peripheral. */
void usb_set_boot_session(uint32_t session);
/* Link generation increments when CDC deinitializes. Boot session survives. */
uint32_t usb_link_generation(void);
void usb_notify_disconnect_from_isr(void);
uint8_t usb_consume_disconnect_flag(void);

#ifdef __cplusplus
}
#endif

#endif
