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
#define USB_FRAME_MAX_DATA_LEN  48U

typedef enum {
    CMD_HOME                = 0x01, /* 回零：无负载 */
    CMD_MOVE_ABS            = 0x02, /* 绝对位移：10B <ffH (兼容) 或 12B <fff (浮点速度) */
    CMD_MOVE_REL            = 0x03, /* 相对位移：10B <ffH (兼容) 或 12B <fff (浮点速度) */
    CMD_LINE_INTERP         = 0x04, /* 直线插补：18B <ffffH (兼容) 或 20B <fffff (浮点速度) */
    CMD_ARC_INTERP          = 0x05, /* 圆弧插补：23B <fffffBH (兼容) 或 25B <fffffBf (浮点速度) */
    CMD_STOP                = 0x06, /* 紧急停止：无负载（清空队列立即停机） */
    CMD_QUERY_STATUS        = 0x07, /* 查询状态：0B 回复 0xF0；1B(0x01) 回复 0xF1 */
    CMD_SET_VELOCITY        = 0x08, /* 连续二维速度矢量：8B <ff (vx, vy)，带 250ms 看门狗 */
    CMD_SET_SOFT_LIMIT      = 0x09, /* 电子围栏：16B <ffff 外框 或 34B <BffffBffff 外框+禁区 */
    CMD_SET_MOTION_CFG      = 0x0A, /* 在线运动参数：14B <fffbb (max_vel, acc, inter_step, x_dir, y_dir) */
    CMD_CLEAR_ERROR         = 0x0B, /* 故障复位清除：无负载 */
    CMD_QUERY_EXT_STATUS    = 0x0C, /* 查询扩展遥测：无负载，回复 0xF1 */

    CMD_STATUS_RESPONSE     = 0xF0, /* 兼容状态响应：10B <ffBB (x, y, status, error) */
    CMD_EXT_STATUS_RESPONSE = 0xF1, /* 扩展遥测响应：22B <ffffBBBBBB (x,y,vx,vy,st,err,lim,flg,qu,qc) */
    CMD_ACK_RESPONSE        = 0xF2  /* 指令回执响应：2B <BB (acked_cmd, err_code) */
} UsbCommandType_t;

#define USB_RX_THREAD_FLAG_DATA (1UL << 0)

/* ===== 函数声明 ===== */
void usb_send_response(uint8_t cmd, const uint8_t *data, uint8_t data_len);

int usb_parse_command(const uint8_t *frame, uint16_t frame_len,
                      uint8_t *cmd, uint8_t **data, uint8_t *data_len);

void usb_handle_command(uint8_t cmd, uint8_t *data, uint8_t data_len);

void usb_notify_disconnect_from_isr(void);
uint8_t usb_consume_disconnect_flag(void);

#ifdef __cplusplus
}
#endif

#endif
