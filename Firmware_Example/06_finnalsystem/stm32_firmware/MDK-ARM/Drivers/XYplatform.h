/**
 ******************************************************************************
 * @file           : XYplatform.h
 * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
 * @brief          : XY 双滚珠丝杠平台运动控制器（完整支持五模式指令、队列、软限位/禁区、两段回零、速度看门狗）
 ******************************************************************************
 */
#ifndef __XY_PLATFORM_H
#define __XY_PLATFORM_H

/* ------------------------------ Includes ------------------------------ */

#include <stdint.h>
#include "xLinearModule.h"
#include "pid.h"

/* ------------------------------ Defines ------------------------------ */

#define XY_MOTION_QUEUE_CAP      32U
#define XY_VEL_WATCHDOG_MS       250U
#define XY_LIMIT_DEBOUNCE_TICKS  5U

/* ------------------------------ Class ------------------------------ */

using pid::Pid;

namespace xy_platform
{
  typedef enum
  {
    PLATFORM_MODE_IDLE = 0,
    PLATFORM_MODE_MANUAL,
    PLATFORM_MODE_VELOCITY,
    PLATFORM_MODE_FIND_HOME,
    PLATFORM_MODE_LINEAR_INTERPOLATION,
    PLATFORM_MODE_CIRCULAR_INTERPOLATION,
    PLATFORM_MODE_CLOSED_LOOP,
    PLATFORM_MODE_ERROR,
  } PlatformMode_t;

  /* 与上位机 StageStateCode 严格一致的通信状态码 */
  typedef enum
  {
    PROTO_STATUS_IDLE          = 0x00,
    PROTO_STATUS_HOMING        = 0x01,
    PROTO_STATUS_INTERPOLATING = 0x02,
    PROTO_STATUS_MOVING_DIRECT = 0x03,
    PROTO_STATUS_FENCE_BLOCKED = 0x04,
    PROTO_STATUS_ERROR         = 0xFF,
  } ProtoStatusCode_t;

  /* 结构化故障/应答错误码 */
  typedef enum
  {
    ERR_NONE           = 0x00,
    ERR_LIMIT_X_MIN    = 0x01,
    ERR_LIMIT_X_MAX    = 0x02,
    ERR_LIMIT_Y_MIN    = 0x03,
    ERR_LIMIT_Y_MAX    = 0x04,
    ERR_SOFT_LIMIT     = 0x05,
    ERR_KEEPOUT_ZONE   = 0x06,
    ERR_VEL_WATCHDOG   = 0x07,
    ERR_QUEUE_FULL     = 0x08,
    ERR_INVALID_PARAM  = 0x09,
    ERR_USB_DISCONNECT = 0x0A,
    ERR_BUSY_FAULT     = 0x0B,
  } PlatformError_t;

  typedef enum
  {
    HOME_STAGE_IDLE = 0,
    HOME_STAGE_BACKOFF_INIT,
    HOME_STAGE_SEEK_FAST,
    HOME_STAGE_RETRACT,
    HOME_STAGE_SEEK_SLOW,
    HOME_STAGE_OFFSET_ZERO,
    HOME_STAGE_DONE,
  } AxisHomeStage_t;

  typedef struct
  {
    bool outer_enabled;
    float min_x;
    float max_x;
    float min_y;
    float max_y;
    bool keepout_enabled;
    float kx0;
    float ky0;
    float kx1;
    float ky1;
  } SoftLimitConfig_t;

  typedef enum
  {
    QCMD_NONE = 0,
    QCMD_MOVE_ABS,
    QCMD_MOVE_REL,
    QCMD_LINE_INTERP,
    QCMD_ARC_INTERP,
  } QueuedCmdType_t;

  typedef struct
  {
    QueuedCmdType_t type;
    float p0;
    float p1;
    float p2;
    float p3;
    float p4;
    float speed;
    bool clockwise;
  } MotionQueueItem_t;

  typedef struct
  {
    float x;
    float y;
    float vx;
    float vy;
    uint8_t status;
    uint8_t error;
    uint8_t limit_mask; /* bit0:X_MIN, bit1:X_MAX, bit2:Y_MIN, bit3:Y_MAX */
    uint8_t flags;      /* bit0:homed, bit1:fence_blocked, bit2:vel_mode, bit3:queue_active */
    uint8_t queue_used;
    uint8_t queue_cap;
  } ExtendedStatus_t;

  class XYplatform
  {
  public:
    x_linear_module::LinearModule *x;
    x_linear_module::LinearModule *y;

    float max_vel;
    float acc;
    int8_t x_dir;
    int8_t y_dir;

    /* 平台状态 */
    PlatformMode_t mode = PLATFORM_MODE_IDLE;
    PlatformError_t last_error = ERR_NONE;
    bool is_homed = false;
    bool fence_blocked = false;

    float x_target = 0.0f, y_target = 0.0f;
    float x_interpolation_start = 0.0f, y_interpolation_start = 0.0f;
    float x_interpolation_target = 0.0f, y_interpolation_target = 0.0f;
    float x_interpolation_final = 0.0f, y_interpolation_final = 0.0f;
    float x_real = 0.0f, y_real = 0.0f;
    float x_vel = 0.0f, y_vel = 0.0f;
    float inter_vel = 10.0f;
    float inter_step = 0.1f;

    bool linear_waiting_start = false;
    bool circular_waiting_start = false;
    float x_center = 0.0f, y_center = 0.0f;
    float radius = 0.0f;
    bool clockwise = false;

    /* 圆弧累计角度跟踪（彻底修复整圆与近整圆提前判停） */
    float arc_total_deg = 0.0f;
    float arc_accum_deg = 0.0f;
    float arc_prev_angle_deg = 0.0f;

    /* 连续速度矢量与 250ms 通信看门狗 */
    float cmd_vx = 0.0f;
    float cmd_vy = 0.0f;
    uint32_t last_vel_cmd_ms = 0U;

    /* 本地电子围栏与禁区 */
    SoftLimitConfig_t soft_limit;

    /* 闭环位置 PID */
    Pid pos_pid_x;
    Pid pos_pid_y;
    float pid_limit_output;

    XYplatform(x_linear_module::LinearModule *x,
               x_linear_module::LinearModule *y,
               float inter_step,
               float pid_limit_output,
               float pid_kp,
               float pid_ki,
               float pid_kd,
               float pid_time_period_s);

    void MotionConfig(int8_t x_dir, int8_t y_dir, float max_vel, float acc);
    void SetInterpolationStep(float step_mm);
    void SetSoftLimits(const SoftLimitConfig_t &cfg);

    /* 即时控制指令 */
    PlatformError_t FindHome(void);
    PlatformError_t MoveTo(float x, float y);
    PlatformError_t MoveTo(float x, float y, float vel);
    PlatformError_t MoveRelative(float dx, float dy, float vel);
    PlatformError_t SetVelocity(float vx, float vy, uint32_t now_ms);
    PlatformError_t LinearInterpolation(float x, float y, float vel, float step);
    PlatformError_t LinearInterpolation(float x_start, float y_start, float x_end, float y_end, float vel, float step);
    PlatformError_t CircularInterpolation(float center_x, float center_y, float radius,
                                          float vel, float angle_start, float angle_end,
                                          bool clockwise, float step);
    PlatformError_t ClosedLoopControl(float x_pos_ref, float y_pos_ref);

    /* 队列式指令入口（用于多段轨迹无停顿连续执行） */
    PlatformError_t SubmitOrExecuteMoveAbs(float x, float y, float vel);
    PlatformError_t SubmitOrExecuteMoveRel(float dx, float dy, float vel);
    PlatformError_t SubmitOrExecuteLine(float x0, float y0, float x1, float y1, float vel);
    PlatformError_t SubmitOrExecuteArc(float cx, float cy, float r, float a0, float a1, bool cw, float vel);
    void ClearQueue(void);
    uint8_t GetQueueCount(void) const;

    /* 安全与故障管理 */
    void Stop(void);
    void HandleUsbDisconnect(void);
    PlatformError_t ClearError(void);

    /* 1ms 主运动控制周期（在 StartDebugTask 中加锁调用） */
    void ControlLoop(uint32_t now_ms);

    /* 遥测查询 */
    void GetStatus(float *curr_x, float *curr_y, uint8_t *status, uint8_t *error_out = nullptr) const;
    void GetExtendedStatus(ExtendedStatus_t *out) const;

  private:
    AxisHomeStage_t home_stage_x = HOME_STAGE_IDLE;
    AxisHomeStage_t home_stage_y = HOME_STAGE_IDLE;
    uint8_t limit_debounce_cnt[4] = {0, 0, 0, 0};
    bool limit_stable[4] = {false, false, false, false};

    MotionQueueItem_t motion_queue[XY_MOTION_QUEUE_CAP];
    uint8_t queue_head = 0U;
    uint8_t queue_tail = 0U;
    uint8_t queue_count = 0U;

    bool IsQueueableBusy(void) const;
    PlatformError_t PushQueue(const MotionQueueItem_t &item);
    bool PopAndDispatchNext(void);

    void UpdateLimitDebounce(void);
    void UpdateAxisHoming(x_linear_module::LinearModule *axis,
                          AxisHomeStage_t &stage,
                          bool sw_min_active,
                          bool sw_max_active,
                          PlatformError_t max_err);
    void TriggerFault(PlatformError_t err);

    bool ClampPointToFence(float &px, float &py, bool &hit_outer, bool &hit_keepout) const;
    bool SegmentHitsKeepout(float x0, float y0, float x1, float y1) const;
    void FilterVelocityByFence(float &vx, float &vy);
    PlatformError_t ExecuteMoveToInternal(float tx, float ty, float vel, bool bypass_fence);
    uint8_t ComputeProtoStatus(void) const;
  };
} // namespace xy_platform

#endif
