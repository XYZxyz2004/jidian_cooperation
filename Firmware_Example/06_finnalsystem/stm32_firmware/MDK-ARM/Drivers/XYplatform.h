/**
 ******************************************************************************
 * @file           : XYplatform.h
 * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
 * @brief          : XY 双滚珠丝杠平台运动控制器（点位、路径插补、软限位/禁区、两段回零）
 ******************************************************************************
 */
#ifndef __XY_PLATFORM_H
#define __XY_PLATFORM_H

/* ------------------------------ Includes ------------------------------ */

#include <stdint.h>
#include "xLinearModule.h"
#include "pid.h"
#include "path_request.h"

/* ------------------------------ Defines ------------------------------ */

#define XY_MOTION_QUEUE_CAP      32U
#define XY_LIMIT_DEBOUNCE_TICKS  5U

/* ------------------------------ Class ------------------------------ */

using pid::Pid;

namespace xy_platform
{
  typedef enum
  {
    PLATFORM_MODE_IDLE = 0,
    PLATFORM_MODE_MANUAL = 1,
    // 2 保留，F3 后续各值与已发布的帧布局一致。
    PLATFORM_MODE_FIND_HOME = 3,
    PLATFORM_MODE_LINEAR_INTERPOLATION = 4,
    PLATFORM_MODE_CIRCULAR_INTERPOLATION = 5,
    PLATFORM_MODE_CLOSED_LOOP = 6,
    PLATFORM_MODE_ERROR = 7,
  } PlatformMode_t;

  /* 与上位机 StageStateCode 严格一致的通信状态码 */
  typedef enum
  {
    PROTO_STATUS_IDLE          = 0x00,
    PROTO_STATUS_HOMING        = 0x01,
    PROTO_STATUS_INTERPOLATING = 0x02,
    PROTO_STATUS_MOVING        = 0x03,
    // 0x04 保留。围栏拦截仍由 F1 flags 的 bit1 表示。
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
    // 0x07 保留。
    ERR_QUEUE_FULL     = 0x08,
    ERR_INVALID_PARAM  = 0x09,
    ERR_USB_DISCONNECT = 0x0A,
    ERR_BUSY_FAULT     = 0x0B,
    ERR_START_MISMATCH = 0x0C,

    // 回零故障使用 F0/F1.error，启动前检查不通过时也由 F2 返回。
    ERR_HOME_X_CONFLICT       = 0x20, ERR_HOME_Y_CONFLICT       = 0x30,
    ERR_HOME_X_EXIT_LIMIT     = 0x21, ERR_HOME_Y_EXIT_LIMIT     = 0x31,
    ERR_HOME_X_FAST_LIMIT     = 0x22, ERR_HOME_Y_FAST_LIMIT     = 0x32,
    ERR_HOME_X_RETRACT_LIMIT  = 0x23, ERR_HOME_Y_RETRACT_LIMIT  = 0x33,
    ERR_HOME_X_SLOW_LIMIT     = 0x24, ERR_HOME_Y_SLOW_LIMIT     = 0x34,
    ERR_HOME_X_ZERO_SWITCH    = 0x25, ERR_HOME_Y_ZERO_SWITCH    = 0x35,
    ERR_HOME_X_EXIT_TIMEOUT   = 0x26, ERR_HOME_Y_EXIT_TIMEOUT   = 0x36,
    ERR_HOME_X_FAST_TIMEOUT   = 0x27, ERR_HOME_Y_FAST_TIMEOUT   = 0x37,
    ERR_HOME_X_RETRACT_TIMEOUT = 0x28, ERR_HOME_Y_RETRACT_TIMEOUT = 0x38,
    ERR_HOME_X_SLOW_TIMEOUT   = 0x29, ERR_HOME_Y_SLOW_TIMEOUT   = 0x39,
    ERR_HOME_X_ZERO_TIMEOUT   = 0x2A, ERR_HOME_Y_ZERO_TIMEOUT   = 0x3A,
  } PlatformError_t;

  enum TaskState : uint8_t
  {
    TASK_NONE = 0, TASK_RUNNING, TASK_COMPLETED, TASK_INTERRUPTED, TASK_FAULT
  };

  /* 只保留最近一次受理记录。拒收、清错与回零均不覆盖它。 */
  struct PathStatus
  {
    uint32_t id;
    TaskState state;
    PlatformError_t result;
    uint8_t segment, total;
  };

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
    uint8_t flags;      /* bit0:homed, bit1:fence_blocked, bit2:reserved (0), bit3:queue_active */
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
    float x_real = 0.0f, y_real = 0.0f;
    float x_vel = 0.0f, y_vel = 0.0f;
    float inter_vel = 10.0f;
    float inter_step = 0.1f;

    float x_center = 0.0f, y_center = 0.0f;
    float radius = 0.0f;
    bool clockwise = false;

    /* 圆弧累计角度跟踪（彻底修复整圆与近整圆提前判停） */
    float arc_total_deg = 0.0f;
    float arc_accum_deg = 0.0f;
    float arc_prev_angle_deg = 0.0f;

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
    PlatformError_t ClosedLoopControl(float x_pos_ref, float y_pos_ref);

    /* 外部普通指令仅允许从空闲停稳状态启动，不可追加到段队列。 */
    PlatformError_t SubmitOrExecuteMoveAbs(float x, float y, float vel);
    PlatformError_t SubmitOrExecuteMoveRel(float dx, float dy, float vel);
    PlatformError_t SubmitOrExecuteLine(float x0, float y0, float x1, float y1, float vel);
    PlatformError_t SubmitOrExecuteArc(float cx, float cy, float r, float a0, float a1, bool cw, float vel);
    /* 调用方持有平台锁。一次只受理一条完整的编号路径。 */
    bool CanConfigure() const;
    PlatformError_t SubmitPath(const PathRequest &path);
    const PathStatus &LastTask() const { return task; }
    bool PathActive() const { return task.state == TASK_RUNNING; }
    void GetAxisModes(uint8_t &x_mode, uint8_t &y_mode) const;
    uint8_t HomingStages() const { return uint8_t(home[0].stage | (home[1].stage << 4)); }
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
    struct AxisHoming
    {
      AxisHomeStage_t stage = HOME_STAGE_IDLE;
      int64_t limit_step = 0;
      int64_t last_step = 0;
      uint32_t started_ms = 0;
      uint32_t timeout_ms = 0;
      uint32_t last_motion_ms = 0;
      uint8_t released_ticks = 0;
    };
    AxisHoming home[2];
    uint8_t limit_debounce_cnt[4] = {0, 0, 0, 0};
    bool limit_stable[4] = {false, false, false, false};

    MotionQueueItem_t motion_queue[XY_MOTION_QUEUE_CAP];
    uint8_t queue_head = 0U;
    uint8_t queue_tail = 0U;
    uint8_t queue_count = 0U;
    PathRequest accepted_path = {};
    PathStatus task = {};
    float path_saved_step = 0.0f;
    uint32_t path_last_progress_ms = 0U;
    float path_last_x = 0.0f, path_last_y = 0.0f;

    bool CanStartMotion() const;
    bool CanStartPath() const;
    bool StoppedForRecovery() const;
    // 只有完整预检通过的 11 能写入队列。内部切段不再次通过外部准入。
    void ClearQueue(void);
    PlatformError_t LinearInterpolation(float x_start, float y_start, float x_end, float y_end, float vel);
    PlatformError_t CircularInterpolation(float center_x, float center_y, float radius, float vel,
                                          float angle_start, float angle_end, bool clockwise);
    PlatformError_t PushQueue(const MotionQueueItem_t &item);
    bool PopAndDispatchNext(void);
    bool AxesAtRest() const;
    bool AtTargetAndStopped(float tx, float ty) const;
    bool PathStepAllowed();
    void FinishPath(TaskState state, PlatformError_t result);

    void UpdateLimitDebounce(void);
    void BeginHomeStage(unsigned index, AxisHomeStage_t stage, uint32_t now_ms);
    void UpdateAxisHoming(unsigned index, uint32_t now_ms);
    void TriggerFault(PlatformError_t err);

    bool ClampPointToFence(float &px, float &py, bool &hit_outer, bool &hit_keepout) const;
    void FilterVelocityByFence(float &vx, float &vy);
    PlatformError_t ExecuteMoveToInternal(float tx, float ty, float vel);
    void BeginInterpolation(PlatformMode_t selected, float end_x, float end_y, float speed);
    uint8_t ComputeProtoStatus(void) const;
  };
} // namespace xy_platform

#endif
