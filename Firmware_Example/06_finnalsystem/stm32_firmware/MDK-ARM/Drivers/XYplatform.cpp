/**
 ******************************************************************************
 * @file           : XYplatform.cpp
 * @author         : Xiang Guo (Upgraded for 06_finnalsystem)
 * @brief          : XY 平台运动控制器实现
 ******************************************************************************
 */

/* ------------------------------ Includes ------------------------------ */

#include "XYplatform.h"
#include "xLinearModule.h"
#include <cmath>
#include <cstring>

/* ------------------------------ Defines ------------------------------ */

#define POSITION_ERROR_THRESHOLD 0.015f
#define DEG_TO_RAD_F             0.01745329251994329577f
#define RAD_TO_DEG_F             57.2957795130823208768f
#define HOME_FAST_VEL_MM_S       10.0f
#define HOME_SLOW_VEL_MM_S       2.0f
#define HOME_BACKOFF_VEL_MM_S    8.0f
#define HOME_OFFSET_MM           10.0f
#define MIN_AXIS_MOVE_VEL_MM_S   0.05f

/* ------------------------------ Static Helpers ------------------------------ */

static float LinearInterJudge(float x_real, float y_real,
                              float x_target, float y_target,
                              float x_start, float y_start)
{
  float x_e = x_target - x_start;
  float y_e = y_target - y_start;
  float x_i = x_real - x_start;
  float y_i = y_real - y_start;
  return x_e * y_i - x_i * y_e;
}

static float CircularInterJudge(float x_real, float y_real,
                                float center_x, float center_y, float radius)
{
  float x_c = x_real - center_x;
  float y_c = y_real - center_y;
  return x_c * x_c + y_c * y_c - radius * radius;
}

static float WrapDeltaDeg(float d)
{
  while (d > 180.0f)
  {
    d -= 360.0f;
  }
  while (d < -180.0f)
  {
    d += 360.0f;
  }
  return d;
}

/* ------------------------------ XYplatform Implementation ------------------------------ */

namespace xy_platform
{
  XYplatform::XYplatform(x_linear_module::LinearModule *x,
                         x_linear_module::LinearModule *y,
                         float inter_step,
                         float pid_limit_output,
                         float pid_kp,
                         float pid_ki,
                         float pid_kd,
                         float pid_time_period_s)
      : x(x), y(y), max_vel(60.0f), acc(500.0f), x_dir(-1), y_dir(-1),
        inter_step(inter_step > 0.02f ? inter_step : 0.1f),
        pos_pid_x(pid_kp, pid_ki, pid_kd, pid_limit_output, pid_time_period_s),
        pos_pid_y(pid_kp, pid_ki, pid_kd, pid_limit_output, pid_time_period_s),
        pid_limit_output(pid_limit_output)
  {
    this->soft_limit.outer_enabled = true;
    this->soft_limit.min_x = 0.0f;
    this->soft_limit.max_x = 200.0f;
    this->soft_limit.min_y = 0.0f;
    this->soft_limit.max_y = 200.0f;
    this->soft_limit.keepout_enabled = false;
    this->soft_limit.kx0 = 80.0f;
    this->soft_limit.ky0 = 80.0f;
    this->soft_limit.kx1 = 120.0f;
    this->soft_limit.ky1 = 120.0f;
    std::memset(this->motion_queue, 0, sizeof(this->motion_queue));
  }

  void XYplatform::MotionConfig(int8_t x_dir, int8_t y_dir, float max_vel, float acc)
  {
    float safe_vel = fabsf(max_vel);
    float safe_acc = fabsf(acc);
    if (safe_vel < 1.0f)
    {
      safe_vel = 1.0f;
    }
    if (safe_vel > 100.0f)
    {
      safe_vel = 100.0f;
    }
    if (safe_acc < 10.0f)
    {
      safe_acc = 10.0f;
    }
    this->x_dir = (x_dir >= 0) ? 1 : -1;
    this->y_dir = (y_dir >= 0) ? 1 : -1;
    this->max_vel = safe_vel;
    this->acc = safe_acc;
    this->x->MotionConfig(this->x_dir, this->max_vel, this->acc);
    this->y->MotionConfig(this->y_dir, this->max_vel, this->acc);
  }

  void XYplatform::SetInterpolationStep(float step_mm)
  {
    float s = fabsf(step_mm);
    if (s < 0.02f)
    {
      s = 0.02f;
    }
    if (s > 2.0f)
    {
      s = 2.0f;
    }
    this->inter_step = s;
  }

  void XYplatform::SetSoftLimits(const SoftLimitConfig_t &cfg)
  {
    this->soft_limit = cfg;
    if (this->soft_limit.min_x > this->soft_limit.max_x)
    {
      float tmp = this->soft_limit.min_x;
      this->soft_limit.min_x = this->soft_limit.max_x;
      this->soft_limit.max_x = tmp;
    }
    if (this->soft_limit.min_y > this->soft_limit.max_y)
    {
      float tmp = this->soft_limit.min_y;
      this->soft_limit.min_y = this->soft_limit.max_y;
      this->soft_limit.max_y = tmp;
    }
    if (this->soft_limit.kx0 > this->soft_limit.kx1)
    {
      float tmp = this->soft_limit.kx0;
      this->soft_limit.kx0 = this->soft_limit.kx1;
      this->soft_limit.kx1 = tmp;
    }
    if (this->soft_limit.ky0 > this->soft_limit.ky1)
    {
      float tmp = this->soft_limit.ky0;
      this->soft_limit.ky0 = this->soft_limit.ky1;
      this->soft_limit.ky1 = tmp;
    }
  }

  /* -------------------- Electronic Fence & Keep-out Helpers -------------------- */

  bool XYplatform::ClampPointToFence(float &px, float &py, bool &hit_outer, bool &hit_keepout) const
  {
    hit_outer = false;
    hit_keepout = false;

    if (this->soft_limit.outer_enabled)
    {
      if (px < this->soft_limit.min_x)
      {
        px = this->soft_limit.min_x;
        hit_outer = true;
      }
      else if (px > this->soft_limit.max_x)
      {
        px = this->soft_limit.max_x;
        hit_outer = true;
      }
      if (py < this->soft_limit.min_y)
      {
        py = this->soft_limit.min_y;
        hit_outer = true;
      }
      else if (py > this->soft_limit.max_y)
      {
        py = this->soft_limit.max_y;
        hit_outer = true;
      }
    }

    if (this->soft_limit.outer_enabled && this->soft_limit.keepout_enabled)
    {
      if (px > this->soft_limit.kx0 && px < this->soft_limit.kx1 &&
          py > this->soft_limit.ky0 && py < this->soft_limit.ky1)
      {
        float d_left = fabsf(px - this->soft_limit.kx0);
        float d_right = fabsf(this->soft_limit.kx1 - px);
        float d_bot = fabsf(py - this->soft_limit.ky0);
        float d_top = fabsf(this->soft_limit.ky1 - py);
        float d_min = d_left;
        if (d_right < d_min) d_min = d_right;
        if (d_bot < d_min) d_min = d_bot;
        if (d_top < d_min) d_min = d_top;

        if (d_min == d_left) px = this->soft_limit.kx0;
        else if (d_min == d_right) px = this->soft_limit.kx1;
        else if (d_min == d_bot) py = this->soft_limit.ky0;
        else py = this->soft_limit.ky1;

        hit_keepout = true;
      }
    }

    return hit_outer || hit_keepout;
  }

  bool XYplatform::SegmentHitsKeepout(float x0, float y0, float x1, float y1) const
  {
    if (!(this->soft_limit.outer_enabled && this->soft_limit.keepout_enabled))
    {
      return false;
    }
    const int samples = 16;
    for (int i = 0; i <= samples; ++i)
    {
      float t = (float)i / (float)samples;
      float px = x0 + (x1 - x0) * t;
      float py = y0 + (y1 - y0) * t;
      if (px > this->soft_limit.kx0 && px < this->soft_limit.kx1 &&
          py > this->soft_limit.ky0 && py < this->soft_limit.ky1)
      {
        return true;
      }
    }
    return false;
  }

  void XYplatform::FilterVelocityByFence(float &vx, float &vy)
  {
    this->fence_blocked = false;
    if (!this->soft_limit.outer_enabled)
    {
      return;
    }

    const float lookahead_s = 0.015f;
    float nx = this->x_real + vx * lookahead_s;
    float ny = this->y_real + vy * lookahead_s;

    if ((vx < 0.0f && nx < this->soft_limit.min_x) || (vx > 0.0f && nx > this->soft_limit.max_x))
    {
      vx = 0.0f;
      this->fence_blocked = true;
    }
    if ((vy < 0.0f && ny < this->soft_limit.min_y) || (vy > 0.0f && ny > this->soft_limit.max_y))
    {
      vy = 0.0f;
      this->fence_blocked = true;
    }

    if (this->soft_limit.keepout_enabled)
    {
      float tx = this->x_real + vx * lookahead_s;
      float ty = this->y_real + vy * lookahead_s;
      if (tx > this->soft_limit.kx0 && tx < this->soft_limit.kx1 &&
          ty > this->soft_limit.ky0 && ty < this->soft_limit.ky1)
      {
        /* 仅阻断企图进入禁区的分量，允许远离禁区移动 */
        if (this->x_real <= this->soft_limit.kx0 && vx > 0.0f) vx = 0.0f;
        else if (this->x_real >= this->soft_limit.kx1 && vx < 0.0f) vx = 0.0f;
        if (this->y_real <= this->soft_limit.ky0 && vy > 0.0f) vy = 0.0f;
        else if (this->y_real >= this->soft_limit.ky1 && vy < 0.0f) vy = 0.0f;
        /* 若当前已在禁区内部，禁止继续向禁区中心运动 */
        float cx = 0.5f * (this->soft_limit.kx0 + this->soft_limit.kx1);
        float cy = 0.5f * (this->soft_limit.ky0 + this->soft_limit.ky1);
        if (this->x_real > this->soft_limit.kx0 && this->x_real < this->soft_limit.kx1 &&
            this->y_real > this->soft_limit.ky0 && this->y_real < this->soft_limit.ky1)
        {
          if ((cx - this->x_real) * vx > 0.0f) vx = 0.0f;
          if ((cy - this->y_real) * vy > 0.0f) vy = 0.0f;
        }
        this->fence_blocked = true;
      }
    }
  }

  /* -------------------- Motion Queue -------------------- */

  void XYplatform::ClearQueue(void)
  {
    this->queue_head = 0U;
    this->queue_tail = 0U;
    this->queue_count = 0U;
  }

  uint8_t XYplatform::GetQueueCount(void) const
  {
    return this->queue_count;
  }

  bool XYplatform::IsQueueableBusy(void) const
  {
    return (this->mode == PLATFORM_MODE_MANUAL ||
            this->mode == PLATFORM_MODE_LINEAR_INTERPOLATION ||
            this->mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION);
  }

  PlatformError_t XYplatform::PushQueue(const MotionQueueItem_t &item)
  {
    if (this->queue_count >= XY_MOTION_QUEUE_CAP)
    {
      this->last_error = ERR_QUEUE_FULL;
      return ERR_QUEUE_FULL;
    }
    this->motion_queue[this->queue_tail] = item;
    this->queue_tail = (uint8_t)((this->queue_tail + 1U) % XY_MOTION_QUEUE_CAP);
    this->queue_count++;
    return ERR_NONE;
  }

  bool XYplatform::PopAndDispatchNext(void)
  {
    if (this->queue_count == 0U)
    {
      return false;
    }
    MotionQueueItem_t item = this->motion_queue[this->queue_head];
    this->queue_head = (uint8_t)((this->queue_head + 1U) % XY_MOTION_QUEUE_CAP);
    this->queue_count--;

    switch (item.type)
    {
      case QCMD_MOVE_ABS:
        (void)this->MoveTo(item.p0, item.p1, item.speed);
        return true;
      case QCMD_MOVE_REL:
        (void)this->MoveRelative(item.p0, item.p1, item.speed);
        return true;
      case QCMD_LINE_INTERP:
        (void)this->LinearInterpolation(item.p0, item.p1, item.p2, item.p3, item.speed, this->inter_step);
        return true;
      case QCMD_ARC_INTERP:
        (void)this->CircularInterpolation(item.p0, item.p1, item.p2, item.speed,
                                          item.p3, item.p4, item.clockwise, this->inter_step);
        return true;
      default:
        return false;
    }
  }

  PlatformError_t XYplatform::SubmitOrExecuteMoveAbs(float x_pos, float y_pos, float vel)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }
    if (this->IsQueueableBusy())
    {
      MotionQueueItem_t item = {QCMD_MOVE_ABS, x_pos, y_pos, 0.0f, 0.0f, 0.0f, vel, false};
      return this->PushQueue(item);
    }
    return this->MoveTo(x_pos, y_pos, vel);
  }

  PlatformError_t XYplatform::SubmitOrExecuteMoveRel(float dx, float dy, float vel)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }
    if (this->IsQueueableBusy())
    {
      MotionQueueItem_t item = {QCMD_MOVE_REL, dx, dy, 0.0f, 0.0f, 0.0f, vel, false};
      return this->PushQueue(item);
    }
    return this->MoveRelative(dx, dy, vel);
  }

  PlatformError_t XYplatform::SubmitOrExecuteLine(float x0, float y0, float x1, float y1, float vel)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }
    if (this->SegmentHitsKeepout(x0, y0, x1, y1))
    {
      this->fence_blocked = true;
      this->last_error = ERR_KEEPOUT_ZONE;
      return ERR_KEEPOUT_ZONE;
    }
    if (this->IsQueueableBusy())
    {
      MotionQueueItem_t item = {QCMD_LINE_INTERP, x0, y0, x1, y1, 0.0f, vel, false};
      return this->PushQueue(item);
    }
    return this->LinearInterpolation(x0, y0, x1, y1, vel, this->inter_step);
  }

  PlatformError_t XYplatform::SubmitOrExecuteArc(float cx, float cy, float r, float a0, float a1, bool cw, float vel)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }
    if (r <= 0.05f)
    {
      this->last_error = ERR_INVALID_PARAM;
      return ERR_INVALID_PARAM;
    }
    if (this->IsQueueableBusy())
    {
      MotionQueueItem_t item = {QCMD_ARC_INTERP, cx, cy, r, a0, a1, vel, cw};
      return this->PushQueue(item);
    }
    return this->CircularInterpolation(cx, cy, r, vel, a0, a1, cw, this->inter_step);
  }

  /* -------------------- Immediate Motion Commands -------------------- */

  PlatformError_t XYplatform::FindHome(void)
  {
    this->ClearQueue();
    this->linear_waiting_start = false;
    this->circular_waiting_start = false;
    this->fence_blocked = false;
    this->last_error = ERR_NONE;
    this->is_homed = false;
    this->cmd_vx = 0.0f;
    this->cmd_vy = 0.0f;

    this->mode = PLATFORM_MODE_FIND_HOME;

    /* 启动前读取物理接近开关状态：若已压住则先正向退出，避免纯上升沿中断漏检撞机 */
    if (this->x->IsLimitMinTriggered())
    {
      this->home_stage_x = HOME_STAGE_BACKOFF_INIT;
      this->x->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
      this->x->SetTargetVelocity(HOME_BACKOFF_VEL_MM_S);
    }
    else
    {
      this->home_stage_x = HOME_STAGE_SEEK_FAST;
      this->x->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
      this->x->SetTargetVelocity(-HOME_FAST_VEL_MM_S);
    }

    if (this->y->IsLimitMinTriggered())
    {
      this->home_stage_y = HOME_STAGE_BACKOFF_INIT;
      this->y->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
      this->y->SetTargetVelocity(HOME_BACKOFF_VEL_MM_S);
    }
    else
    {
      this->home_stage_y = HOME_STAGE_SEEK_FAST;
      this->y->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
      this->y->SetTargetVelocity(-HOME_FAST_VEL_MM_S);
    }

    return ERR_NONE;
  }

  PlatformError_t XYplatform::ExecuteMoveToInternal(float tx, float ty, float vel, bool bypass_fence)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }

    bool hit_outer = false;
    bool hit_keepout = false;
    if (!bypass_fence)
    {
      (void)this->ClampPointToFence(tx, ty, hit_outer, hit_keepout);
      this->fence_blocked = (hit_outer || hit_keepout);
    }

    /* 使用实时坐标而非缓存值，避免刚回零或刚停机后计算陈旧位移 */
    this->x_real = this->x->GetPosition();
    this->y_real = this->y->GetPosition();

    this->mode = PLATFORM_MODE_MANUAL;
    this->x_target = tx;
    this->y_target = ty;

    float dx = tx - this->x_real;
    float dy = ty - this->y_real;
    float abs_dx = fabsf(dx);
    float abs_dy = fabsf(dy);
    float dist = sqrtf(dx * dx + dy * dy);

    float speed = fabsf(vel);
    if (speed < 0.1f)
    {
      speed = 0.1f;
    }
    if (speed > this->max_vel)
    {
      speed = this->max_vel;
    }

    float vel_x = speed;
    float vel_y = speed;
    if (dist > 1e-4f)
    {
      /* 按欧氏矢量分配两轴分速度（修复 45° 对角线超速 41.4% 问题） */
      vel_x = speed * (abs_dx / dist);
      vel_y = speed * (abs_dy / dist);
      /* 保证非零位移轴速度不截断为 0 脉冲/秒，防止状态机永久卡死 */
      if (abs_dx > 0.001f && vel_x < MIN_AXIS_MOVE_VEL_MM_S)
      {
        vel_x = MIN_AXIS_MOVE_VEL_MM_S;
      }
      if (abs_dy > 0.001f && vel_y < MIN_AXIS_MOVE_VEL_MM_S)
      {
        vel_y = MIN_AXIS_MOVE_VEL_MM_S;
      }
    }

    this->x->SetMode(x_linear_module::MODULE_MODE_POSITION);
    this->y->SetMode(x_linear_module::MODULE_MODE_POSITION);
    this->x->SetTargetPositionWithVelocity(tx, vel_x);
    this->y->SetTargetPositionWithVelocity(ty, vel_y);

    if (hit_keepout) return ERR_KEEPOUT_ZONE;
    if (hit_outer) return ERR_SOFT_LIMIT;
    return ERR_NONE;
  }

  PlatformError_t XYplatform::MoveTo(float tx, float ty)
  {
    return this->MoveTo(tx, ty, this->max_vel);
  }

  PlatformError_t XYplatform::MoveTo(float tx, float ty, float vel)
  {
    this->linear_waiting_start = false;
    this->circular_waiting_start = false;
    return this->ExecuteMoveToInternal(tx, ty, vel, false);
  }

  PlatformError_t XYplatform::MoveRelative(float dx, float dy, float vel)
  {
    float cur_x = this->x->GetPosition();
    float cur_y = this->y->GetPosition();
    return this->MoveTo(cur_x + dx, cur_y + dy, vel);
  }

  PlatformError_t XYplatform::SetVelocity(float vx, float vy, uint32_t now_ms)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }

    this->ClearQueue();
    this->linear_waiting_start = false;
    this->circular_waiting_start = false;

    /* 合成速度幅值限幅 */
    float mag = sqrtf(vx * vx + vy * vy);
    if (mag > this->max_vel && mag > 1e-5f)
    {
      float scale = this->max_vel / mag;
      vx *= scale;
      vy *= scale;
    }

    this->cmd_vx = vx;
    this->cmd_vy = vy;
    this->last_vel_cmd_ms = now_ms;

    if (this->mode != PLATFORM_MODE_VELOCITY)
    {
      this->x->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
      this->y->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
      this->mode = PLATFORM_MODE_VELOCITY;
    }

    this->x_real = this->x->GetPosition();
    this->y_real = this->y->GetPosition();
    float filtered_vx = vx;
    float filtered_vy = vy;
    this->FilterVelocityByFence(filtered_vx, filtered_vy);

    this->x->SetTargetVelocity(filtered_vx);
    this->y->SetTargetVelocity(filtered_vy);

    return this->fence_blocked ? ERR_SOFT_LIMIT : ERR_NONE;
  }

  PlatformError_t XYplatform::LinearInterpolation(float tx, float ty, float vel, float step)
  {
    float cur_x = this->x->GetPosition();
    float cur_y = this->y->GetPosition();
    return this->LinearInterpolation(cur_x, cur_y, tx, ty, vel, step);
  }

  PlatformError_t XYplatform::LinearInterpolation(float x_start, float y_start,
                                                  float x_end, float y_end,
                                                  float vel, float step)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }

    bool ho0 = false, hk0 = false, ho1 = false, hk1 = false;
    (void)this->ClampPointToFence(x_start, y_start, ho0, hk0);
    (void)this->ClampPointToFence(x_end, y_end, ho1, hk1);
    if (this->SegmentHitsKeepout(x_start, y_start, x_end, y_end))
    {
      this->fence_blocked = true;
      this->last_error = ERR_KEEPOUT_ZONE;
      return ERR_KEEPOUT_ZONE;
    }

    /* 先写入全部插补参数与等待标志，再启动趋近移动，消除抢占竞态 */
    this->circular_waiting_start = false;
    this->x_interpolation_start = x_start;
    this->y_interpolation_start = y_start;
    this->x_interpolation_target = x_start;
    this->y_interpolation_target = y_start;
    this->x_interpolation_final = x_end;
    this->y_interpolation_final = y_end;

    float safe_vel = fabsf(vel);
    if (safe_vel < 0.1f) safe_vel = 0.1f;
    if (safe_vel > this->max_vel) safe_vel = this->max_vel;
    this->inter_vel = safe_vel;
    this->SetInterpolationStep(step);

    this->linear_waiting_start = true;
    (void)this->ExecuteMoveToInternal(x_start, y_start, safe_vel, false);
    return ERR_NONE;
  }

  PlatformError_t XYplatform::CircularInterpolation(float center_x, float center_y,
                                                    float radius_mm, float vel,
                                                    float angle_start, float angle_end,
                                                    bool cw, float step)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }
    if (radius_mm <= 0.05f)
    {
      this->last_error = ERR_INVALID_PARAM;
      return ERR_INVALID_PARAM;
    }

    float x_start = center_x + radius_mm * cosf(angle_start * DEG_TO_RAD_F);
    float y_start = center_y + radius_mm * sinf(angle_start * DEG_TO_RAD_F);
    float x_final = center_x + radius_mm * cosf(angle_end * DEG_TO_RAD_F);
    float y_final = center_y + radius_mm * sinf(angle_end * DEG_TO_RAD_F);

    /* 计算圆弧实际扫过总角度，支持整圆（0°->360°）与任意劣弧/优弧 */
    float raw_span = cw ? (angle_start - angle_end) : (angle_end - angle_start);
    float span = fmodf(raw_span, 360.0f);
    if (span < 0.0f)
    {
      span += 360.0f;
    }
    if (fabsf(angle_end - angle_start) >= 359.9f || span < 1e-3f)
    {
      span = 360.0f;
    }

    float safe_vel = fabsf(vel);
    if (safe_vel < 0.1f) safe_vel = 0.1f;
    if (safe_vel > this->max_vel) safe_vel = this->max_vel;

    this->linear_waiting_start = false;
    this->x_center = center_x;
    this->y_center = center_y;
    this->radius = radius_mm;
    this->clockwise = cw;
    this->x_interpolation_start = x_start;
    this->y_interpolation_start = y_start;
    this->x_interpolation_target = x_start;
    this->y_interpolation_target = y_start;
    this->x_interpolation_final = x_final;
    this->y_interpolation_final = y_final;
    this->inter_vel = safe_vel;
    this->SetInterpolationStep(step);

    this->arc_total_deg = span;
    this->arc_accum_deg = 0.0f;
    this->arc_prev_angle_deg = angle_start;

    this->circular_waiting_start = true;
    (void)this->ExecuteMoveToInternal(x_start, y_start, safe_vel, false);
    return ERR_NONE;
  }

  PlatformError_t XYplatform::ClosedLoopControl(float x_pos_ref, float y_pos_ref)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }
    bool ho = false, hk = false;
    (void)this->ClampPointToFence(x_pos_ref, y_pos_ref, ho, hk);

    this->ClearQueue();
    this->linear_waiting_start = false;
    this->circular_waiting_start = false;

    this->mode = PLATFORM_MODE_CLOSED_LOOP;
    this->x_target = x_pos_ref;
    this->y_target = y_pos_ref;

    /* 修复原固件遗漏：必须同步更新 PID 目标值并清零积分 */
    this->pos_pid_x.SetTarget(x_pos_ref);
    this->pos_pid_y.SetTarget(y_pos_ref);
    this->pos_pid_x.integral = 0.0f;
    this->pos_pid_y.integral = 0.0f;
    this->pos_pid_x.error_last = 0.0f;
    this->pos_pid_y.error_last = 0.0f;

    this->x->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
    this->y->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
    return ERR_NONE;
  }

  void XYplatform::Stop(void)
  {
    this->ClearQueue();
    this->linear_waiting_start = false;
    this->circular_waiting_start = false;
    this->home_stage_x = HOME_STAGE_IDLE;
    this->home_stage_y = HOME_STAGE_IDLE;
    this->cmd_vx = 0.0f;
    this->cmd_vy = 0.0f;
    this->fence_blocked = false;
    this->mode = PLATFORM_MODE_IDLE;
    this->x->StopHard(true);
    this->y->StopHard(true);
    this->pos_pid_x.integral = 0.0f;
    this->pos_pid_y.integral = 0.0f;
  }

  void XYplatform::HandleUsbDisconnect(void)
  {
    this->Stop();
    this->last_error = ERR_USB_DISCONNECT;
  }

  void XYplatform::TriggerFault(PlatformError_t err)
  {
    this->ClearQueue();
    this->linear_waiting_start = false;
    this->circular_waiting_start = false;
    this->home_stage_x = HOME_STAGE_IDLE;
    this->home_stage_y = HOME_STAGE_IDLE;
    this->cmd_vx = 0.0f;
    this->cmd_vy = 0.0f;
    this->last_error = err;
    this->mode = PLATFORM_MODE_ERROR;
    this->x->SetMode(x_linear_module::MODULE_MODE_ERROR);
    this->y->SetMode(x_linear_module::MODULE_MODE_ERROR);
  }

  PlatformError_t XYplatform::ClearError(void)
  {
    this->last_error = ERR_NONE;
    this->fence_blocked = false;
    this->ClearQueue();
    this->linear_waiting_start = false;
    this->circular_waiting_start = false;
    this->mode = PLATFORM_MODE_IDLE;
    this->x->SetMode(x_linear_module::MODULE_MODE_IDLE);
    this->y->SetMode(x_linear_module::MODULE_MODE_IDLE);
    return ERR_NONE;
  }

  /* -------------------- Limit Switch Debounce & 2-Stage Homing -------------------- */

  void XYplatform::UpdateLimitDebounce(void)
  {
    bool raw[4] = {
      this->x->IsLimitMinTriggered(),
      this->x->IsLimitMaxTriggered(),
      this->y->IsLimitMinTriggered(),
      this->y->IsLimitMaxTriggered(),
    };

    for (int i = 0; i < 4; ++i)
    {
      if (raw[i])
      {
        if (this->limit_debounce_cnt[i] < XY_LIMIT_DEBOUNCE_TICKS)
        {
          this->limit_debounce_cnt[i]++;
        }
        if (this->limit_debounce_cnt[i] >= XY_LIMIT_DEBOUNCE_TICKS)
        {
          this->limit_stable[i] = true;
        }
      }
      else
      {
        this->limit_debounce_cnt[i] = 0U;
        this->limit_stable[i] = false;
      }
    }
  }

  void XYplatform::UpdateAxisHoming(x_linear_module::LinearModule *axis,
                                    AxisHomeStage_t &stage,
                                    bool sw_min_active,
                                    bool sw_max_active,
                                    PlatformError_t max_err)
  {
    if (sw_max_active)
    {
      this->TriggerFault(max_err);
      return;
    }

    switch (stage)
    {
      case HOME_STAGE_BACKOFF_INIT:
        if (!sw_min_active)
        {
          axis->SetTargetVelocity(-HOME_FAST_VEL_MM_S);
          stage = HOME_STAGE_SEEK_FAST;
        }
        break;

      case HOME_STAGE_SEEK_FAST:
        if (sw_min_active)
        {
          axis->SetTargetVelocityHard(0.0f);
          axis->SetPosition(0.0f);
          axis->SetMode(x_linear_module::MODULE_MODE_POSITION);
          axis->SetTargetPositionWithVelocity(8.0f, HOME_BACKOFF_VEL_MM_S);
          stage = HOME_STAGE_RETRACT;
        }
        break;

      case HOME_STAGE_RETRACT:
      {
        float pos = axis->GetPosition();
        if (!sw_min_active && pos >= 7.5f)
        {
          axis->SetMode(x_linear_module::MODULE_MODE_VELOCITY);
          axis->SetTargetVelocity(-HOME_SLOW_VEL_MM_S);
          stage = HOME_STAGE_SEEK_SLOW;
        }
        else if (sw_min_active && pos >= 7.5f && fabsf(axis->GetVelocity()) < 0.05f)
        {
          /* 兼容感应区宽于 8mm 的接近开关：若退到目标点停稳后仍未脱离则继续分段退出（上限 30mm） */
          if (pos < 30.0f)
          {
            axis->SetTargetPositionWithVelocity(pos + 5.0f, HOME_BACKOFF_VEL_MM_S);
          }
          else
          {
            this->TriggerFault(ERR_BUSY_FAULT);
          }
        }
        break;
      }

      case HOME_STAGE_SEEK_SLOW:
        if (sw_min_active)
        {
          axis->SetTargetVelocityHard(0.0f);
          /* 与原硬件零点偏置保持一致：接近开关位于逻辑 -10mm，抬升至 0mm 作为工作区机械零点 */
          axis->SetPosition(-HOME_OFFSET_MM);
          axis->SetMode(x_linear_module::MODULE_MODE_POSITION);
          axis->SetTargetPositionWithVelocity(0.0f, HOME_BACKOFF_VEL_MM_S);
          stage = HOME_STAGE_OFFSET_ZERO;
        }
        break;

      case HOME_STAGE_OFFSET_ZERO:
        if (fabsf(axis->GetPosition()) <= POSITION_ERROR_THRESHOLD)
        {
          axis->SetTargetVelocityHard(0.0f);
          stage = HOME_STAGE_DONE;
        }
        break;

      case HOME_STAGE_DONE:
      case HOME_STAGE_IDLE:
      default:
        break;
    }
  }

  /* -------------------- 1ms Main Control Loop -------------------- */

  void XYplatform::ControlLoop(uint32_t now_ms)
  {
    /* 1. 刷新实时位置、速度及 5ms 滤波后的限位开关状态 */
    this->x_real = this->x->GetPosition();
    this->y_real = this->y->GetPosition();
    this->x_vel = this->x->GetVelocity();
    this->y_vel = this->y->GetVelocity();
    this->UpdateLimitDebounce();

    /* 2. 非回零状态下，任意限位开关触发（含位置模式下限位）立即全平台急停报错 */
    if (this->mode != PLATFORM_MODE_FIND_HOME &&
        this->mode != PLATFORM_MODE_IDLE &&
        this->mode != PLATFORM_MODE_ERROR)
    {
      if (this->limit_stable[0] && this->x_vel < -0.01f)
      {
        this->TriggerFault(ERR_LIMIT_X_MIN);
        return;
      }
      if (this->limit_stable[1] && this->x_vel > 0.01f)
      {
        this->TriggerFault(ERR_LIMIT_X_MAX);
        return;
      }
      if (this->limit_stable[2] && this->y_vel < -0.01f)
      {
        this->TriggerFault(ERR_LIMIT_Y_MIN);
        return;
      }
      if (this->limit_stable[3] && this->y_vel > 0.01f)
      {
        this->TriggerFault(ERR_LIMIT_Y_MAX);
        return;
      }
    }

    /* 3. 分模式状态机 */
    if (this->mode == PLATFORM_MODE_IDLE)
    {
      (void)this->PopAndDispatchNext();
      return;
    }

    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return;
    }

    if (this->mode == PLATFORM_MODE_VELOCITY)
    {
      /* 250ms 通信看门狗保护：上位机断联/卡死时自动停机 */
      if ((now_ms - this->last_vel_cmd_ms) > XY_VEL_WATCHDOG_MS)
      {
        bool was_moving = (fabsf(this->cmd_vx) > 0.01f || fabsf(this->cmd_vy) > 0.01f);
        this->cmd_vx = 0.0f;
        this->cmd_vy = 0.0f;
        this->x->SetTargetVelocity(0.0f);
        this->y->SetTargetVelocity(0.0f);
        if (was_moving)
        {
          this->last_error = ERR_VEL_WATCHDOG;
        }
        if (fabsf(this->x_vel) < 0.05f && fabsf(this->y_vel) < 0.05f)
        {
          this->mode = PLATFORM_MODE_IDLE;
        }
        return;
      }

      float vx = this->cmd_vx;
      float vy = this->cmd_vy;
      this->FilterVelocityByFence(vx, vy);
      this->x->SetTargetVelocity(vx);
      this->y->SetTargetVelocity(vy);

      if (fabsf(vx) < 0.01f && fabsf(vy) < 0.01f &&
          fabsf(this->x_vel) < 0.05f && fabsf(this->y_vel) < 0.05f)
      {
        this->mode = PLATFORM_MODE_IDLE;
      }
      return;
    }

    if (this->mode == PLATFORM_MODE_FIND_HOME)
    {
      this->UpdateAxisHoming(this->x, this->home_stage_x, this->limit_stable[0], this->limit_stable[1], ERR_LIMIT_X_MAX);
      if (this->mode == PLATFORM_MODE_ERROR) return;
      this->UpdateAxisHoming(this->y, this->home_stage_y, this->limit_stable[2], this->limit_stable[3], ERR_LIMIT_Y_MAX);
      if (this->mode == PLATFORM_MODE_ERROR) return;

      if (this->home_stage_x == HOME_STAGE_DONE && this->home_stage_y == HOME_STAGE_DONE)
      {
        this->is_homed = true;
        this->home_stage_x = HOME_STAGE_IDLE;
        this->home_stage_y = HOME_STAGE_IDLE;
        this->mode = PLATFORM_MODE_IDLE;
      }
      return;
    }

    if (this->mode == PLATFORM_MODE_MANUAL)
    {
      if (this->linear_waiting_start)
      {
        if (fabsf(this->x_real - this->x_interpolation_start) <= POSITION_ERROR_THRESHOLD &&
            fabsf(this->y_real - this->y_interpolation_start) <= POSITION_ERROR_THRESHOLD)
        {
          this->mode = PLATFORM_MODE_LINEAR_INTERPOLATION;
          this->x->SetMode(x_linear_module::MODULE_MODE_POSITION);
          this->y->SetMode(x_linear_module::MODULE_MODE_POSITION);
          this->x_target = this->x_interpolation_final;
          this->y_target = this->y_interpolation_final;
          this->x_interpolation_target = this->x_real;
          this->y_interpolation_target = this->y_real;
          this->linear_waiting_start = false;
        }
        return;
      }

      if (this->circular_waiting_start)
      {
        if (fabsf(this->x_real - this->x_interpolation_start) <= POSITION_ERROR_THRESHOLD &&
            fabsf(this->y_real - this->y_interpolation_start) <= POSITION_ERROR_THRESHOLD)
        {
          this->mode = PLATFORM_MODE_CIRCULAR_INTERPOLATION;
          this->x->SetMode(x_linear_module::MODULE_MODE_POSITION);
          this->y->SetMode(x_linear_module::MODULE_MODE_POSITION);
          this->x_target = this->x_interpolation_final;
          this->y_target = this->y_interpolation_final;
          this->x_interpolation_target = this->x_real;
          this->y_interpolation_target = this->y_real;
          this->arc_accum_deg = 0.0f;
          this->arc_prev_angle_deg = atan2f(this->y_real - this->y_center, this->x_real - this->x_center) * RAD_TO_DEG_F;
          this->circular_waiting_start = false;
        }
        return;
      }

      if (fabsf(this->x_real - this->x_target) <= POSITION_ERROR_THRESHOLD &&
          fabsf(this->y_real - this->y_target) <= POSITION_ERROR_THRESHOLD)
      {
        this->mode = PLATFORM_MODE_IDLE;
        (void)this->PopAndDispatchNext();
      }
      return;
    }

    if (this->mode == PLATFORM_MODE_LINEAR_INTERPOLATION)
    {
      if (fabsf(this->x_real - this->x_target) <= POSITION_ERROR_THRESHOLD &&
          fabsf(this->y_real - this->y_target) <= POSITION_ERROR_THRESHOLD)
      {
        /* 到位后对齐精确终点并立即返回，修复尾部多走一步的 Bug */
        this->x->SetTargetPositionWithVelocity(this->x_target, this->inter_vel);
        this->y->SetTargetPositionWithVelocity(this->y_target, this->inter_vel);
        this->mode = PLATFORM_MODE_IDLE;
        (void)this->PopAndDispatchNext();
        return;
      }

      float rem_x = this->x_target - this->x_real;
      float rem_y = this->y_target - this->y_real;

      if (fabsf(rem_y) <= POSITION_ERROR_THRESHOLD)
      {
        this->y_interpolation_target = this->y_target;
        this->x_interpolation_target = (fabsf(rem_x) <= this->inter_step)
                                           ? this->x_target
                                           : (this->x_real + (rem_x > 0.0f ? this->inter_step : -this->inter_step));
      }
      else if (fabsf(rem_x) <= POSITION_ERROR_THRESHOLD)
      {
        this->x_interpolation_target = this->x_target;
        this->y_interpolation_target = (fabsf(rem_y) <= this->inter_step)
                                           ? this->y_target
                                           : (this->y_real + (rem_y > 0.0f ? this->inter_step : -this->inter_step));
      }
      else
      {
        float f = LinearInterJudge(this->x_real, this->y_real,
                                   this->x_target, this->y_target,
                                   this->x_interpolation_start, this->y_interpolation_start);
        bool step_x = false;
        if (rem_x > 0.0f && rem_y > 0.0f)      step_x = (f >= 0.0f);
        else if (rem_x < 0.0f && rem_y > 0.0f) step_x = (f < 0.0f);
        else if (rem_x < 0.0f && rem_y < 0.0f) step_x = (f >= 0.0f);
        else                                   step_x = (f < 0.0f);

        if (step_x)
        {
          this->x_interpolation_target = (fabsf(rem_x) <= this->inter_step)
                                             ? this->x_target
                                             : (this->x_real + (rem_x > 0.0f ? this->inter_step : -this->inter_step));
        }
        else
        {
          this->y_interpolation_target = (fabsf(rem_y) <= this->inter_step)
                                             ? this->y_target
                                             : (this->y_real + (rem_y > 0.0f ? this->inter_step : -this->inter_step));
        }
      }

      this->x->SetTargetPositionWithVelocity(this->x_interpolation_target, this->inter_vel);
      this->y->SetTargetPositionWithVelocity(this->y_interpolation_target, this->inter_vel);
      return;
    }

    if (this->mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION)
    {
      /* 更新已扫过的圆心角，彻底杜绝整圆/近整圆在起点处提前误判结束 */
      float cur_ang = atan2f(this->y_real - this->y_center, this->x_real - this->x_center) * RAD_TO_DEG_F;
      float raw_d = this->clockwise ? (this->arc_prev_angle_deg - cur_ang) : (cur_ang - this->arc_prev_angle_deg);
      float d_ang = WrapDeltaDeg(raw_d);
      if (d_ang > 0.0f && d_ang < 60.0f)
      {
        this->arc_accum_deg += d_ang;
      }
      this->arc_prev_angle_deg = cur_ang;

      float rem_ang = this->arc_total_deg - this->arc_accum_deg;
      bool near_finish_angle = (rem_ang <= 5.0f);

      if ((near_finish_angle &&
           fabsf(this->x_real - this->x_target) <= POSITION_ERROR_THRESHOLD &&
           fabsf(this->y_real - this->y_target) <= POSITION_ERROR_THRESHOLD) ||
          (this->arc_accum_deg >= this->arc_total_deg))
      {
        this->x->SetTargetPositionWithVelocity(this->x_target, this->inter_vel);
        this->y->SetTargetPositionWithVelocity(this->y_target, this->inter_vel);
        this->mode = PLATFORM_MODE_IDLE;
        (void)this->PopAndDispatchNext();
        return;
      }

      if (near_finish_angle &&
          fabsf(this->x_target - this->x_real) <= this->inter_step &&
          fabsf(this->y_target - this->y_real) <= this->inter_step)
      {
        this->x_interpolation_target = this->x_target;
        this->y_interpolation_target = this->y_target;
      }
      else
      {
        float xc = this->x_real - this->x_center;
        float yc = this->y_real - this->y_center;
        float f = CircularInterJudge(this->x_real, this->y_real, this->x_center, this->y_center, this->radius);

        if (xc > 0.0f && yc >= 0.0f)
        {
          if (f >= 0.0f)
          {
            if (this->clockwise) this->y_interpolation_target = this->y_real - this->inter_step;
            else                 this->x_interpolation_target = this->x_real - this->inter_step;
          }
          else
          {
            if (this->clockwise) this->x_interpolation_target = this->x_real + this->inter_step;
            else                 this->y_interpolation_target = this->y_real + this->inter_step;
          }
        }
        else if (xc <= 0.0f && yc > 0.0f)
        {
          if (f >= 0.0f)
          {
            if (this->clockwise) this->x_interpolation_target = this->x_real + this->inter_step;
            else                 this->y_interpolation_target = this->y_real - this->inter_step;
          }
          else
          {
            if (this->clockwise) this->y_interpolation_target = this->y_real + this->inter_step;
            else                 this->x_interpolation_target = this->x_real - this->inter_step;
          }
        }
        else if (xc < 0.0f && yc <= 0.0f)
        {
          if (f >= 0.0f)
          {
            if (this->clockwise) this->y_interpolation_target = this->y_real + this->inter_step;
            else                 this->x_interpolation_target = this->x_real + this->inter_step;
          }
          else
          {
            if (this->clockwise) this->x_interpolation_target = this->x_real - this->inter_step;
            else                 this->y_interpolation_target = this->y_real - this->inter_step;
          }
        }
        else
        {
          if (f >= 0.0f)
          {
            if (this->clockwise) this->x_interpolation_target = this->x_real - this->inter_step;
            else                 this->y_interpolation_target = this->y_real + this->inter_step;
          }
          else
          {
            if (this->clockwise) this->y_interpolation_target = this->y_real - this->inter_step;
            else                 this->x_interpolation_target = this->x_real + this->inter_step;
          }
        }
      }

      /* 软限位保护：防止圆弧插补越出工作空间 */
      bool ho = false, hk = false;
      (void)this->ClampPointToFence(this->x_interpolation_target, this->y_interpolation_target, ho, hk);
      if (ho || hk)
      {
        this->fence_blocked = true;
      }

      this->x->SetTargetPositionWithVelocity(this->x_interpolation_target, this->inter_vel);
      this->y->SetTargetPositionWithVelocity(this->y_interpolation_target, this->inter_vel);
      return;
    }

    if (this->mode == PLATFORM_MODE_CLOSED_LOOP)
    {
      if (fabsf(this->x_real - this->x_target) <= POSITION_ERROR_THRESHOLD &&
          fabsf(this->y_real - this->y_target) <= POSITION_ERROR_THRESHOLD)
      {
        this->x->SetTargetVelocity(0.0f);
        this->y->SetTargetVelocity(0.0f);
        this->mode = PLATFORM_MODE_IDLE;
        this->pos_pid_x.integral = 0.0f;
        this->pos_pid_y.integral = 0.0f;
        return;
      }
      float vx = this->pos_pid_x.Calc(this->x_real);
      float vy = this->pos_pid_y.Calc(this->y_real);
      this->FilterVelocityByFence(vx, vy);
      this->x->SetTargetVelocity(vx);
      this->y->SetTargetVelocity(vy);
      return;
    }
  }

  /* -------------------- Status & Telemetry -------------------- */

  uint8_t XYplatform::ComputeProtoStatus(void) const
  {
    if (this->mode == PLATFORM_MODE_ERROR ||
        this->x->mode == x_linear_module::MODULE_MODE_ERROR ||
        this->y->mode == x_linear_module::MODULE_MODE_ERROR)
    {
      return PROTO_STATUS_ERROR;
    }
    if (this->mode == PLATFORM_MODE_FIND_HOME)
    {
      return PROTO_STATUS_HOMING;
    }
    if (this->mode == PLATFORM_MODE_LINEAR_INTERPOLATION ||
        this->mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION ||
        this->mode == PLATFORM_MODE_CLOSED_LOOP)
    {
      return PROTO_STATUS_INTERPOLATING;
    }
    if (this->fence_blocked && this->mode == PLATFORM_MODE_VELOCITY)
    {
      return PROTO_STATUS_FENCE_BLOCKED;
    }
    if (this->mode == PLATFORM_MODE_MANUAL || this->mode == PLATFORM_MODE_VELOCITY)
    {
      return PROTO_STATUS_MOVING_DIRECT;
    }
    return PROTO_STATUS_IDLE;
  }

  void XYplatform::GetStatus(float *curr_x, float *curr_y, uint8_t *status, uint8_t *error_out) const
  {
    if (curr_x != nullptr)
    {
      *curr_x = this->x->GetPosition();
    }
    if (curr_y != nullptr)
    {
      *curr_y = this->y->GetPosition();
    }
    if (status != nullptr)
    {
      *status = this->ComputeProtoStatus();
    }
    if (error_out != nullptr)
    {
      *error_out = (uint8_t)this->last_error;
    }
  }

  void XYplatform::GetExtendedStatus(ExtendedStatus_t *out) const
  {
    if (out == nullptr)
    {
      return;
    }
    out->x = this->x->GetPosition();
    out->y = this->y->GetPosition();
    out->vx = this->x->GetVelocity();
    out->vy = this->y->GetVelocity();
    out->status = this->ComputeProtoStatus();
    out->error = (uint8_t)this->last_error;

    uint8_t mask = 0U;
    if (this->x->IsLimitMinTriggered()) mask |= (1U << 0);
    if (this->x->IsLimitMaxTriggered()) mask |= (1U << 1);
    if (this->y->IsLimitMinTriggered()) mask |= (1U << 2);
    if (this->y->IsLimitMaxTriggered()) mask |= (1U << 3);
    out->limit_mask = mask;

    uint8_t fl = 0U;
    if (this->is_homed) fl |= (1U << 0);
    if (this->fence_blocked) fl |= (1U << 1);
    if (this->mode == PLATFORM_MODE_VELOCITY) fl |= (1U << 2);
    if (this->queue_count > 0U) fl |= (1U << 3);
    out->flags = fl;

    out->queue_used = this->queue_count;
    out->queue_cap = (uint8_t)XY_MOTION_QUEUE_CAP;
  }
} // namespace xy_platform
