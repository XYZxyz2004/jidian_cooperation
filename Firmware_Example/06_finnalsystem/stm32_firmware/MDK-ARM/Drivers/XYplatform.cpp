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

namespace
{
  // 编号路径的物理行程始终有效，在线外框只能缩小范围。
  constexpr float kTravelX = 200.0f;
  constexpr float kTravelY = 200.0f;
  constexpr float kContinuity = 0.0005f;
  constexpr uint32_t kPathStallMs = 2000U;

  // 回零仅有开关和脉冲计数，以下为软件检查边界，不能用软围栏代替。
  constexpr float kHomeExitMm = 10.0f;
  constexpr float kHomeRetractMm = 30.0f;
  constexpr float kHomeSeekMarginMm = 2.0f;
  constexpr uint32_t kHomeStallMs = 2000U;

  struct Point { float x, y; };

  // Liang-Barsky 区间裁剪，窄禁区也不能从相邻采样点间漏过。
  bool clip_axis(float start, float delta, float lo, float hi, float &enter, float &exit)
  {
    if (delta == 0.0f) return start >= lo && start <= hi;
    const float a = (lo - start) / delta;
    const float b = (hi - start) / delta;
    enter = fmaxf(enter, fminf(a, b));
    exit = fminf(exit, fmaxf(a, b));
    return enter <= exit;
  }

  bool blocked_line(Point from, Point to, const xy_platform::SoftLimitConfig_t &s, float margin)
  {
    float enter = 0.0f, exit = 1.0f;
    return clip_axis(from.x, to.x - from.x, s.kx0 - margin, s.kx1 + margin, enter, exit) &&
           clip_axis(from.y, to.y - from.y, s.ky0 - margin, s.ky1 + margin, enter, exit);
  }

  bool near_start(Point actual, Point required)
  {
    return fabsf(actual.x - required.x) <= kContinuity &&
           fabsf(actual.y - required.y) <= kContinuity;
  }

  Point quantized(const xy_platform::XYplatform &platform, Point p)
  {
    return {platform.x->QuantizedPosition(p.x), platform.y->QuantizedPosition(p.y)};
  }

  // Each point axis accelerates, decelerates and stops independently. The full
  // rectangle between its start and quantized end bounds every reachable point.
  bool blocked_point_move(Point from, Point to, const xy_platform::SoftLimitConfig_t &s)
  {
    return fmaxf(from.x, to.x) >= s.kx0 && fminf(from.x, to.x) <= s.kx1 &&
           fmaxf(from.y, to.y) >= s.ky0 && fminf(from.y, to.y) <= s.ky1;
  }

  float arc_step(float configured, float radius)
  {
    return fminf(fminf(configured, 0.1f), fmaxf(0.02f, radius * 0.1f));
  }

  float normalize_angle(float angle)
  {
    const float a = fmodf(angle, 360.0f);
    return a < 0.0f ? a + 360.0f : a;
  }

  float arc_span(float start, float end, bool clockwise)
  {
    const float raw = clockwise ? start - end : end - start;
    const float span = normalize_angle(raw);
    return span == 0.0f ? 360.0f : span;
  }

  double arc_coordinate(double value, float travel)
  {
    // A mathematically exact contact can be a few double-precision ULPs outside.
    if (std::fabs(value) <= 1e-10) return 0.0;
    if (std::fabs(value - travel) <= 1e-10) return travel;
    return value;
  }

  struct ExactPoint
  {
    double x, y;
    Point rounded() const { return {static_cast<float>(x), static_cast<float>(y)}; }
  };

  ExactPoint arc_point(Point center, double radius, double degrees)
  {
    // Match PC precision, including exact quadrants. Check bounds before
    // rounding to float, which can hide a small but real travel violation.
    double a = std::fmod(degrees, 360.0);
    if (a < 0.0) a += 360.0;
    double dx, dy;
    if (a == 0.0) { dx = radius; dy = 0.0; }
    else if (a == 90.0) { dx = 0.0; dy = radius; }
    else if (a == 180.0) { dx = -radius; dy = 0.0; }
    else if (a == 270.0) { dx = 0.0; dy = -radius; }
    else
    {
      const double radians = a * (3.14159265358979323846 / 180.0);
      dx = radius * std::cos(radians);
      dy = radius * std::sin(radians);
    }
    return {arc_coordinate(center.x + dx, kTravelX), arc_coordinate(center.y + dy, kTravelY)};
  }

  float correct_arc_roundoff(float value, float low, float high)
  {
    // Only used for live float-trig samples of a previously validated sweep.
    // Leave larger violations to PathStepAllowed. Never move a keepout boundary.
    constexpr float tolerance = 0.0001f;
    if (value < low && low - value <= tolerance) return low;
    if (value > high && value - high <= tolerance) return high;
    return value;
  }

  template<typename P>
  bool inside(const P &p, const xy_platform::SoftLimitConfig_t &s)
  {
    return p.x >= 0.0f && p.x <= kTravelX && p.y >= 0.0f && p.y <= kTravelY &&
           (!s.outer_enabled || (p.x >= s.min_x && p.x <= s.max_x &&
                                  p.y >= s.min_y && p.y <= s.max_y));
  }

  // Test just the directed sweep, including endpoints and all enclosed extrema.
  // A partial arc can be legal even when the rest of the circle is out of bounds.
  xy_platform::PlatformError_t check_arc(const xy_platform::PathRecord &record,
                                        const xy_platform::XYplatform &platform,
                                        Point from, Point actual, float margin, Point &end,
                                        xy_platform::PlatformError_t mismatch)
  {
    using namespace xy_platform;
    const SoftLimitConfig_t &s = platform.soft_limit;
    const auto reachable = [&](ExactPoint p) {
      return inside(p, s) && inside(quantized(platform, p.rounded()), s);
    };
    const float *v = record.value;
    const Point center = {v[0], v[1]};
    const float radius = v[2], start = v[3];
    const ExactPoint first = arc_point(center, radius, start);
    const float span = arc_span(start, v[4], record.clockwise);
    const ExactPoint last = span == 360.0f ? first : arc_point(center, radius, v[4]);
    if (!reachable(first) || !reachable(last)) return ERR_SOFT_LIMIT;
    const Point begin = first.rounded();
    end = last.rounded();
    if (!near_start(from, begin) || !near_start(actual, begin)) return mismatch;

    const auto on_arc = [&](float angle) {
      return normalize_angle(record.clockwise ? start - angle : angle - start) <= span;
    };
    for (unsigned i = 0; i < 4; ++i)
    {
      const float angle = 90.0f * i;
      if (on_arc(angle) && !reachable(arc_point(center, radius, angle)))
        return ERR_SOFT_LIMIT;
    }

    if (!s.keepout_enabled) return ERR_NONE;
    if (blocked_line(from, begin, s, margin) || blocked_line(end, end, s, margin))
      return ERR_KEEPOUT_ZONE;

    // Test intersections with the four edges of the expanded forbidden rectangle.
    // Excluding edges outside the sweep avoids rejecting the opposite semicircle.
    const float x0 = s.kx0 - margin, x1 = s.kx1 + margin;
    const float y0 = s.ky0 - margin, y1 = s.ky1 + margin;
    const auto intersects = [&](float x, float y) {
      return x >= x0 && x <= x1 && y >= y0 && y <= y1 &&
             on_arc(atan2f(y - center.y, x - center.x) * RAD_TO_DEG_F);
    };
    for (unsigned i = 0; i < 2; ++i)
    {
      const float x = i ? x1 : x0, y = i ? y1 : y0;
      const float dx = fabsf(x - center.x), dy = fabsf(y - center.y);
      if (dx <= radius)
      {
        const float d = sqrtf((radius - dx) * (radius + dx));
        if (intersects(x, center.y - d) || intersects(x, center.y + d))
          return ERR_KEEPOUT_ZONE;
      }
      if (dy <= radius)
      {
        const float d = sqrtf((radius - dy) * (radius + dy));
        if (intersects(center.x - d, y) || intersects(center.x + d, y))
          return ERR_KEEPOUT_ZONE;
      }
    }
    return ERR_NONE;
  }
} // namespace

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
    this->soft_limit.max_x = kTravelX;
    this->soft_limit.min_y = 0.0f;
    this->soft_limit.max_y = kTravelY;
    this->soft_limit.keepout_enabled = false;
    this->soft_limit.kx0 = 80.0f;
    this->soft_limit.ky0 = 80.0f;
    this->soft_limit.kx1 = 120.0f;
    this->soft_limit.ky1 = 120.0f;
    std::memset(this->motion_queue, 0, sizeof(this->motion_queue));
  }

  void XYplatform::MotionConfig(int8_t x_dir, int8_t y_dir, float max_vel, float acc)
  {
    if (!CanConfigure()) return;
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
    if ((x_dir >= 0) != (this->x_dir >= 0) || (y_dir >= 0) != (this->y_dir >= 0))
      this->is_homed = false;
    this->x_dir = (x_dir >= 0) ? 1 : -1;
    this->y_dir = (y_dir >= 0) ? 1 : -1;
    this->max_vel = safe_vel;
    this->acc = safe_acc;
    this->x->MotionConfig(this->x_dir, this->max_vel, this->acc);
    this->y->MotionConfig(this->y_dir, this->max_vel, this->acc);
  }

  void XYplatform::SetInterpolationStep(float step_mm)
  {
    if (!CanConfigure()) return;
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
    if (!CanConfigure()) return;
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

    if (this->soft_limit.keepout_enabled)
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

  void XYplatform::FilterVelocityByFence(float &vx, float &vy)
  {
    this->fence_blocked = false;
    const float lookahead_s = 0.015f;
    float nx = this->x_real + vx * lookahead_s;
    float ny = this->y_real + vy * lookahead_s;

    if (soft_limit.outer_enabled && ((vx < 0.0f && nx < soft_limit.min_x) ||
                                     (vx > 0.0f && nx > soft_limit.max_x)))
    {
      vx = 0.0f;
      this->fence_blocked = true;
    }
    if (soft_limit.outer_enabled && ((vy < 0.0f && ny < soft_limit.min_y) ||
                                     (vy > 0.0f && ny > soft_limit.max_y)))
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

  /* -------------------- Motion interlocks -------------------- */

  void XYplatform::GetAxisModes(uint8_t &x_mode, uint8_t &y_mode) const
  {
    x_mode = static_cast<uint8_t>(x->mode);
    y_mode = static_cast<uint8_t>(y->mode);
  }

  bool XYplatform::StoppedForRecovery() const
  {
    return (mode == PLATFORM_MODE_IDLE || mode == PLATFORM_MODE_ERROR) &&
           !PathActive() && !queue_count && AxesAtRest();
  }

  bool XYplatform::CanConfigure() const
  {
    return mode == PLATFORM_MODE_IDLE && last_error == ERR_NONE &&
           x->mode != x_linear_module::MODULE_MODE_ERROR &&
           y->mode != x_linear_module::MODULE_MODE_ERROR && StoppedForRecovery();
  }

  bool XYplatform::CanStartMotion() const
  {
    return is_homed && CanConfigure();
  }

  bool XYplatform::CanStartPath() const
  {
    return CanStartMotion() && !fence_blocked &&
           !x->IsLimitMinTriggered() && !x->IsLimitMaxTriggered() &&
           !y->IsLimitMinTriggered() && !y->IsLimitMaxTriggered();
  }

  /* -------------------- Motion Queue -------------------- */

  void XYplatform::ClearQueue(void)
  {
    this->FinishPath(TASK_INTERRUPTED, ERR_NONE);
    this->queue_head = 0U;
    this->queue_tail = 0U;
    this->queue_count = 0U;
  }

  uint8_t XYplatform::GetQueueCount(void) const
  {
    return this->queue_count;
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
    if (!PathActive()) return false;
    if (this->queue_count == 0U)
    {
      this->FinishPath(TASK_COMPLETED, ERR_NONE);
      return false;
    }
    MotionQueueItem_t item = this->motion_queue[this->queue_head];
    this->queue_head = (uint8_t)((this->queue_head + 1U) % XY_MOTION_QUEUE_CAP);
    this->queue_count--;
    ++task.segment;

    PlatformError_t result = ERR_INVALID_PARAM;
    switch (item.type)
    {
      case QCMD_MOVE_ABS:
        result = this->ExecuteMoveToInternal(item.p0, item.p1, item.speed);
        break;
      case QCMD_LINE_INTERP:
        result = this->LinearInterpolation(item.p0, item.p1, item.p2, item.p3, item.speed);
        break;
      case QCMD_ARC_INTERP:
        result = this->CircularInterpolation(item.p0, item.p1, item.p2, item.speed,
                                            item.p3, item.p4, item.clockwise);
        break;
      default:
        break;
    }
    if (result != ERR_NONE)
    {
      this->TriggerFault(result);
      return false;
    }
    return true;
  }

  PlatformError_t XYplatform::SubmitOrExecuteMoveAbs(float x_pos, float y_pos, float vel)
  {
    if (!CanStartMotion()) return ERR_BUSY_FAULT;
    return ExecuteMoveToInternal(x_pos, y_pos, vel);
  }

  PlatformError_t XYplatform::SubmitOrExecuteMoveRel(float dx, float dy, float vel)
  {
    if (!CanStartMotion()) return ERR_BUSY_FAULT;
    return ExecuteMoveToInternal(x->GetPosition() + dx, y->GetPosition() + dy, vel);
  }

  PlatformError_t XYplatform::SubmitOrExecuteLine(float x0, float y0, float x1, float y1, float vel)
  {
    if (!CanStartMotion()) return ERR_BUSY_FAULT;
    return this->LinearInterpolation(x0, y0, x1, y1, vel);
  }

  PlatformError_t XYplatform::SubmitOrExecuteArc(float cx, float cy, float r, float a0, float a1, bool cw, float vel)
  {
    if (!CanStartMotion()) return ERR_BUSY_FAULT;
    return this->CircularInterpolation(cx, cy, r, vel, a0, a1, cw);
  }

  /* -------------------- 编号路径任务 -------------------- */

  bool XYplatform::AxesAtRest() const
  {
    return this->x->stepper.AtRest() && this->y->stepper.AtRest();
  }

  bool XYplatform::AtTargetAndStopped(float tx, float ty) const
  {
    // 1600 脉冲/mm，等待最后一个脉冲，避免在拐角处提前转向或报告空闲。
    return AxesAtRest() && near_start({x->GetPosition(), y->GetPosition()}, {tx, ty});
  }

  bool XYplatform::PathStepAllowed()
  {
    const SoftLimitConfig_t &s = this->soft_limit;
    if (mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION)
    {
      x_interpolation_target = correct_arc_roundoff(x_interpolation_target,
          s.outer_enabled ? s.min_x : 0.0f, s.outer_enabled ? s.max_x : kTravelX);
      y_interpolation_target = correct_arc_roundoff(y_interpolation_target,
          s.outer_enabled ? s.min_y : 0.0f, s.outer_enabled ? s.max_y : kTravelY);
    }
    const Point next = {this->x_interpolation_target, this->y_interpolation_target};
    if (!inside(next, s) || !inside(quantized(*this, next), s))
    {
      this->TriggerFault(ERR_SOFT_LIMIT);
      return false;
    }
    if (s.keepout_enabled &&
        blocked_point_move({x_real, y_real}, quantized(*this, next), s))
    {
      this->TriggerFault(ERR_KEEPOUT_ZONE);
      return false;
    }
    return true;
  }

  void XYplatform::FinishPath(TaskState state, PlatformError_t result)
  {
    if (PathActive())
    {
      task.result = result;
      task.state = state;
      this->inter_step = this->path_saved_step;
    }
  }

  PlatformError_t XYplatform::SubmitPath(const PathRequest &path)
  {
    if (!path.id || path.id < task.id || !path.count || path.count > kPathCapacity ||
        !path.speed || path.speed > 100U) return ERR_INVALID_PARAM;
    if (path.id == task.id)
      return accepted_path.SameProgram(path) ? ERR_NONE : ERR_INVALID_PARAM;
    if (last_error == ERR_USB_DISCONNECT) return ERR_USB_DISCONNECT;
    if (!CanStartPath()) return ERR_BUSY_FAULT;

    const SoftLimitConfig_t &s = soft_limit;
    const Point here = {x->GetPosition(), y->GetPosition()};
    if (!inside(here, s)) return ERR_SOFT_LIMIT;

    // Keep at least ten steps on small features, subject to the 0.02 mm
    // minimum. In a multi-record path, a short lead-in must not slow every leg.
    float step = fminf(inter_step, 0.1f);
    for (uint8_t i = 0U; i < path.count; ++i)
    {
      const PathRecord &record = path.records[i];
      float feature = 0.0f;
      if (record.kind == PATH_MOVE_ABS)
      {
        if (i != 0U || path.count < 2U) return ERR_INVALID_PARAM;
        continue;
      }
      if (record.kind == PATH_ARC)
        feature = record.value[2];
      else if (i != 0U || path.count == 1U)
      {
        Point start = here;
        if (i != 0U)
        {
          const PathRecord &prev = path.records[i - 1U];
          const float *v = prev.value;
          start = prev.kind == PATH_ARC ? arc_point({v[0], v[1]}, v[2], v[4]).rounded() : Point{v[0], v[1]};
        }
        const float dx = record.value[0] - start.x, dy = record.value[1] - start.y;
        feature = sqrtf(dx * dx + dy * dy);
      }
      if (feature > 0.0f) step = fminf(step, fmaxf(0.02f, feature * 0.1f));
    }
    const float margin = 2.0f * step + POSITION_ERROR_THRESHOLD;
    const float speed = static_cast<float>(path.speed);
    MotionQueueItem_t pending[kPathCapacity];
    uint8_t count = 0U;
    Point from = here, actual = here;
    for (uint8_t i = 0U; i < path.count; ++i)
    {
      const PathRecord &record = path.records[i];
      const float *v = record.value;
      Point to;
      if (record.kind == PATH_MOVE_ABS || record.kind == PATH_LINE)
      {
        to = {v[0], v[1]};
        if (!inside(to, s)) return ERR_SOFT_LIMIT;
        const Point target = quantized(*this, to);
        if (!inside(target, s)) return ERR_SOFT_LIMIT;
        const bool move = record.kind == PATH_MOVE_ABS;
        if (s.keepout_enabled && (move
            ? (blocked_point_move(actual, target, s) || blocked_point_move(from, to, s))
            : blocked_line(from, to, s, margin))) return ERR_KEEPOUT_ZONE;

        // Check the real pulse target, not just a sub-millimetre tolerance.
        // Keep the legacy first 04 optimization when more segments follow.
        if (i != 0U || path.count == 1U || target.x != actual.x || target.y != actual.y)
        {
          if (move) pending[count++] = {QCMD_MOVE_ABS, to.x, to.y, 0.0f, 0.0f, 0.0f, speed, false};
          else pending[count++] = {QCMD_LINE_INTERP, from.x, from.y, to.x, to.y, 0.0f, speed, false};
        }
        actual = target;
      }
      else if (record.kind == PATH_ARC)
      {
        const PlatformError_t mismatch = i ? ERR_INVALID_PARAM : ERR_START_MISMATCH;
        const PlatformError_t result = check_arc(record, *this, from, actual, margin, to, mismatch);
        if (result != ERR_NONE) return result;
        actual = quantized(*this, to);
        pending[count++] = {QCMD_ARC_INTERP, v[0], v[1], v[2], v[3], v[4], speed, record.clockwise};
      }
      else return ERR_INVALID_PARAM;
      from = to;
    }

    // Under the platform lock, publish the whole validated program at once.
    if (count > XY_MOTION_QUEUE_CAP - queue_count) return ERR_QUEUE_FULL;
    for (uint8_t i = 0U; i < count; ++i) PushQueue(pending[i]);
    path_saved_step = inter_step;
    inter_step = step;
    const PathStatus previous = task;
    task = {path.id, TASK_RUNNING, ERR_NONE, 0U, count};
    path_last_x = here.x;
    path_last_y = here.y;
    path_last_progress_ms = HAL_GetTick();
    if (!PopAndDispatchNext())
    {
      task = previous;
      return last_error;
    }
    accepted_path = path;
    return ERR_NONE;
  }

  /* -------------------- Immediate Motion Commands -------------------- */

  static PlatformError_t HomeSwitchFault(unsigned index, bool minimum, bool maximum)
  {
    if (!maximum) return ERR_NONE;
    if (minimum) return index == 0 ? ERR_HOME_X_CONFLICT : ERR_HOME_Y_CONFLICT;
    return index == 0 ? ERR_LIMIT_X_MAX : ERR_LIMIT_Y_MAX;
  }

  PlatformError_t XYplatform::FindHome(void)
  {
    if (!CanConfigure()) return ERR_BUSY_FAULT;

    // 两轴都检查通过后再允许任一轴输出脉冲。起步时使用当前电平。
    const bool minimum[] = {x->IsLimitMinTriggered(), y->IsLimitMinTriggered()};
    const bool maximum[] = {x->IsLimitMaxTriggered(), y->IsLimitMaxTriggered()};
    for (unsigned i = 0; i < 2; ++i)
    {
      const PlatformError_t fault = HomeSwitchFault(i, minimum[i], maximum[i]);
      if (fault != ERR_NONE)
      {
        TriggerFault(fault);
        return fault;
      }
    }

    ClearQueue();
    fence_blocked = false;
    is_homed = false;
    mode = PLATFORM_MODE_FIND_HOME;
    const uint32_t now_ms = HAL_GetTick();
    for (unsigned i = 0; i < 2; ++i)
    {
      home[i] = AxisHoming{};
      BeginHomeStage(i, minimum[i] ? HOME_STAGE_BACKOFF_INIT : HOME_STAGE_SEEK_FAST, now_ms);
    }
    return ERR_NONE;
  }

  PlatformError_t XYplatform::ExecuteMoveToInternal(float tx, float ty, float vel)
  {
    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return ERR_BUSY_FAULT;
    }

    bool hit_outer = false;
    bool hit_keepout = false;
    (void)this->ClampPointToFence(tx, ty, hit_outer, hit_keepout);
    // Preserve the legacy clipping result for standalone 02/03 only.
    if (PathActive() && (hit_outer || hit_keepout))
      return hit_keepout ? ERR_KEEPOUT_ZONE : ERR_SOFT_LIMIT;
    this->fence_blocked = hit_outer || hit_keepout;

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
      if (abs_dx > 0.0f && vel_x < MIN_AXIS_MOVE_VEL_MM_S)
      {
        vel_x = MIN_AXIS_MOVE_VEL_MM_S;
      }
      if (abs_dy > 0.0f && vel_y < MIN_AXIS_MOVE_VEL_MM_S)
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

  void XYplatform::BeginInterpolation(PlatformMode_t selected, float end_x, float end_y, float speed)
  {
    // The caller has already verified both stopped axes at the requested start.
    // No start-point target is written: the first target is on the contour.
    x_real = x->GetPosition();
    y_real = y->GetPosition();
    x_interpolation_start = x_interpolation_target = x_real;
    y_interpolation_start = y_interpolation_target = y_real;
    x_target = end_x;
    y_target = end_y;
    inter_vel = fminf(max_vel, fmaxf(0.1f, fabsf(speed)));
    fence_blocked = false;
    mode = selected;
    x->SetMode(x_linear_module::MODULE_MODE_POSITION);
    y->SetMode(x_linear_module::MODULE_MODE_POSITION);
  }

  PlatformError_t XYplatform::LinearInterpolation(float x_start, float y_start,
                                                  float x_end, float y_end, float vel)
  {
    if (!AtTargetAndStopped(x_start, y_start)) return ERR_START_MISMATCH;
    if (!PathActive())
    {
      const Point start = {x_start, y_start}, end = {x_end, y_end};
      const Point here = {x->GetPosition(), y->GetPosition()};
      if (!inside(here, soft_limit) || !inside(start, soft_limit) || !inside(end, soft_limit) ||
          !inside(quantized(*this, start), soft_limit) || !inside(quantized(*this, end), soft_limit))
        return ERR_SOFT_LIMIT;
      if (soft_limit.keepout_enabled &&
          blocked_line(start, end, soft_limit, 2.0f * inter_step + POSITION_ERROR_THRESHOLD))
        return ERR_KEEPOUT_ZONE;
    }
    BeginInterpolation(PLATFORM_MODE_LINEAR_INTERPOLATION, x_end, y_end, vel);
    return ERR_NONE;
  }

  PlatformError_t XYplatform::CircularInterpolation(float center_x, float center_y,
                                                    float radius_mm, float vel,
                                                    float angle_start, float angle_end,
                                                    bool cw)
  {
    if (radius_mm <= 0.05f) return ERR_INVALID_PARAM;
    const Point center = {center_x, center_y};
    const Point start = arc_point(center, radius_mm, angle_start).rounded();
    if (!AtTargetAndStopped(start.x, start.y)) return ERR_START_MISMATCH;
    const float span = arc_span(angle_start, angle_end, cw);
    if (!std::isfinite(span)) return ERR_INVALID_PARAM;
    Point end;
    if (PathActive())
      end = span == 360.0f ? start : arc_point(center, radius_mm, angle_end).rounded();
    else
    {
      const Point here = {x->GetPosition(), y->GetPosition()};
      const PathRecord record = {PATH_ARC, {center_x, center_y, radius_mm, angle_start, angle_end}, cw};
      const float margin = 2.0f * arc_step(inter_step, radius_mm) + POSITION_ERROR_THRESHOLD;
      if (!inside(here, soft_limit)) return ERR_SOFT_LIMIT;
      const PlatformError_t result = check_arc(record, *this, here, here, margin, end, ERR_START_MISMATCH);
      if (result != ERR_NONE) return result;
    }

    BeginInterpolation(PLATFORM_MODE_CIRCULAR_INTERPOLATION, end.x, end.y, vel);
    x_center = center_x;
    y_center = center_y;
    radius = radius_mm;
    clockwise = cw;
    arc_total_deg = span;
    arc_accum_deg = 0.0f;
    arc_prev_angle_deg = atan2f(y_real - y_center, x_real - x_center) * RAD_TO_DEG_F;
    return ERR_NONE;
  }

  PlatformError_t XYplatform::ClosedLoopControl(float x_pos_ref, float y_pos_ref)
  {
    if (!CanStartMotion()) return ERR_BUSY_FAULT;
    bool ho = false, hk = false;
    (void)this->ClampPointToFence(x_pos_ref, y_pos_ref, ho, hk);

    this->ClearQueue();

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
    this->is_homed = false;
    this->ClearQueue();
    home[0].stage = home[1].stage = HOME_STAGE_IDLE;
    this->fence_blocked = false;
    this->mode = PLATFORM_MODE_IDLE;
    this->x->StopHard(true);
    this->y->StopHard(true);
    this->pos_pid_x.integral = 0.0f;
    this->pos_pid_y.integral = 0.0f;
  }

  void XYplatform::HandleUsbDisconnect(void)
  {
    this->FinishPath(TASK_INTERRUPTED, ERR_USB_DISCONNECT);
    this->Stop();
    this->last_error = ERR_USB_DISCONNECT;
  }

  void XYplatform::TriggerFault(PlatformError_t err)
  {
    this->FinishPath(TASK_FAULT, err);
    this->is_homed = false;
    this->ClearQueue();
    home[0].stage = home[1].stage = HOME_STAGE_IDLE;
    this->last_error = err;
    this->mode = PLATFORM_MODE_ERROR;
    this->x->SetMode(x_linear_module::MODULE_MODE_ERROR);
    this->y->SetMode(x_linear_module::MODULE_MODE_ERROR);
  }

  PlatformError_t XYplatform::ClearError(void)
  {
    if (!StoppedForRecovery()) return ERR_BUSY_FAULT;
    this->last_error = ERR_NONE;
    this->fence_blocked = false;
    this->ClearQueue();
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

  void XYplatform::BeginHomeStage(unsigned index, AxisHomeStage_t stage, uint32_t now_ms)
  {
    using namespace x_linear_module;
    LinearModule *axis = index == 0 ? x : y;
    AxisHoming &h = home[index];
    const AxisHomeStage_t previous = h.stage;
    h.stage = stage;
    h.started_ms = h.last_motion_ms = now_ms;
    h.last_step = axis->stepper.GetCurrentStep();
    h.released_ticks = 0;
    float distance, speed;
    switch (stage)
    {
      case HOME_STAGE_BACKOFF_INIT:
        distance = kHomeExitMm;
        speed = HOME_BACKOFF_VEL_MM_S;
        h.limit_step = h.last_step + axis->StepsForPosition(distance);
        break;
      case HOME_STAGE_SEEK_FAST:
        // 已从负限位退出时只需回到刚离开的开关附近，不能再盲走整个行程。
        speed = -HOME_FAST_VEL_MM_S;
        if (previous == HOME_STAGE_BACKOFF_INIT)
        {
          // 原正向上界是退出起始步数 + 10 mm，回寻最远至退出起点的负侧 2 mm。
          distance = kHomeExitMm + kHomeSeekMarginMm;
          h.limit_step -= axis->StepsForPosition(distance);
        }
        else
        {
          distance = (index == 0 ? kTravelX : kTravelY) + HOME_OFFSET_MM + kHomeSeekMarginMm;
          h.limit_step = h.last_step - axis->StepsForPosition(distance);
        }
        break;
      case HOME_STAGE_RETRACT:
        distance = kHomeRetractMm;
        speed = HOME_BACKOFF_VEL_MM_S;
        h.limit_step = axis->StepsForPosition(distance);
        break;
      case HOME_STAGE_SEEK_SLOW:
        // 首次触发点已置为临时零点。慢寻只允许越过该点一个小余量。
        distance = axis->GetPosition() + kHomeSeekMarginMm;
        speed = -HOME_SLOW_VEL_MM_S;
        h.limit_step = axis->StepsForPosition(-kHomeSeekMarginMm);
        break;
      case HOME_STAGE_OFFSET_ZERO:
        distance = HOME_OFFSET_MM;
        speed = HOME_BACKOFF_VEL_MM_S;
        h.limit_step = 0;
        break;
      default:
        return;
    }
    // 限速较低时仍允许正常走完。另有独立的 2s 无脉冲进展保护。
    const float v = fminf(fabsf(speed), axis->max_vel);
    h.timeout_ms = 2000U + (uint32_t)ceilf(1000.0f * (distance / v + 2.0f * v / axis->acc));
    if (stage == HOME_STAGE_RETRACT || stage == HOME_STAGE_OFFSET_ZERO)
    {
      axis->SetMode(MODULE_MODE_POSITION);
      axis->SetTargetPositionWithVelocity(stage == HOME_STAGE_RETRACT ? 8.0f : 0.0f, speed);
    }
    else
    {
      axis->SetMode(MODULE_MODE_VELOCITY);
      axis->SetTargetVelocity(speed, &h.limit_step);
    }
  }

  void XYplatform::UpdateAxisHoming(unsigned index, uint32_t now_ms)
  {
    static const PlatformError_t timeout[2][HOME_STAGE_DONE] = {
      {ERR_NONE, ERR_HOME_X_EXIT_TIMEOUT, ERR_HOME_X_FAST_TIMEOUT, ERR_HOME_X_RETRACT_TIMEOUT,
       ERR_HOME_X_SLOW_TIMEOUT, ERR_HOME_X_ZERO_TIMEOUT},
      {ERR_NONE, ERR_HOME_Y_EXIT_TIMEOUT, ERR_HOME_Y_FAST_TIMEOUT, ERR_HOME_Y_RETRACT_TIMEOUT,
       ERR_HOME_Y_SLOW_TIMEOUT, ERR_HOME_Y_ZERO_TIMEOUT}
    };
    const bool is_x = index == 0;
    auto *axis = is_x ? x : y;
    AxisHoming &h = home[index];
    const bool minimum = limit_stable[2 * index];
    // 连续低电平才算脱离。未完成上电消抖或偶发掉电平时不能反向快寻。
    const bool raw_min = limit_debounce_cnt[2 * index] != 0U;
    if (raw_min || limit_debounce_cnt[2 * index + 1] != 0U) h.released_ticks = 0;
    else if (h.released_ticks < XY_LIMIT_DEBOUNCE_TICKS) ++h.released_ticks;
    const bool released = h.released_ticks >= XY_LIMIT_DEBOUNCE_TICKS;

    if (h.stage == HOME_STAGE_DONE)
    {
      // 等另一轴时仍监控本轴。信号未稳定前不允许双轴完成，也不无限等待抖动。
      if (minimum) TriggerFault(is_x ? ERR_HOME_X_ZERO_SWITCH : ERR_HOME_Y_ZERO_SWITCH);
      else if (released) h.last_motion_ms = now_ms;
      else if (now_ms - h.last_motion_ms >= kHomeStallMs)
        TriggerFault(is_x ? ERR_HOME_X_ZERO_TIMEOUT : ERR_HOME_Y_ZERO_TIMEOUT);
      return;
    }
    const int64_t step = axis->stepper.GetCurrentStep();
    if (step != h.last_step)
    {
      h.last_step = step;
      h.last_motion_ms = now_ms;
    }
    if (now_ms - h.started_ms >= h.timeout_ms || now_ms - h.last_motion_ms >= kHomeStallMs)
    {
      TriggerFault(timeout[index][h.stage]);
      return;
    }

    switch (h.stage)
    {
      case HOME_STAGE_BACKOFF_INIT:
        if (released)
        {
          // 先停止正向脉冲，再装入负向边界，避免低加速度反转时冲过退出上限。
          axis->SetTargetVelocityHard(0.0f);
          BeginHomeStage(index, HOME_STAGE_SEEK_FAST, now_ms);
        }
        else if (step >= h.limit_step && minimum)
          TriggerFault(is_x ? ERR_HOME_X_EXIT_LIMIT : ERR_HOME_Y_EXIT_LIMIT);
        break;

      case HOME_STAGE_SEEK_FAST:
        if (minimum)
        {
          axis->SetTargetVelocityHard(0.0f);
          axis->SetPosition(0.0f);
          BeginHomeStage(index, HOME_STAGE_RETRACT, now_ms);
        }
        // 到边界时定时器已经停脉冲。若刚出现高电平，允许原地完成消抖。
        else if (step <= h.limit_step && !raw_min)
          TriggerFault(is_x ? ERR_HOME_X_FAST_LIMIT : ERR_HOME_Y_FAST_LIMIT);
        break;

      case HOME_STAGE_RETRACT:
      {
        const float pos = axis->GetPosition();
        if (!axis->stepper.AtRest()) break;
        if (released && pos >= 7.5f)
          BeginHomeStage(index, HOME_STAGE_SEEK_SLOW, now_ms);
        else if (minimum)
        {
          if (step >= h.limit_step)
            TriggerFault(is_x ? ERR_HOME_X_RETRACT_LIMIT : ERR_HOME_Y_RETRACT_LIMIT);
          else
            // 宽感应区允许分次多退 5 mm；绝不超过 30 mm，也不重置本阶段时限。
            axis->SetTargetPositionWithVelocity(fminf(pos + 5.0f, kHomeRetractMm), HOME_BACKOFF_VEL_MM_S);
        }
        break;
      }

      case HOME_STAGE_SEEK_SLOW:
        if (minimum)
        {
          axis->SetTargetVelocityHard(0.0f);
          axis->SetPosition(-HOME_OFFSET_MM);
          BeginHomeStage(index, HOME_STAGE_OFFSET_ZERO, now_ms);
        }
        else if (step <= h.limit_step && !raw_min)
          TriggerFault(is_x ? ERR_HOME_X_SLOW_LIMIT : ERR_HOME_Y_SLOW_LIMIT);
        break;

      case HOME_STAGE_OFFSET_ZERO:
        if (step == 0 && axis->stepper.AtRest())
        {
          if (minimum) TriggerFault(is_x ? ERR_HOME_X_ZERO_SWITCH : ERR_HOME_Y_ZERO_SWITCH);
          else if (released) h.stage = HOME_STAGE_DONE;
        }
        break;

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

    if (PathActive())
    {
      if (this->x_real != this->path_last_x || this->y_real != this->path_last_y)
      {
        this->path_last_x = this->x_real;
        this->path_last_y = this->y_real;
        this->path_last_progress_ms = now_ms;
      }
      else if (now_ms - this->path_last_progress_ms > kPathStallMs)
      {
        this->TriggerFault(ERR_BUSY_FAULT);
        return;
      }
    }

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
    if (this->mode == PLATFORM_MODE_IDLE) return;

    if (this->mode == PLATFORM_MODE_ERROR)
    {
      return;
    }

    if (this->mode == PLATFORM_MODE_FIND_HOME)
    {
      // 先检查两轴，故障时不再派发另一轴的下一阶段。
      for (unsigned i = 0; i < 2; ++i)
      {
        const PlatformError_t fault = HomeSwitchFault(i, limit_stable[2 * i], limit_stable[2 * i + 1]);
        if (fault != ERR_NONE)
        {
          TriggerFault(fault);
          return;
        }
      }
      for (unsigned i = 0; i < 2; ++i)
      {
        UpdateAxisHoming(i, now_ms);
        if (mode == PLATFORM_MODE_ERROR) return;
      }
      if (home[0].stage == HOME_STAGE_DONE && home[1].stage == HOME_STAGE_DONE &&
          home[0].released_ticks >= XY_LIMIT_DEBOUNCE_TICKS &&
          home[1].released_ticks >= XY_LIMIT_DEBOUNCE_TICKS)
      {
        is_homed = true;
        home[0].stage = home[1].stage = HOME_STAGE_IDLE;
        mode = PLATFORM_MODE_IDLE;
      }
      return;
    }

    if (this->mode == PLATFORM_MODE_MANUAL)
    {
      if (!AxesAtRest()) return;
      if (!AtTargetAndStopped(x_target, y_target))
      {
        if (PathActive()) TriggerFault(ERR_START_MISMATCH);
        return;
      }
      mode = PLATFORM_MODE_IDLE;
      (void)PopAndDispatchNext();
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
        if (!this->AtTargetAndStopped(this->x_target, this->y_target))
          return;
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

      if (!this->PathStepAllowed()) return;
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
      // 收敛时的反向微步也计入净转角，不能累计为额外的正向进度。
      this->arc_accum_deg += d_ang;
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
        if (!this->AtTargetAndStopped(this->x_target, this->y_target))
          return;
        this->mode = PLATFORM_MODE_IDLE;
        (void)this->PopAndDispatchNext();
        return;
      }

      // Use the same bounded angular step for 05 and stored arcs, including
      // very small radii. Aim for the exact endpoint on the final short step.
      const float delta = arc_step(inter_step, radius) / radius;
      if (rem_ang * DEG_TO_RAD_F <= delta)
      {
        x_interpolation_target = x_target;
        y_interpolation_target = y_target;
      }
      else
      {
        const float next = cur_ang * DEG_TO_RAD_F + (clockwise ? -delta : delta);
        x_interpolation_target = x_center + radius * cosf(next);
        y_interpolation_target = y_center + radius * sinf(next);
      }
      if (!PathStepAllowed()) return;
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
    if (this->mode == PLATFORM_MODE_MANUAL)
    {
      return PROTO_STATUS_MOVING;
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
    if (this->queue_count > 0U) fl |= (1U << 3);
    out->flags = fl;

    out->queue_used = this->queue_count;
    out->queue_cap = (uint8_t)XY_MOTION_QUEUE_CAP;
  }
} // namespace xy_platform
