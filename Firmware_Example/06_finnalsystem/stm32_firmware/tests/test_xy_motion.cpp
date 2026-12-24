// Protocol examples through the actual USB parser, controller and steppers.
// No real GPIO, serial connection, motor driver or scheduler is involved.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "main.h"
#include "my_config.h"
#include "xusb.h"
#include "path_request.h"
#include "usbd_cdc_if.h"
#include "cmsis_os2.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <cstdio>
#include <string>
#include <vector>

namespace {
using Bytes = std::vector<uint8_t>;
TIM_HandleTypeDef timers[2] = {};
x_linear_module::LinearModule axes[] = {
    {&timers[0], 4, 1000000, 1.8f, 32, nullptr, 0, nullptr, 0, nullptr, 1, nullptr, 2, 4},
    {&timers[1], 1, 1000000, 1.8f, 32, nullptr, 0, nullptr, 0, nullptr, 4, nullptr, 8, 4}
};
uint32_t now;
uint16_t switches;
Bytes reply;
} // namespace

xy_platform::XYplatform g_xyPlatform(&axes[0], &axes[1], 0.1f, 60, 4, 0, 0, 0.001f);
uint32_t HAL_GetTick() { return now; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t pin)
{
    return (switches & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void HAL_GPIO_TogglePin(GPIO_TypeDef *, uint16_t) {}
void osDelay(uint32_t) { assert(false); }
uint8_t CDC_Transmit_FS(uint8_t *bytes, uint16_t length)
{
    reply.assign(bytes, bytes + length);
    return USBD_OK;
}

namespace {
using namespace xy_platform;
struct Point { float x, y; };
void put_f32(Bytes &out, float value)
{
    uint8_t bytes[4];
    std::memcpy(bytes, &value, sizeof(bytes));
    out.insert(out.end(), bytes, bytes + 4);
}

Bytes lines(std::initializer_list<Point> points)
{
    Bytes records;
    for (const auto p : points)
    {
        records.push_back(PATH_LINE);
        put_f32(records, p.x);
        put_f32(records, p.y);
    }
    return records;
}

Bytes with_point(std::initializer_list<Point> points)
{
    Bytes records = lines(points);
    assert(!records.empty());
    records[0] = PATH_MOVE_ABS;
    return records;
}

Bytes with_arc(Bytes records, Point c, float radius, float begin, float end, bool cw)
{
    records.push_back(PATH_ARC);
    for (float v : {c.x, c.y, radius, begin, end}) put_f32(records, v);
    records.push_back(cw);
    return records;
}

Bytes round_trip(float radius)
{
    return with_arc(with_point({{100 + radius, 100}}), {100,100}, radius, 0, 0, true);
}

// Fixed paths for controller regression, independent of the recognition examples.
const Bytes circle = round_trip(50);
const Bytes square = with_point({{150,50},{50,50},{50,150},{150,150},{150,50}});
const Bytes triangle = with_point({{160,65.358984f},{40,65.358984f},{100,169.282032f},{160,65.358984f}});
const Bytes rectangle = with_point({{175,55},{25,55},{25,145},{175,145},{175,55}});
const Bytes stop = {0xAA,6,0,6,0xFF};
const Bytes line = {0xAA,4,0x12, 0,0,0x20,0x41, 0,0,0xA0,0x41,
                    0,0,0xF0,0x41, 0,0,0x20,0x42, 15,0,0x4A,0xFF};
const Bytes arc = {0xAA,5,0x17, 0,0,0x48,0x42, 0,0,0x48,0x42, 0,0,0x20,0x41,
                   0,0,0,0, 0,0,0xB4,0x42, 0,5,0,0x80,0xFF};

void dispatch(const Bytes &frame)
{
    uint8_t cmd, length, *data;
    assert(usb_stream_step(frame.data(), uint16_t(frame.size()), &cmd, &data, &length) == frame.size());
    assert(data && cmd == frame[1]);
    reply.clear();
    usb_handle_command(cmd, data, length);
    usb_flush_response();
}

constexpr uint32_t session = 0x12345678U;
uint32_t request_id = 0x11223344U, task_id = 0xA0, sequence = 0;
void put_u32(Bytes &p, uint32_t n)
{
    for (unsigned i = 0; i < 4; ++i) p.push_back(uint8_t(n >> (8 * i)));
}

uint32_t at_u32(size_t i)
{
    return reply[i] | (uint32_t(reply[i + 1]) << 8) |
           (uint32_t(reply[i + 2]) << 16) | (uint32_t(reply[i + 3]) << 24);
}

Bytes packet(uint8_t cmd, const Bytes &data)
{
    Bytes bytes = {0xAA, cmd, uint8_t(data.size())};
    bytes.insert(bytes.end(), data.begin(), data.end());
    uint8_t check = 0;
    for (size_t i = 1; i < bytes.size(); ++i) check ^= bytes[i];
    bytes.push_back(check);
    bytes.push_back(0xFF);
    return bytes;
}

void control(uint8_t cmd, const Bytes &tail = {}, uint8_t error = ERR_NONE, uint32_t boot = session)
{
    Bytes data;
    if (cmd != CMD_QUERY_TASK) put_u32(data, boot);
    put_u32(data, ++request_id);
    data.insert(data.end(), tail.begin(), tail.end());
    dispatch(packet(cmd, data));
    assert(reply.size() == 32 && reply[1] == 0xF3 && reply[2] == 27);
    assert(reply == packet(0xF3, Bytes(reply.begin() + 3, reply.end() - 2)));
    assert(reply[3] == 2 && reply[4] == cmd && at_u32(5) == request_id && at_u32(9) == session);
    assert(at_u32(17) == ++sequence);
    assert(reply[21] == error);
    assert(reply[26] == g_xyPlatform.mode && reply[27] == axes[0].mode && reply[28] == axes[1].mode);
    assert(reply[29] == g_xyPlatform.HomingStages());
}

Bytes path_tail(const Bytes &records, uint32_t id, uint16_t speed)
{
    Bytes tail;
    put_u32(tail, id);
    tail.push_back(uint8_t(speed));
    tail.push_back(uint8_t(speed >> 8));
    tail.insert(tail.end(), records.begin(), records.end());
    return tail;
}

void numbered(const Bytes &frame, uint32_t id, uint8_t error = ERR_NONE, uint32_t boot = session,
              uint16_t speed = 10)
{
    const auto previous = g_xyPlatform.LastTask();
    const Bytes tail = path_tail(frame, id, speed);
    control(CMD_SUBMIT_PATH, tail, error, boot);
    if (error)
    {
        assert(at_u32(13) == previous.id && reply[22] == previous.state && reply[23] == previous.result);
        assert(reply[24] == previous.segment && reply[25] == previous.total);
    }
    else assert(at_u32(13) == id);
}

void submit_path(const Bytes &frame, uint8_t error = ERR_NONE)
{
    numbered(frame, ++task_id, error);
}

void submit(const Bytes &frame, uint8_t error = ERR_NONE)
{
    dispatch(frame);
    const uint8_t cmd = frame[1];
    assert(reply == Bytes({0xAA, 0xF2, 2, cmd, error, uint8_t(0xF2 ^ 2 ^ cmd ^ error), 0xFF}));
}

// At 1 MHz each axis has an independent interrupt every ARR + 1 ticks.
void advance_timers(unsigned frozen_axis)
{
    for (unsigned i = 0; i < 2; ++i)
    {
        if (i == frozen_axis) continue; // Suppress just this axis's timer interrupts.
        TIM_HandleTypeDef &timer = timers[i];
        uint32_t ticks = 1000;
        while (ticks >= timer.reload + 1U - timer.counter)
        {
            ticks -= timer.reload + 1U - timer.counter;
            timer.counter = 0;
            axes[i].ControlLoop();
        }
        timer.counter += ticks;
    }
}

void advance_ms(unsigned frozen_axis = 2U)
{
    advance_timers(frozen_axis);
    g_xyPlatform.ControlLoop(++now);
}

Point position()
{
    return {axes[0].GetPosition(), axes[1].GetPosition()};
}

bool near_point(Point p, Point target, float tolerance)
{
    return std::fabs(p.x - target.x) < tolerance && std::fabs(p.y - target.y) < tolerance;
}

bool settled()
{
    return g_xyPlatform.mode == PLATFORM_MODE_IDLE && !g_xyPlatform.PathActive() &&
           !g_xyPlatform.GetQueueCount() && !timers[0].compare && !timers[1].compare;
}

void finish_at(float x, float y)
{
    for (unsigned i = 0; i < 60000; ++i)
    {
        advance_ms();
        assert(g_xyPlatform.last_error == xy_platform::ERR_NONE);
        if (settled())
        {
            if (!near_point(position(), {x,y}, 0.002f))
                std::cerr << "Settled at " << position().x << "," << position().y << " expected " << x << "," << y << "\n";
            assert(near_point(position(), {x,y}, 0.002f));
            return;
        }
    }
    assert(false && "Motion did not settle within 60 simulated seconds");
}

Bytes vector_packet(uint8_t cmd, float x, float y)
{
    Bytes data;
    put_f32(data, x);
    put_f32(data, y);
    assert(cmd == CMD_MOVE_ABS || cmd == CMD_MOVE_REL);
    data.push_back(10);
    data.push_back(0);
    return packet(cmd, data);
}

static_assert(PLATFORM_MODE_IDLE == 0 && PLATFORM_MODE_MANUAL == 1 &&
              PLATFORM_MODE_FIND_HOME == 3 && PLATFORM_MODE_LINEAR_INTERPOLATION == 4 &&
              PLATFORM_MODE_CIRCULAR_INTERPOLATION == 5 && PLATFORM_MODE_CLOSED_LOOP == 6 &&
              PLATFORM_MODE_ERROR == 7, "F3 mode IDs must not shift after retiring 08");
static_assert(ERR_KEEPOUT_ZONE == 6 && ERR_QUEUE_FULL == 8 && ERR_INVALID_PARAM == 9 &&
              ERR_USB_DISCONNECT == 10 && ERR_BUSY_FAULT == 11, "Keep wire error numbers");

void reject_retired_08()
{
    dispatch(packet(CMD_QUERY_EXT_STATUS, {}));
    const Bytes status = reply;
    assert(status.size() == 27 && status[1] == 0xF1 && status[2] == 22 && !(status[22] & 4U));
    assert(bool(status[22] & 1U) == g_xyPlatform.is_homed);
    assert(bool(status[22] & 2U) == g_xyPlatform.fence_blocked);
    assert(bool(status[22] & 8U) == bool(g_xyPlatform.GetQueueCount()));
    const auto mode = g_xyPlatform.mode;
    const auto task = g_xyPlatform.LastTask();
    const auto stages = g_xyPlatform.HomingStages();
    // Legacy (-3, 4), zero vector and a payload containing an embedded STOP.
    for (const auto &data : {Bytes{0,0,0x40,0xC0, 0,0,0x80,0x40}, Bytes(8, 0),
                             Bytes{0xAA,6,0,6,0xFF,0,0,0}})
    {
        submit(packet(0x08, data), ERR_INVALID_PARAM);
        dispatch(packet(CMD_QUERY_EXT_STATUS, {}));
        assert(reply == status);
        const auto &after = g_xyPlatform.LastTask();
        assert(after.id == task.id && after.state == task.state && after.result == task.result);
        assert(after.segment == task.segment && after.total == task.total);
        assert(mode == g_xyPlatform.mode && stages == g_xyPlatform.HomingStages());
    }
}

// Inject valid competing commands between two timer ticks. Every rejection
// must leave the active operation, its parameters and both axes untouched.
void reject_competing_commands()
{
    const auto mode = g_xyPlatform.mode;
    assert(mode != PLATFORM_MODE_IDLE && mode != PLATFORM_MODE_ERROR);
    const auto task = g_xyPlatform.LastTask();
    const auto queued = g_xyPlatform.GetQueueCount();
    const auto home = g_xyPlatform.HomingStages();
    const float step = g_xyPlatform.inter_step, max_x = g_xyPlatform.soft_limit.max_x;
    const auto x_goal = axes[0].stepper.step_target_angle, y_goal = axes[1].stepper.step_target_angle;
    const auto x_vel = axes[0].stepper.step_target_velocity, y_vel = axes[1].stepper.step_target_velocity;

    submit(packet(CMD_HOME, {}), ERR_BUSY_FAULT);
    submit(vector_packet(CMD_MOVE_ABS, 100, 90), ERR_BUSY_FAULT);
    submit(vector_packet(CMD_MOVE_REL, 2, 1), ERR_BUSY_FAULT);
    submit(line, ERR_BUSY_FAULT);
    submit(arc, ERR_BUSY_FAULT);
    reject_retired_08();
    Bytes limits, config;
    for (float field : {0, 120, 0, 110}) put_f32(limits, field);
    for (float field : {20.0f, 150.0f, 0.05f}) put_f32(config, field);
    config.push_back(1);
    config.push_back(1);
    submit(packet(CMD_SET_SOFT_LIMIT, limits), ERR_BUSY_FAULT);
    submit(packet(CMD_SET_MOTION_CFG, config), ERR_BUSY_FAULT);
    submit(packet(CMD_CLEAR_ERROR, {}), ERR_BUSY_FAULT);
    numbered(circle, task_id + 1, ERR_BUSY_FAULT);
    assert(g_xyPlatform.ClosedLoopControl(70, 90) == ERR_BUSY_FAULT);

    dispatch(packet(CMD_QUERY_STATUS, {}));
    assert(reply.size() == 15 && reply[1] == CMD_STATUS_RESPONSE && reply[11] != PROTO_STATUS_IDLE);
    dispatch(packet(CMD_QUERY_EXT_STATUS, {}));
    assert(reply.size() == 27 && reply[1] == CMD_EXT_STATUS_RESPONSE && reply[23] == queued);
    assert(reply[19] != PROTO_STATUS_IDLE && reply[20] == ERR_NONE);
    control(CMD_QUERY_TASK);
    assert(at_u32(13) == task.id && reply[22] == task.state && reply[23] == task.result);
    assert(reply[24] == task.segment && reply[25] == task.total);
    assert(reply[26] == mode && reply[29] == home);
    assert(g_xyPlatform.inter_step == step && g_xyPlatform.soft_limit.max_x == max_x);
    assert(g_xyPlatform.max_vel == 60 && g_xyPlatform.acc == 500);
    assert(axes[0].stepper.step_target_angle == x_goal && axes[1].stepper.step_target_angle == y_goal);
    assert(axes[0].stepper.step_target_velocity == x_vel && axes[1].stepper.step_target_velocity == y_vel);
}

void single_commands()
{
    assert(!g_xyPlatform.is_homed);
    dispatch(packet(CMD_QUERY_TASK, {0,0,0,0}));
    assert(reply[21] == ERR_INVALID_PARAM && at_u32(17) == ++sequence);
    control(CMD_QUERY_TASK);
    assert(!at_u32(13) && !reply[22] && !reply[24] && !reply[25]);
    submit_path(circle, ERR_BUSY_FAULT);
    submit(line, ERR_BUSY_FAULT);
    reject_retired_08();
    finish_at(0, 0);
    g_xyPlatform.is_homed = true;
    reject_retired_08();
    for (unsigned ms = 0; ms < 300; ++ms) advance_ms();
    assert(settled() && g_xyPlatform.last_error == ERR_NONE && g_xyPlatform.is_homed);
    submit({0xAA,2,10, 0,0,0x20,0x41, 0,0,0xA0,0x41, 5,0,0x8D,0xFF});
    reject_competing_commands();
    finish_at(10, 20);
    // Less than 0.0005 mm still rounds up to one pulse. Simulate a platform
    // tick before the axis timer has had any opportunity to drive that step.
    const auto before = axes[0].stepper.GetCurrentStep();
    submit(vector_packet(CMD_MOVE_REL, 0.0004f, 0));
    g_xyPlatform.ControlLoop(++now);
    assert(g_xyPlatform.mode == PLATFORM_MODE_MANUAL && !axes[0].stepper.AtRest());
    reject_competing_commands();
    finish_at(10.000625f, 20);
    assert(axes[0].stepper.GetCurrentStep() == before + 1);
    submit(line, ERR_START_MISMATCH);
    submit(vector_packet(CMD_MOVE_REL, -0.000625f, 0));
    finish_at(10, 20);

    // A point clipped to a fence still owns the platform after F2(05/06).
    const auto saved = g_xyPlatform.soft_limit;
    auto limits = saved;
    limits.max_x = 11;
    g_xyPlatform.SetSoftLimits(limits);
    submit(vector_packet(CMD_MOVE_ABS, 20, 20), ERR_SOFT_LIMIT);
    reject_competing_commands();
    finish_at(11, 20);
    limits = saved;
    limits.keepout_enabled = true;
    limits.kx0 = 12; limits.kx1 = 18;
    limits.ky0 = 16; limits.ky1 = 24;
    g_xyPlatform.SetSoftLimits(limits);
    submit(vector_packet(CMD_MOVE_REL, 2, 0), ERR_KEEPOUT_ZONE);
    reject_competing_commands();
    finish_at(12, 20);
    g_xyPlatform.SetSoftLimits(saved);
    submit(vector_packet(CMD_MOVE_ABS, 10, 20));
    finish_at(10, 20);
    // The cached platform position must not override the actual axis pulses.
    g_xyPlatform.x_real = -10;
    g_xyPlatform.y_real = -20;
    submit(line);
    assert(g_xyPlatform.mode == PLATFORM_MODE_LINEAR_INTERPOLATION);
    assert(g_xyPlatform.x_target == 30 && g_xyPlatform.y_target == 40);
    reject_competing_commands();
    for (unsigned i = 0; i < 500; ++i) advance_ms();
    assert(g_xyPlatform.mode == PLATFORM_MODE_LINEAR_INTERPOLATION);
    assert(g_xyPlatform.x_real > 10 && g_xyPlatform.x_real < 30);
    assert(std::fabs(g_xyPlatform.y_real - g_xyPlatform.x_real - 10) < 0.25f);
    reject_competing_commands();
    assert(g_xyPlatform.GetQueueCount() == 0 && g_xyPlatform.mode == PLATFORM_MODE_LINEAR_INTERPOLATION);
    finish_at(30, 40);

    const auto x_goal = axes[0].stepper.step_target_angle;
    const auto y_goal = axes[1].stepper.step_target_angle;
    g_xyPlatform.x_real = 60;
    g_xyPlatform.y_real = 50;
    submit(arc, ERR_START_MISMATCH);
    submit(line, ERR_START_MISMATCH);
    assert(settled() && g_xyPlatform.last_error == ERR_NONE);
    assert(axes[0].stepper.step_target_angle == x_goal && axes[1].stepper.step_target_angle == y_goal);
    finish_at(30, 40);
    submit(vector_packet(CMD_MOVE_ABS, 60, 50));
    finish_at(60, 50);
    submit(arc);
    assert(g_xyPlatform.mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION);
    assert(g_xyPlatform.x_target == 50 && g_xyPlatform.y_target == 60);
    reject_competing_commands();
    for (unsigned i = 0; i < 15000 && g_xyPlatform.arc_accum_deg < 45; ++i) advance_ms();
    assert(g_xyPlatform.mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION);
    assert(std::fabs(g_xyPlatform.x_real - 57.07f) < 0.3f);
    assert(std::fabs(g_xyPlatform.y_real - 57.07f) < 0.3f);
    reject_competing_commands();
    assert(g_xyPlatform.GetQueueCount() == 0 && g_xyPlatform.mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION);
    finish_at(50, 60);

    submit(line, ERR_START_MISMATCH);
    submit(vector_packet(CMD_MOVE_ABS, 10, 20));
    reject_competing_commands();
    assert(g_xyPlatform.GetQueueCount() == 0);
    submit(stop);
    assert(g_xyPlatform.GetQueueCount() == 0);
    finish_at(50, 60);
}

void reject_at_rest(const Bytes &frame, PlatformError_t error)
{
    const Point before = position();
    submit_path(frame, error);
    assert(settled());
    for (unsigned i = 0; i < 100; ++i) advance_ms();
    assert(settled() && near_point(position(), before, 0.0001f));
    assert(g_xyPlatform.last_error == ERR_NONE || error == ERR_BUSY_FAULT);
}

void preflight()
{
    g_xyPlatform.is_homed = true;
    numbered(circle, 1, ERR_INVALID_PARAM, session + 1);
    numbered(circle, 0, ERR_INVALID_PARAM);
    numbered(circle, 1, ERR_INVALID_PARAM, session, 0);
    numbered(circle, 1, ERR_INVALID_PARAM, session, 101);
    assert(settled());
    reject_at_rest({}, ERR_INVALID_PARAM);
    reject_at_rest({4,1,2,3,4}, ERR_INVALID_PARAM);
    reject_at_rest(with_arc(lines({{149,100}}), {100,100}, 50, 0, 90, false), ERR_INVALID_PARAM);
    reject_at_rest(with_arc({}, {100,100}, 50, 0, 90, true), ERR_START_MISMATCH);
    reject_at_rest(with_arc(lines({{150,100}}), {100,100}, 50, 0, 361, true), ERR_INVALID_PARAM);
    reject_at_rest(lines({{100,100}, {10,10}, {200.001f,120}}), ERR_SOFT_LIMIT);
    reject_at_rest(with_point({{50,60}}), ERR_INVALID_PARAM);
    reject_at_rest(with_point({{100,100}, {10,10}, {200.001f,120}}), ERR_SOFT_LIMIT);
    reject_at_rest(with_point({{200.001f,60}, {50,60}}), ERR_SOFT_LIMIT);
    // Nominal geometry is continuous to 0.0005 mm, but the point rounds
    // to 60 and misses the next arc's start at X=60.00065. Reject atomically.
    reject_at_rest(with_arc(with_point({{60.00026f,60}}), {50.00065f,60}, 10, 0, 90, false),
                   ERR_INVALID_PARAM);
    Bytes repeated = with_point({{60,60},{80,60}});
    repeated[9] = PATH_MOVE_ABS;
    reject_at_rest(repeated, ERR_INVALID_PARAM);
    repeated[0] = PATH_LINE;
    reject_at_rest(repeated, ERR_INVALID_PARAM);

    const SoftLimitConfig_t saved = g_xyPlatform.soft_limit;
    SoftLimitConfig_t limits = saved;
    limits.max_x = 50.00045f;
    g_xyPlatform.SetSoftLimits(limits);
    // The nominal target is in bounds, its rounded step lies beyond max_x.
    reject_at_rest(with_point({{50.0004f,60},{49,60}}), ERR_SOFT_LIMIT);
    // Only the rounded X extremum at 0 degrees violates the configured fence.
    reject_at_rest(with_arc(with_point({{40.0004f,70}}), {40.0004f,60}, 10, 90, -90, true),
                   ERR_SOFT_LIMIT);
    limits = saved;
    limits.outer_enabled = false; // The physical table still ends at 200 mm.
    g_xyPlatform.SetSoftLimits(limits);
    reject_at_rest(round_trip(101), ERR_SOFT_LIMIT);
    // Endpoints are both valid. The interior extremum at 90 degrees is not.
    reject_at_rest(with_arc(lines({{120,190}}), {100,190}, 20, 0, 180, false), ERR_SOFT_LIMIT);
    limits = saved;
    limits.min_x = 40;
    g_xyPlatform.SetSoftLimits(limits);
    reject_at_rest(rectangle, ERR_SOFT_LIMIT); // Left edge at X=25.

    limits = saved;
    limits.keepout_enabled = true;
    // A direct straight segment misses this zone by several millimetres.
    // Independent X/Y acceleration can occupy its enclosing rectangle.
    limits.kx0 = 75; limits.kx1 = 76;
    limits.ky0 = 90; limits.ky1 = 91;
    g_xyPlatform.SetSoftLimits(limits);
    reject_at_rest(with_point({{150,100},{160,100}}), ERR_KEEPOUT_ZONE);
    // Test the approach from (50,60), a later edge and the arc independently.
    limits.kx0 = 104.9f; limits.kx1 = 105.1f;
    limits.ky0 = 81.9f; limits.ky1 = 82.1f;
    g_xyPlatform.SetSoftLimits(limits);
    reject_at_rest(circle, ERR_KEEPOUT_ZONE);
    limits.ky0 = 144.9f; limits.ky1 = 145.1f;
    g_xyPlatform.SetSoftLimits(limits);
    reject_at_rest(rectangle, ERR_KEEPOUT_ZONE);
    limits.kx0 = 99; limits.kx1 = 101;
    limits.ky0 = 149; limits.ky1 = 151;
    g_xyPlatform.SetSoftLimits(limits);
    reject_at_rest(circle, ERR_KEEPOUT_ZONE);
    g_xyPlatform.SetSoftLimits(saved);
}

void check_line(Point from, Point to, Point p)
{
    const float dx = to.x - from.x, dy = to.y - from.y;
    const float length = std::sqrt(dx*dx + dy*dy);
    const float x = p.x - from.x, y = p.y - from.y;
    const float along = (dx*x + dy*y) / length;
    assert(along >= -0.3f && along <= length + 0.3f);
    assert(std::fabs(dx*y - dy*x) <= 0.3f * length);
}

// Each case begins away from its first vertex. The queue holds the contour
// while the approach runs. Inspect actual step positions, not just targets.
void draw(const Bytes &frame, const std::vector<Point> &path, unsigned trace_id = 0)
{
    const bool round = frame == circle;
    const Point here = position();
    const float saved_step = g_xyPlatform.inter_step;
    submit_path(frame);
    const unsigned segments = round ? 1U : unsigned(path.size());
    assert(reply[22] == TASK_RUNNING && reply[24] == 1 && reply[25] == segments + 1);
    numbered(frame, task_id); // Request counter changes. Geometry and task ID match.
    numbered(frame == circle ? square : circle, task_id, ERR_INVALID_PARAM);
    numbered(frame, task_id - 1, ERR_INVALID_PARAM);
    numbered(frame, task_id, ERR_INVALID_PARAM, session, 11);
    Bytes changed = frame;
    changed.back() ^= 1;
    numbered(changed, task_id, ERR_INVALID_PARAM);
    reject_competing_commands();
    unsigned queued = segments;
    assert(g_xyPlatform.PathActive() && g_xyPlatform.GetQueueCount() == queued);
    assert(frame[0] == PATH_MOVE_ABS && g_xyPlatform.mode == PLATFORM_MODE_MANUAL);
    assert(reply[26] == 1);
    changed = frame;
    changed[0] = PATH_LINE;
    numbered(changed, task_id, ERR_INVALID_PARAM);
    bool interpolating = false;
    unsigned next_quadrant = 1;
    for (unsigned ms = 0; ms < 240000; ++ms)
    {
        advance_ms();
        const Point p = position();
        assert(g_xyPlatform.last_error == ERR_NONE);
        assert(p.x >= 0 && p.y >= 0 && p.x <= 200 && p.y <= 200);
        const unsigned leg = segments - queued;
        const Point end = path[leg % path.size()];
        if (leg && !interpolating && (g_xyPlatform.mode == PLATFORM_MODE_LINEAR_INTERPOLATION ||
                               g_xyPlatform.mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION))
        {
            reject_competing_commands();
            numbered(frame, task_id);
            assert(reply[22] == TASK_RUNNING && reply[24] == leg + 1);
        }
        if (trace_id && (ms % 50U == 0U || g_xyPlatform.GetQueueCount() != queued || settled()))
            std::cout << trace_id << ',' << ms << ',' << leg << ',' << p.x << ',' << p.y << '\n';
        if (round && queued == 0)
        {
            const float dx = p.x - 100, dy = p.y - 100;
            assert(std::fabs(std::sqrt(dx*dx + dy*dy) - 50) < 0.3f);
            if (g_xyPlatform.mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION)
            {
                assert(g_xyPlatform.clockwise);
                interpolating = true;
                if (next_quadrant < path.size() && near_point(p, path[next_quadrant], 0.3f))
                    ++next_quadrant;
            }
        }
        else
        {
            if (leg)
            {
                check_line(path[leg - 1], end, p);
                if (g_xyPlatform.mode == PLATFORM_MODE_LINEAR_INTERPOLATION) interpolating = true;
            }
            else
            {
                assert(p.x >= std::fmin(here.x, end.x) - 0.0005f && p.x <= std::fmax(here.x, end.x) + 0.0005f);
                assert(p.y >= std::fmin(here.y, end.y) - 0.0005f && p.y <= std::fmax(here.y, end.y) + 0.0005f);
                if (g_xyPlatform.GetQueueCount() == queued) assert(g_xyPlatform.mode == PLATFORM_MODE_MANUAL);
            }
        }
        if (g_xyPlatform.GetQueueCount() != queued)
        {
            assert(queued && g_xyPlatform.GetQueueCount() == queued - 1);
            assert((leg == 0 || interpolating) && near_point(p, end, 0.0005f));
            assert(axes[0].stepper.AtRest() && axes[1].stepper.AtRest());
            assert(g_xyPlatform.mode == (round ? PLATFORM_MODE_CIRCULAR_INTERPOLATION
                                              : PLATFORM_MODE_LINEAR_INTERPOLATION));
            interpolating = false;
            --queued;
            reject_competing_commands(); // Includes last leg, when queue_used is zero.
            control(CMD_QUERY_TASK);
            assert(reply[24] == segments + 1 - queued && reply[22] == TASK_RUNNING);
        }
        if (settled())
        {
            assert(!queued && interpolating && g_xyPlatform.is_homed);
            assert(!round || next_quadrant == path.size());
            assert(near_point(p, path.front(), 0.002f));
            assert(g_xyPlatform.inter_step == saved_step);
            control(CMD_QUERY_TASK);
            assert(reply[22] == TASK_COMPLETED && reply[23] == 0 && reply[24] == reply[25]);
            numbered(frame, task_id);
            assert(reply[22] == TASK_COMPLETED && settled());
            return;
        }
    }
    assert(false && "Path did not close within 240 simulated seconds");
}

// Trace the circle, rectangle, triangle and rotated rectangle in the user guide. Start each
// independent example at the origin so its positioning record is visible.
void run_trace()
{
    g_xyPlatform.is_homed = true;
    std::cout << "id,time_ms,segment,x_mm,y_mm\n";
    draw(circle, {{150,100}, {100,50}, {50,100}, {100,150}}, 1);
    auto polygon = [](unsigned id, std::initializer_list<Point> closed) {
        submit(vector_packet(CMD_MOVE_ABS, 0, 0));
        finish_at(0, 0);
        draw(with_point(closed), std::vector<Point>(closed.begin(), closed.end() - 1), id);
    };
    // Place the centroid at (100, 100), then round each coordinate to 0.01 mm.
    polygon(2, {{60,75}, {140,75}, {140,125}, {60,125}, {60,75}});
    polygon(3, {{73.33f,86.67f}, {133.33f,86.67f}, {93.33f,126.67f}, {73.33f,86.67f}});
    polygon(4, {{88,66}, {136,102}, {112,134}, {64,98}, {88,66}});
}

void abort_path(bool disconnect)
{
    // A second triangle starts exactly at the last triangle's right-hand
    // vertex. The rectangle, in contrast, requires a new approach.
    submit_path(disconnect ? rectangle : triangle);
    const unsigned queued = disconnect ? 4U : 2U;
    for (unsigned i = 0; i < 500; ++i) advance_ms();
    assert(g_xyPlatform.PathActive() && g_xyPlatform.GetQueueCount() == queued);
    assert(g_xyPlatform.mode == (disconnect ? PLATFORM_MODE_MANUAL : PLATFORM_MODE_LINEAR_INTERPOLATION));
    const auto status = disconnect ? PROTO_STATUS_MOVING : PROTO_STATUS_INTERPOLATING;
    submit_path(circle, ERR_BUSY_FAULT);
    submit(line, ERR_BUSY_FAULT);
    submit(arc, ERR_BUSY_FAULT);
    submit({0xAA,1,0,1,0xFF}, ERR_BUSY_FAULT);
    submit({0xAA,0x0B,0,0x0B,0xFF}, ERR_BUSY_FAULT);
    dispatch({0xAA,7,0,7,0xFF});
    assert(reply.size() == 15 && reply[1] == CMD_STATUS_RESPONSE);
    assert(reply[11] == status && reply[12] == ERR_NONE);
    dispatch({0xAA,0x0C,0,0x0C,0xFF});
    assert(reply.size() == 27 && reply[1] == CMD_EXT_STATUS_RESPONSE);
    assert(reply[19] == status && reply[23] == queued);
    assert(g_xyPlatform.PathActive() && g_xyPlatform.GetQueueCount() == queued);
    const Point before = position();
    if (disconnect)
    {
        const auto generation = usb_link_generation();
        usb_notify_disconnect_from_isr();
        assert(usb_link_generation() != generation);
        numbered(circle, task_id + 1, ERR_USB_DISCONNECT);
        assert(usb_consume_disconnect_flag() && !usb_consume_disconnect_flag());
        g_xyPlatform.HandleUsbDisconnect();
        assert(g_xyPlatform.last_error == ERR_USB_DISCONNECT);
    }
    else submit(stop);
    assert(settled() && !g_xyPlatform.is_homed);
    control(CMD_QUERY_TASK);
    assert(reply[22] == TASK_INTERRUPTED && reply[23] == (disconnect ? ERR_USB_DISCONNECT : ERR_NONE));
    assert(reply[24] == 1 && reply[25] == queued + 1);
    numbered(disconnect ? rectangle : triangle, task_id - 1);
    assert(reply[22] == TASK_INTERRUPTED && settled());
    for (unsigned i = 0; i < 1000; ++i) advance_ms();
    assert(settled() && near_point(position(), before, 0.0001f));
    submit({0xAA,0x0B,0,0x0B,0xFF});
    reject_at_rest(circle, ERR_BUSY_FAULT); // Clearing an error cannot substitute for homing.
}

void finish_homing()
{
    // Pulse the two lower switches on the fast seek and on the slow return.
    for (int cycle = 0; cycle < 2; ++cycle)
    {
        for (unsigned ms = 0; ms < 4000 && axes[0].GetVelocity() >= -1; ++ms) advance_ms();
        assert(axes[0].GetVelocity() < -1 && axes[1].GetVelocity() < -1);
        reject_retired_08();
        // Both internal axes still use velocity mode, with real F1 feedback.
        float vx, vy;
        std::memcpy(&vx, reply.data() + 11, sizeof(vx));
        std::memcpy(&vy, reply.data() + 15, sizeof(vy));
        assert(vx == axes[0].GetVelocity() && vy == axes[1].GetVelocity());
        control(CMD_QUERY_TASK);
        assert(reply[26] == 3 && reply[27] == 1 && reply[28] == 1);
        switches = 1 | 4;
        for (unsigned ms = 0; ms < 10; ++ms) advance_ms();
        switches = 0;
        reject_competing_commands();
    }
    finish_at(0, 0);
    assert(g_xyPlatform.is_homed);
}

void home_ticks(uint16_t inputs, unsigned ms)
{
    switches = inputs;
    for (unsigned i = 0; i < ms; ++i) advance_ms();
}

unsigned home_stage(unsigned axis)
{
    return (g_xyPlatform.HomingStages() >> (4U * axis)) & 15U;
}

void check_home_fault(uint8_t error)
{
    if (g_xyPlatform.last_error != error)
        std::cerr << "Expected home error " << unsigned(error) << ", got "
                  << unsigned(g_xyPlatform.last_error) << " at " << position().x << ',' << position().y << '\n';
    assert(g_xyPlatform.mode == PLATFORM_MODE_ERROR && !g_xyPlatform.is_homed);
    assert(!g_xyPlatform.PathActive() && !g_xyPlatform.GetQueueCount());
    assert(axes[0].stepper.AtRest() && axes[1].stepper.AtRest());
    assert(!timers[0].compare && !timers[1].compare);
    control(CMD_QUERY_TASK);
    assert(reply[26] == 7 && reply[29] == 0);
    const auto check_status = [error]() {
        dispatch(packet(CMD_QUERY_EXT_STATUS, {}));
        assert(reply.size() == 27 && reply[1] == 0xF1);
        assert(!at_u32(11) && !at_u32(15)); // Both reported speeds are zero.
        assert(reply[19] == 0xFF && reply[20] == error && reply[21] == switches);
        assert(!(reply[22] & 1U) && reply[23] == 0);
    };
    check_status();
    const Point stopped = position();
    home_ticks(0, 10);
    submit(packet(CMD_HOME, {}), ERR_BUSY_FAULT);
    check_status(); // Raw inputs cleared, but the fault is still latched.
    assert(near_point(position(), stopped, 0.0001f));
    submit(packet(CMD_CLEAR_ERROR, {}));
    assert(settled() && !g_xyPlatform.is_homed && g_xyPlatform.last_error == ERR_NONE);
    submit(vector_packet(CMD_MOVE_ABS, 10, 10), ERR_BUSY_FAULT);
}

void release_and_seek_slow(unsigned axis)
{
    switches = 0;
    for (unsigned i = 0; i < 3000 && home_stage(axis) == HOME_STAGE_RETRACT; ++i) advance_ms();
    assert(home_stage(axis) == HOME_STAGE_SEEK_SLOW);
    // Reversing while the axis is still moving towards +8 mm can overrun the target.
    assert(axes[axis].stepper.GetCurrentStep() == axes[axis].StepsForPosition(8));
    assert(axes[axis].GetVelocity() == 0.0f);
    home_ticks(0, 80);
}

// Drive the selected axis into a given stage using only switch inputs. During
// a long fast seek, finish the other axis so it cannot trip the same guard first.
void enter_home_stage(unsigned axis, unsigned stage)
{
    const unsigned moving = stage == HOME_STAGE_SEEK_FAST ? 1U - axis : axis;
    const uint16_t low = 1U << (2U * moving);
    switches = stage == HOME_STAGE_BACKOFF_INIT ? low : 0;
    submit(packet(CMD_HOME, {}));
    home_ticks(switches, 80);
    if (stage == HOME_STAGE_BACKOFF_INIT) return;
    assert(home_stage(moving) == HOME_STAGE_SEEK_FAST);
    home_ticks(low, 5);
    assert(home_stage(moving) == HOME_STAGE_RETRACT);
    if (stage == HOME_STAGE_RETRACT) return;
    release_and_seek_slow(moving);
    if (stage == HOME_STAGE_SEEK_SLOW) return;
    home_ticks(low, 5);
    assert(home_stage(moving) == HOME_STAGE_OFFSET_ZERO);
    if (stage == HOME_STAGE_OFFSET_ZERO) return;
    switches = 0;
    for (unsigned i = 0; i < 3000 && home_stage(moving) == HOME_STAGE_OFFSET_ZERO; ++i) advance_ms();
    assert(home_stage(moving) == HOME_STAGE_DONE && !g_xyPlatform.is_homed);
}

// Keep making pulse progress so only the total stage deadline can fire.
// Compare slow travel from the start against slowing down after one extension.
uint32_t retract_deadline(bool extend)
{
    enter_home_stage(0, HOME_STAGE_SEEK_FAST); // Y has already finished.
    home_ticks(1, 5);
    assert(home_stage(0) == HOME_STAGE_RETRACT);
    const uint32_t began = now;
    while (g_xyPlatform.mode == PLATFORM_MODE_FIND_HOME && now - began < 40000U)
    {
        const bool throttled = !extend || axes[0].GetPosition() >= 9.0f;
        advance_ms(throttled && (now - began) % 50U ? 0U : 2U);
    }
    const uint32_t elapsed = now - began;
    const float x = axes[0].GetPosition();
    assert(elapsed > 2000U && elapsed < 40000U);
    assert(extend ? x >= 9.0f : (x > 0.0f && x < 8.0f));
    check_home_fault(0x28);
    return elapsed;
}

// Change the inputs between the final pulse and the platform's first sample.
// For four samples the axis must stay put without reporting success or failure.
void switch_at_stop(unsigned axis, int64_t target, uint16_t inputs)
{
    for (unsigned i = 0; i < 10000; ++i)
    {
        advance_timers(2U);
        const bool stopped = axes[axis].stepper.AtRest();
        if (stopped) switches = inputs;
        g_xyPlatform.ControlLoop(++now);
        assert(g_xyPlatform.mode == PLATFORM_MODE_FIND_HOME);
        if (!stopped) continue;
        home_ticks(inputs, 3);
        assert(!g_xyPlatform.is_homed && g_xyPlatform.mode == PLATFORM_MODE_FIND_HOME);
        assert(axes[axis].stepper.GetCurrentStep() == target && !timers[axis].compare);
        advance_ms();
        return;
    }
    assert(false && "Homing axis did not reach the pulse boundary");
}

void home_boundaries()
{
    g_xyPlatform.MotionConfig(-1, -1, 60, 10);
    assert(g_xyPlatform.acc == 10);
    auto &x = axes[0];
    const int64_t start = x.stepper.GetCurrentStep();
    enter_home_stage(0, HOME_STAGE_BACKOFF_INIT);
    for (unsigned i = 0; i < 3000 && x.stepper.GetCurrentStep() < start + x.StepsForPosition(9); ++i)
        advance_ms();
    assert(home_stage(0) == HOME_STAGE_BACKOFF_INIT && x.GetVelocity() > 7.0f);
    switches = 0;
    for (unsigned i = 0; i < 6000 && g_xyPlatform.mode == PLATFORM_MODE_FIND_HOME; ++i)
    {
        advance_ms();
        assert(x.stepper.GetCurrentStep() <= start + x.StepsForPosition(10));
    }
    assert(x.stepper.GetCurrentStep() == start - x.StepsForPosition(2));
    check_home_fault(0x22);

    // The input changes exactly at the hard stops of all three velocity stages.
    const int64_t retry = x.stepper.GetCurrentStep();
    enter_home_stage(0, HOME_STAGE_BACKOFF_INIT);
    switch_at_stop(0, retry + x.StepsForPosition(10), 0);
    assert(home_stage(0) == HOME_STAGE_SEEK_FAST);
    switch_at_stop(0, retry - x.StepsForPosition(2), 1);
    assert(home_stage(0) == HOME_STAGE_RETRACT);
    release_and_seek_slow(0);
    switch_at_stop(0, x.StepsForPosition(-2), 1);
    assert(home_stage(0) == HOME_STAGE_OFFSET_ZERO);
    submit(stop);
    home_ticks(0, 5);
    g_xyPlatform.MotionConfig(-1, -1, 60, 500);

    // X finished before Y. A new X input on Y's last step must block "homed".
    for (uint16_t input : {1, 2})
    {
        enter_home_stage(0, HOME_STAGE_DONE);
        home_ticks(4, 5);
        release_and_seek_slow(1);
        home_ticks(4, 5);
        assert(home_stage(1) == HOME_STAGE_OFFSET_ZERO);
        switches = 0;
        switch_at_stop(1, 0, input);
        check_home_fault(input == 1 ? 0x25 : 0x02);
    }
}

void homing_guards()
{
    const Bytes home = packet(CMD_HOME, {});
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        const uint8_t base = axis ? 0x30 : 0x20;
        const uint16_t low = 1U << (2U * axis), high = low << 1;
        for (bool both : {false, true})
        {
            const uint8_t error = both ? base : (axis ? 0x04 : 0x02);
            const uint16_t inputs = both ? (low | high) : high;
            const Point before = position();
            switches = inputs;
            submit(home, error); // Raw inputs must reject the request before the first tick.
            check_home_fault(error);
            assert(near_point(position(), before, 0.0001f));

            submit(home);
            home_ticks(0, 80);
            home_ticks(inputs, 4);
            assert(g_xyPlatform.HomingStages() == 0x22 && timers[0].compare && timers[1].compare);
            advance_ms();
            check_home_fault(error);
        }

        // Low nibbles 1..5 are distance or release faults, 6..A are the
        // corresponding timeouts. A completed axis is still monitored.
        for (unsigned stage = HOME_STAGE_BACKOFF_INIT; stage <= HOME_STAGE_DONE; ++stage)
        {
            for (bool frozen : {false, true})
            {
                if (frozen && stage == HOME_STAGE_DONE) continue;
                if (frozen && stage == HOME_STAGE_BACKOFF_INIT) now = UINT32_MAX - 100U;
                const float initial = axes[axis].GetPosition();
                enter_home_stage(axis, stage);
                assert(home_stage(axis) == stage);
                if (stage == HOME_STAGE_DONE)
                {
                    home_ticks(low, 4);
                    assert(home_stage(axis) == HOME_STAGE_DONE);
                }
                if (frozen && stage == HOME_STAGE_OFFSET_ZERO) home_ticks(0, 20);
                const uint32_t began = now;
                while (g_xyPlatform.mode == PLATFORM_MODE_FIND_HOME && now - began < 40000U)
                    advance_ms(frozen ? axis : 2U);
                if (frozen) assert(now - began >= 1900U && now - began <= 2100U);
                const float pos = axes[axis].GetPosition();
                const uint8_t code = uint8_t(base + (stage == HOME_STAGE_DONE ? 5U : stage)
                                            + (frozen ? 5U : 0U));
                check_home_fault(code);
                if (frozen) continue;
                if (stage == HOME_STAGE_BACKOFF_INIT) assert(std::fabs(pos - initial - 10) < 0.03f);
                if (stage == HOME_STAGE_SEEK_FAST) assert(std::fabs(pos - initial + 212) < 0.03f);
                if (stage == HOME_STAGE_RETRACT) assert(std::fabs(pos - 30) < 0.03f);
                if (stage == HOME_STAGE_SEEK_SLOW) assert(std::fabs(pos + 2) < 0.03f);
                if (stage >= HOME_STAGE_OFFSET_ZERO) assert(std::fabs(pos) < 0.001f);
            }
        }
    }

    const uint32_t deadline = retract_deadline(false);
    assert(retract_deadline(true) == deadline);
    home_boundaries();

    // Retry after clearing the last fault. X starts on its lower switch,
    // Y seeks normally. Cross a tick wrap and ignore a brief switch dropout.
    now = UINT32_MAX - 40U;
    switches = 1;
    submit(home);
    home_ticks(1, 80);
    control(CMD_QUERY_TASK);
    assert(reply[26] == 3 && reply[29] == 0x21);
    assert(axes[0].GetVelocity() > 0 && axes[1].GetVelocity() < 0);
    home_ticks(0, 4);
    home_ticks(1, 5);
    home_ticks(0, 4);
    assert(g_xyPlatform.HomingStages() == 0x21);
    advance_ms();
    assert(g_xyPlatform.HomingStages() == 0x22);
    finish_homing();
    submit(stop);
}

void home_and_usb()
{
    submit_path(square, ERR_BUSY_FAULT);
    assert(settled() && !g_xyPlatform.is_homed);
    submit({0xAA,1,0,1,0xFF});
    control(CMD_QUERY_TASK);
    assert(reply[26] == PLATFORM_MODE_FIND_HOME && reply[29] == 0x22);
    submit_path(square, ERR_BUSY_FAULT);
    reject_competing_commands();
    finish_homing();
    // Bad checksum or incomplete request cannot start the table.
    uint8_t cmd, length, *payload;
    Bytes payload_bytes;
    put_u32(payload_bytes, session);
    put_u32(payload_bytes, ++request_id);
    const Bytes tail = path_tail(square, task_id + 1, 10);
    payload_bytes.insert(payload_bytes.end(), tail.begin(), tail.end());
    const Bytes full = packet(CMD_SUBMIT_PATH, payload_bytes);
    assert(full.size() == 64);
    Bytes broken = full;
    broken[8] ^= 1;
    assert(usb_stream_step(broken.data(), uint16_t(broken.size()), &cmd, &payload, &length)
           == broken.size() && !payload);
    for (uint16_t n = 0; n < full.size(); ++n)
        assert(!usb_stream_step(full.data(), n, &cmd, &payload, &length) && !payload);
    assert(settled());
    submit_path(square);
    assert(g_xyPlatform.PathActive() && g_xyPlatform.GetQueueCount() == 4);
    submit_path(square, ERR_BUSY_FAULT);
    assert(g_xyPlatform.GetQueueCount() == 4);
    // A physical upper limit during approach cancels all remaining sides.
    for (unsigned i = 0; i < 100; ++i) advance_ms();
    switches = 2;
    for (unsigned i = 0; i < 50; ++i) advance_ms();
    assert(g_xyPlatform.mode == PLATFORM_MODE_ERROR && g_xyPlatform.last_error == ERR_LIMIT_X_MAX);
    reject_retired_08();
    assert(!g_xyPlatform.PathActive() && !g_xyPlatform.GetQueueCount() && !g_xyPlatform.is_homed);
    control(CMD_QUERY_TASK);
    assert(reply[22] == TASK_FAULT && reply[23] == ERR_LIMIT_X_MAX);
    switches = 0;
    submit({0xAA,0x0B,0,0x0B,0xFF});
    g_xyPlatform.is_homed = true;
    control(CMD_QUERY_TASK);
    assert(reply[22] == TASK_FAULT && reply[23] == ERR_LIMIT_X_MAX);
    submit_path(square);
    for (unsigned ms = 0; ms < 180000 && !settled(); ++ms) advance_ms();
    assert(settled() && near_point(position(), {150,50}, 0.002f));
    for (unsigned ms = 0; ms < 1000; ++ms) advance_ms();
    assert(settled()); // no repeat of latest or of the previously rejected frame
}

void partial_arcs()
{
    // Only the upper semicircle crosses the forbidden rectangle.
    const auto saved = g_xyPlatform.soft_limit;
    auto limits = saved;
    limits.keepout_enabled = true;
    limits.kx0 = 99.98f; limits.kx1 = 100.02f;
    limits.ky0 = 119.99f; limits.ky1 = 120.01f;
    g_xyPlatform.SetSoftLimits(limits);
    const Bytes approach = lines({{120,100}});
    reject_at_rest(with_arc(approach, {100,100}, 20, 0, 180, false), ERR_KEEPOUT_ZONE);
    submit_path(with_arc(approach, {100,100}, 20, 0, 180, true));
    finish_at(80,100);
    assert(g_xyPlatform.arc_accum_deg > 179);
    g_xyPlatform.SetSoftLimits(saved);

    // A single counter-clockwise arc may start at the current position.
    submit_path(with_arc({}, {80,90}, 10, 90, 180, false));
    finish_at(70,90);
    assert(!g_xyPlatform.clockwise && g_xyPlatform.arc_accum_deg > 89);
    // Both arcs share this start point. A short reverse sweep must not turn
    // into a full circle just because the numeric angle difference is 359.95.
    submit_path(with_arc({}, {60,90}, 10, 0, 359.95f, true));
    finish_at(70,89.99127f);
    assert(g_xyPlatform.arc_total_deg < 0.051f);
    // Tangent full circle with its center on the table is legal.
    submit_path(with_arc(lines({{20,10}}), {10,10}, 10, 0, 360, false));
    finish_at(20,10);
    assert(!g_xyPlatform.clockwise && g_xyPlatform.arc_accum_deg > 359);
    // Two consecutive arcs fit in 58 payload bytes, with no implicit reposition.
    submit_path(with_arc(with_arc({}, {10,10}, 10, 0, 90, false), {10,10}, 10, 90, 180, false));
    finish_at(0,10);
    assert(g_xyPlatform.LastTask().segment == 2);
    // An untraversed part of the circle may leave the table. Both tangent
    // and oblique endpoints on its edges must still be accepted exactly.
    // Xc + R exceeds 200 by one float ULP of Xc, hidden by rounding at 200.
    const float xc = 50.000003814697265625f;
    assert(xc + 150.0f == 200.0f);
    reject_at_rest(with_arc(lines({{199.79443f,107.850395f}}), {xc,100}, 150, 3, 0, true),
                   ERR_SOFT_LIMIT);
    const Bytes top = lines({{50,200}});
    reject_at_rest(with_arc(top, {50,100}, 100, 90, 120.00001f, false), ERR_SOFT_LIMIT);
    submit_path(with_arc(top, {50,100}, 100, 90, 120, false));
    finish_at(0,186.60254f);
    assert(g_xyPlatform.LastTask().state == TASK_COMPLETED && position().x == 0.0f);
    // Mirror this at the opposite edge, with a negative start angle.
    submit_path(with_arc(lines({{150,0}}), {150,100}, 100, -90, -60, false));
    finish_at(200,13.39746f);
    assert(g_xyPlatform.LastTask().state == TASK_COMPLETED && position().x == 200.0f);
    // Arc followed by an open line, preserving the actual end point.
    Bytes mixed = with_arc(lines({{15,10}}), {10,10}, 5, 0, 90, false);
    const Bytes end = lines({{25,25}});
    mixed.insert(mixed.end(), end.begin(), end.end());
    submit_path(mixed);
    finish_at(25,25);
}

void check_radii()
{
    for (uint16_t a : {20, 23, 101, 334, 1234, 2357, 9999, 10000})
    {
        const float radius = a * 0.01f;
        submit_path(round_trip(radius));
        for (unsigned ms = 0; ms < 240000 && !settled() && g_xyPlatform.mode != PLATFORM_MODE_ERROR; ++ms)
            advance_ms();
        if (!settled() || g_xyPlatform.arc_accum_deg < 354.9f)
            std::cerr << "R=" << radius << " at " << position().x << "," << position().y
                      << " angle=" << g_xyPlatform.arc_accum_deg << " err=" << g_xyPlatform.last_error << "\n";
        assert(settled() && g_xyPlatform.arc_accum_deg > 354.9f);
        assert(near_point(position(), {100 + radius, 100}, 0.002f));
    }
}

void small_segments()
{
    const float saved = g_xyPlatform.inter_step;
    const Point vertices[] = {{100.1f,99.942265f},{99.9f,99.942265f},
                              {100.f,100.11547f},{100.1f,99.942265f}};
    submit_path(with_point({vertices[0],vertices[1],vertices[2],vertices[3]}));
    assert(g_xyPlatform.LastTask().total == 4);
    assert(std::fabs(g_xyPlatform.inter_step - 0.02f) < 0.00001f);
    for (unsigned leg = 0; leg < 4; ++leg)
    {
        for (unsigned ms = 0; ms < 30000 && g_xyPlatform.PathActive() &&
             g_xyPlatform.LastTask().segment == leg + 1; ++ms)
        {
            advance_ms();
            assert(g_xyPlatform.last_error == ERR_NONE);
            if (leg)
            {
                const Point a = vertices[leg-1], b = vertices[leg], p = position();
                const float cross = (b.x-a.x)*(p.y-a.y) - (b.y-a.y)*(p.x-a.x);
                assert(std::fabs(cross) / 0.2f < 0.03f);
            }
        }
        assert(near_point(position(),vertices[leg],0.0005f));
    }
    assert(settled() && g_xyPlatform.inter_step == saved);
    submit_path(lines({{100.1f,100.142265f}}));
    assert(std::fabs(g_xyPlatform.inter_step - 0.02f) < 0.00001f);
    finish_at(100.1f,100.142265f);
    // A short lead-in does not constrain the following long line.
    submit_path(lines({{100.1f,100.242265f},{110.f,100.242265f}}));
    assert(g_xyPlatform.inter_step == 0.1f);
    finish_at(110.f,100.242265f);
    assert(g_xyPlatform.inter_step == saved);
}

void explicit_start()
{
    submit(vector_packet(CMD_MOVE_ABS, 50, 60));
    finish_at(50, 60);
    // The first 02 is already at this pulse. The first enabled target must
    // be on the contour, never a redundant return to the start.
    const auto x_step = axes[0].stepper.GetCurrentStep();
    const auto y_step = axes[1].stepper.GetCurrentStep();
    submit_path(with_point({{50.0002f,60},{51,60}}));
    assert(reply[24] == 1 && reply[25] == 1 && reply[26] == 4);
    assert(!g_xyPlatform.GetQueueCount() && g_xyPlatform.x_target == 51);
    assert(axes[0].stepper.step_target_angle == x_step && axes[1].stepper.step_target_angle == y_step);
    advance_ms();
    assert(axes[0].stepper.step_target_angle > x_step);
    finish_at(51,60);

    // Legacy 04-only first leg remains an interpolation. A zero-length
    // initial 04 is still elided when more records follow.
    submit_path(lines({{51,60},{50,60}}));
    assert(reply[25] == 1 && reply[26] == 4);
    finish_at(50,60);
    submit_path(lines({{52,61},{50,60}}));
    assert(reply[25] == 2 && reply[26] == 4);
    finish_at(50,60);

    // 0.0004 mm is smaller than the continuity tolerance but rounds up
    // to one full pulse. The controller must wait for its timer interrupt.
    submit_path(with_point({{50.0004f,60},{51,60}}));
    assert(reply[25] == 2 && reply[26] == 1 && g_xyPlatform.GetQueueCount() == 1);
    g_xyPlatform.ControlLoop(++now);
    assert(g_xyPlatform.mode == PLATFORM_MODE_MANUAL && !axes[0].stepper.AtRest());
    for (unsigned ms = 0; ms < 1000 && g_xyPlatform.mode == PLATFORM_MODE_MANUAL; ++ms)
        advance_ms();
    assert(g_xyPlatform.mode == PLATFORM_MODE_LINEAR_INTERPOLATION);
    assert(axes[0].stepper.GetCurrentStep() == x_step + 1 && axes[0].stepper.AtRest());
    assert(axes[1].stepper.GetCurrentStep() == y_step && axes[1].stepper.AtRest());
    finish_at(51,60);

    // Direct start of an arc from the existing position, including a
    // very small circle near the minimum supported radius.
    const Bytes skip = with_arc(with_point({{51,60}}), {50,60}, 1, 0, 90, false);
    submit_path(skip);
    assert(reply[25] == 1 && reply[26] == 5 && !g_xyPlatform.GetQueueCount());
    finish_at(50,61);
    submit_path(round_trip(0.0501f));
    finish_at(100.0501f,100);
    assert(g_xyPlatform.arc_accum_deg >= 354.9f);
    Bytes standalone = with_arc({}, {100,100}, 0.0501f, 0, 360, true);
    standalone.erase(standalone.begin());
    standalone.push_back(10);
    standalone.push_back(0);
    submit(packet(CMD_ARC_INTERP, standalone));
    assert(g_xyPlatform.mode == PLATFORM_MODE_CIRCULAR_INTERPOLATION);
    finish_at(100.0501f,100);
    assert(g_xyPlatform.arc_accum_deg >= 354.9f);

    const Bytes tiny = with_arc({}, {100,100}, 0.0501f, 0, 0.02f, false);
    submit_path(tiny);
    assert(reply[26] == 5);
    finish_at(100.0501f,100);
    assert(g_xyPlatform.arc_total_deg < 0.03f);

    // Simulate a stale hardware target at the handoff. The next segment
    // must fail at its own start check, not command a corrective move.
    const Point before = position();
    const Bytes bad = with_point({{103,105},{106,106}});
    submit_path(bad);
    assert(reply[25] == 2 && reply[26] == 1);
    g_xyPlatform.x_target = before.x;
    g_xyPlatform.y_target = before.y;
    axes[0].SetTargetPosition(before.x);
    axes[1].SetTargetPosition(before.y);
    g_xyPlatform.ControlLoop(++now);
    assert(g_xyPlatform.mode == PLATFORM_MODE_ERROR && !g_xyPlatform.GetQueueCount());
    assert(!g_xyPlatform.is_homed && g_xyPlatform.last_error == ERR_START_MISMATCH);
    control(CMD_QUERY_TASK);
    assert(reply[22] == TASK_FAULT && reply[23] == 0x0C && reply[24] == 2 && reply[25] == 2);
    assert(!timers[0].compare && !timers[1].compare && near_point(position(), before, 0.0001f));
    numbered(bad, task_id);
    assert(reply[22] == TASK_FAULT && reply[23] == 0x0C);
    submit(packet(CMD_CLEAR_ERROR, {}));
    g_xyPlatform.is_homed = true;
}

void verify_boundaries()
{
    reject_at_rest(lines({{100,100},{100,200.001f}}), ERR_SOFT_LIMIT);
    submit_path(lines({{200,91.605f},{0,91.605f},{0,108.395f},{200,108.395f},{200,91.605f}}));
    for (unsigned ms = 0; ms < 180000 && !settled(); ++ms) advance_ms();
    assert(settled() && near_point(position(), {200,91.605f}, 0.002f));
    submit_path(lines({{186.6f,50.00147f},{13.4f,50.00147f},{100,199.997f},{186.6f,50.00147f}}));
    for (unsigned ms = 0; ms < 180000 && !settled(); ++ms) advance_ms();
    assert(settled() && near_point(position(), {186.6f,50.00147f}, 0.002f));

    // A legacy 04 needs an explicit 02 to reach its stated start.
    submit(line, ERR_START_MISMATCH);
    submit(vector_packet(CMD_MOVE_ABS, 10, 20));
    finish_at(10, 20);
    submit(line);
    reject_competing_commands();
    finish_at(30, 40);
    submit_path(square);
    // Suppress pulse interrupts to exercise the motion progress watchdog.
    for (unsigned ms = 0; ms < 2100; ++ms) g_xyPlatform.ControlLoop(++now);
    assert(g_xyPlatform.mode == PLATFORM_MODE_ERROR && !g_xyPlatform.PathActive());
    assert(!g_xyPlatform.GetQueueCount() && !g_xyPlatform.is_homed);
    assert(!timers[0].compare && !timers[1].compare);
}
// Offline protocol bridge for host/tests/test_path_interop.py. Each complete
// hex frame is handled normally, then virtual time advances to the next stop.
void run_frames()
{
    g_xyPlatform.is_homed = true;
    std::string hex;
    while (std::cin >> hex)
    {
        assert(hex.size() % 2 == 0 && hex.size() <= 2 * (USB_FRAME_MAX_DATA_LEN + 5));
        Bytes incoming;
        for (size_t i = 0; i < hex.size(); i += 2)
            incoming.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
        dispatch(incoming);
        for (auto byte : reply) std::printf("%02X", unsigned(byte));
        std::puts("");
        // A homing fault also terminates motion. Keep serving F0/F1 and clear-error.
        for (unsigned n = 0; n < 240000 && !settled() &&
             g_xyPlatform.mode != PLATFORM_MODE_ERROR; ++n) advance_ms();
        assert(settled() || (g_xyPlatform.mode == PLATFORM_MODE_ERROR &&
               axes[0].stepper.AtRest() && axes[1].stepper.AtRest() &&
               !g_xyPlatform.is_homed && !g_xyPlatform.GetQueueCount()));
    }
}
} // namespace

int main(int argc, char **argv)
{
    usb_set_boot_session(session);
    g_xyPlatform.MotionConfig(-1, -1, 60, 500);
    if (argc == 2 && std::strcmp(argv[1], "--trace") == 0)
    {
        run_trace();
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "--frames") == 0)
    {
        run_frames();
        return 0;
    }
    single_commands();
    preflight();
    g_xyPlatform.SetInterpolationStep(0.4f);
    draw(circle, {{150,100}, {100,50}, {50,100}, {100,150}});
    draw(rectangle, {{175,55}, {25,55}, {25,145}, {175,145}});
    draw(square, {{150,50}, {50,50}, {50,150}, {150,150}});
    draw(triangle, {{160,65.358984f}, {40,65.358984f}, {100,169.282032f}});
    abort_path(false);
    g_xyPlatform.is_homed = true;
    abort_path(true);
    homing_guards();
    home_and_usb();
    partial_arcs();
    check_radii();
    small_segments();
    explicit_start();
    verify_boundaries();
    std::cout << "Single commands, four closed clockwise contours, preflight, STOP and USB loss passed\n";
    return 0;
}
