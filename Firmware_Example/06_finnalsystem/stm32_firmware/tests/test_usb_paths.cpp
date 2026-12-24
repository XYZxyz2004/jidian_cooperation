// Exercise the production J18 handler without hardware or a moving platform.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "main.h"
#include "my_config.h"
#include "path_request.h"
#include "xusb.h"
#include "usbd_cdc_if.h"
#include "cmsis_os2.h"
#include <cassert>
#include <iostream>
#include <vector>

namespace {
using Bytes = std::vector<uint8_t>;
uint32_t led2, motion_calls, replies, busy, waits, path_requests;
uint8_t motion_cmd;
const uint8_t *in_flight;
Bytes response;
const Bytes anonymous_rejected = {0xAA, 0xF2, 2, 0x0D, 9, 0xF4, 0xFF};
const Bytes retired_ack = {0xAA, 0xF2, 2, 0x08, 9, 0xF1, 0xFF};
const Bytes circle = {0xAA, 0x0D, 5, 1, 0x88, 0x13, 0, 0, 0x92, 0xFF};

Bytes frame(uint8_t id, const Bytes &data)
{
    Bytes v = {0xAA, id, uint8_t(data.size())};
    v.insert(v.end(), data.begin(), data.end());
    uint8_t checksum = 0;
    for (size_t i = 1; i < v.size(); ++i) checksum ^= v[i];
    v.push_back(checksum);
    v.push_back(0xFF);
    return v;
}

void dispatch(const Bytes &request)
{
    uint8_t cmd = 0, size = 0;
    uint8_t *data = nullptr;
    if (usb_parse_command(request.data(), uint16_t(request.size()), &cmd, &data, &size))
    {
        usb_handle_command(cmd, data, size);
        usb_flush_response();
    }
}

void expect_reply(const Bytes &request, const Bytes &expected)
{
    const uint32_t before = replies;
    dispatch(request);
    assert(replies == before + (expected.empty() ? 0U : 1U));
    if (!expected.empty()) assert(response == expected);
}

void check_retired_08()
{
    const uint32_t calls = motion_calls, paths = path_requests;
    const auto mode = g_xyPlatform.mode;
    const auto error = g_xyPlatform.last_error;
    // Legacy nonzero vector, release, embedded STOP and other payload lengths.
    for (const auto &payload : {Bytes{0,0,0x20,0x41, 0,0,0x20,0xC1}, Bytes(8, 0),
                                Bytes{0xAA,6,0,6,0xFF,0,0,0}, Bytes{}, Bytes(59, 0)})
        expect_reply(frame(0x08, payload), retired_ack);
    assert(motion_calls == calls && path_requests == paths);
    assert(g_xyPlatform.mode == mode && g_xyPlatform.last_error == error);
}

void check_stream_recovery()
{
    const Bytes query = {0xAA, 7, 0, 7, 0xFF};
    // A single corrupt XOR creates a complete nested AA 01 00 01 FF.
    const Bytes nested = {0xAA, 0x0D, 5, 4, 0xAA, 1, 0, 1, 0xFF, 0xFF};
    const Bytes rectangle = frame(0x0D, {4, 0xA6, 0xAA, 1, 0});
    std::vector<Bytes> damaged = {nested};
    // A legacy 08 payload can also contain a valid nested command.
    const Bytes retired = frame(0x08, {0,0,0,0xAA,1,0,1,0xFF});
    for (unsigned index : {1, 2, 11})
    {
        damaged.push_back(retired);
        damaged.back()[index] ^= 1U;
    }
    // This valid rectangle ends in AA 01 00 01 FF. A single-bit error
    // in CMD or LEN must not trigger a HOME, even at a packet boundary.
    for (unsigned pos : {1, 2})
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            damaged.push_back(rectangle);
            damaged.back()[pos] ^= uint8_t(1U << bit);
        }
    for (auto &combined : damaged)
        combined.insert(combined.end(), query.begin(), query.end());
    for (const auto &combined : damaged)
    for (size_t split = 0; split <= combined.size(); ++split)
    {
        const uint32_t before = replies;
        uint8_t cmd = 0, size = 0;
        uint8_t *data = nullptr;
        size_t pos = 0;
        for (size_t end : {split, combined.size()})
        {
            while (pos < end)
            {
                const uint16_t n = usb_stream_step(combined.data() + pos,
                                                    uint16_t(end - pos), &cmd, &data, &size);
                if (n == 0) break;
                pos += n;
                if (data)
                {
                    assert(cmd == CMD_QUERY_STATUS && size == 0);
                    usb_handle_command(cmd, data, size);
                    usb_flush_response();
                }
            }
        }
        assert(pos == combined.size() && !motion_calls && !path_requests);
        assert(replies == before + 1 && response[1] == CMD_STATUS_RESPONSE);
    }

    // A missing trailer must not consume the header of the next packet.
    // A verified envelope containing delimiter bytes remains parseable.
    Bytes truncated(circle.begin(), circle.end() - 1);
    truncated.insert(truncated.end(), query.begin(), query.end());
    for (const Bytes &input : {truncated, frame(0x0D, {4,0xAA,1,0,1})})
    {
        uint8_t cmd = 0, len = 0;
        uint8_t *payload = nullptr;
        size_t pos = 0;
        while (pos < input.size())
        {
            const uint16_t n = usb_stream_step(input.data() + pos, uint16_t(input.size() - pos),
                                                &cmd, &payload, &len);
            assert(n > 0);
            pos += n;
            if (payload) break;
        }
        assert(pos == input.size() && payload);
        assert(cmd == (input == truncated ? CMD_QUERY_STATUS : 0x0D));
    }
}

const Bytes one_line = {4,0,0,0x20,0x41,0,0,0xA0,0x41};

Bytes numbered(const Bytes &records)
{
    // Contains the complete AA 01 00 01 FF HOME command in the request header.
    Bytes data = {0x78,0x56,0x34,0x12, 0xAA,1,0,1, 0xFF,0,0,1, 10,0};
    data.insert(data.end(), records.begin(), records.end());
    return frame(CMD_SUBMIT_PATH, data);
}

void expect_path(const Bytes &records, uint8_t result)
{
    const uint32_t start = replies;
    dispatch(numbered(records));
    assert(replies == start + 1);
    assert(response.size() == 32 && response[1] == 0xF3 && response[2] == 27);
    assert(response[3] == 2 && response[4] == CMD_SUBMIT_PATH && response[21] == result);
    assert(response == frame(0xF3, Bytes(response.begin() + 3, response.end() - 2)));
}

void check_paths()
{
    g_xyPlatform.last_error = xy_platform::ERR_LIMIT_X_MIN;
    g_xyPlatform.mode = xy_platform::PLATFORM_MODE_ERROR;
    check_retired_08();
    expect_reply(circle, anonymous_rejected);
    expect_reply(frame(0x0F, Bytes(9,0)), frame(0xF2,{0x0F,9}));
    expect_reply(frame(0x10, Bytes(17,0)), frame(0xF2,{0x10,9}));
    assert(!path_requests && !motion_calls);
    Bytes point = one_line;
    point[0] = 2;
    expect_path(point, 9);
    for (auto invalid : {one_line, point})
    {
        invalid.insert(invalid.end(), point.begin(), point.end());
        expect_path(invalid, 9);
    }
    assert(!path_requests && !motion_calls);
    expect_path(one_line, 0x0B);
    assert(path_requests == 1);
    for (const Bytes &bad : {Bytes{}, Bytes{4,0,0,0}, Bytes{4,0,0,0,0,0},
             Bytes(9,0), Bytes(22,0), Bytes(44,4)})
        expect_path(bad, 9);
    assert(path_requests == 1 && !led2);
    g_xyPlatform.mode = xy_platform::PLATFORM_MODE_IDLE;
    expect_path(one_line, 0);
    assert(path_requests == 2);

    // Reject damaged envelopes silently, including a length over the USB limit.
    for (size_t i = 0; i < circle.size(); ++i)
    {
        Bytes corrupt = circle;
        corrupt[i] ^= 1U;
        expect_reply(corrupt, {});
    }
    expect_reply(frame(0x11, Bytes(60, 0)), {});
    // The CRC can be valid yet a HOME with a non-empty payload must never move.
    expect_reply({0xAA,1,3,0,0,0,2,0xFF}, frame(0xF2, {1,9}));
    for (uint8_t cmd : {1,6,7,8,9,10,11,12})
        expect_reply(frame(cmd, {0}), frame(0xF2, {cmd,9}));
    Bytes invalid_direction(23, 0);
    invalid_direction[20] = 2;
    expect_reply(frame(5, invalid_direction), frame(0xF2, {5,9}));
    assert(motion_calls == 0 && g_xyPlatform.last_error == xy_platform::ERR_LIMIT_X_MIN);
    assert(g_xyPlatform.mode == xy_platform::PLATFORM_MODE_IDLE && path_requests == 2);
}

void check_original_commands()
{
    struct Test { uint8_t cmd; uint8_t size; };
    const Test cases[] = {{1,0}, {2,10}, {2,12}, {3,10}, {3,12}, {4,18}, {4,20},
                          {5,23}, {5,25}, {6,0}, {9,16}, {9,34}, {10,14}, {11,0}};
    for (const Test &t : cases)
    {
        const uint32_t before = motion_calls;
        const Bytes expected = frame(0xF2, {t.cmd,0});
        Bytes data(t.size, 0);
        if (t.cmd == CMD_SET_SOFT_LIMIT)
        {
            const uint8_t outer[] = {0,0,0,0, 0,0,0x48,0x43, 0,0,0,0, 0,0,0x48,0x43};
            for (unsigned i = 0; i < sizeof(outer); ++i) data[(t.size == 34) + i] = outer[i];
        }
        if (t.cmd == CMD_SET_MOTION_CFG)
            data = {0,0,0x70,0x42, 0,0,0xFA,0x43, 0xCD,0xCC,0xCC,0x3D, 0xFF,0xFF};
        expect_reply(frame(t.cmd, data), expected);
        assert(motion_calls == before + 1 && motion_cmd == t.cmd);
    }
    Bytes status(10, 0);
    status[8] = 0xFF;
    status[9] = 1;
    expect_reply({0xAA,7,0,7,0xFF}, frame(0xF0, status));
    Bytes extended(22, 0);
    extended[16] = 0xFF;
    extended[17] = 1;
    expect_reply(frame(7, {1}), frame(0xF1, extended));
    expect_reply(frame(12, {}), frame(0xF1, extended));

    // USB can still own the previous frame while CDC_Transmit_FS returns BUSY.
    // A timed-out retry must not switch the pending buffer either.
    busy = 5;
    expect_reply(numbered(one_line), {});
    assert(!busy && waits == 5);
    busy = 2;
    expect_path({1,0,0,1,0}, 9);
    assert(!busy && waits == 7);
    assert(path_requests == 3);
}

void check_usb_boundaries()
{
    const Bytes stop = {0xAA, 6, 0, 6, 0xFF};
    // Neither a damaged legacy 08 nor a foreign packet may expose an
    // embedded HOME or swallow the real STOP immediately following it.
    Bytes broken = frame(0x08, {0,0,0,0xAA,1,0,1,0xFF});
    broken.back() = 0xEE;
    Bytes truncated(broken.begin(), broken.end() - 1);
    Bytes extra_header = broken;
    extra_header.back() = 0xAA;
    for (Bytes bytes : {broken, truncated, extra_header,
                        Bytes{0xAA,4,0xAE,0xAA,1,0,1,0xFF},
                        Bytes{0xAA,1,0x20,0x20,0,0,1,0xFF}})
    {
        bytes.insert(bytes.end(), stop.begin(), stop.end());
        for (size_t split = 0; split <= bytes.size(); ++split)
        {
            size_t pos = 0;
            unsigned decoded = 0;
            for (size_t end : {split, bytes.size()})
            {
                while (pos < end)
                {
                    uint8_t op, len, *payload;
                    const auto consumed = usb_stream_step(bytes.data() + pos,
                        uint16_t(end - pos), &op, &payload, &len);
                    if (!consumed) break;
                    pos += consumed;
                    if (payload)
                    {
                        assert(op == CMD_STOP && len == 0);
                        ++decoded;
                    }
                }
            }
            assert(pos == bytes.size() && decoded == 1);
        }
    }

    // The first 8 bytes resemble a complete foreign packet, but this is
    // a real J18 line command. Keep the prefix until the full frame arrives.
    Bytes line_data(18, 0);
    line_data[3] = 4 ^ 18;
    line_data[4] = 0xFF;
    const Bytes line = frame(CMD_LINE_INTERP, line_data);
    uint8_t op, len, *payload;
    for (uint16_t n = 1; n < line.size(); ++n)
        assert(!usb_stream_step(line.data(), n, &op, &payload, &len) && !payload);
    assert(usb_stream_step(line.data(), uint16_t(line.size()), &op, &payload, &len) == line.size());
    assert(payload && op == CMD_LINE_INTERP && len == 18);

    // Back-to-back valid USB frames must each be processed exactly once.
    const uint32_t start = path_requests;
    Bytes combined = circle;
    combined.insert(combined.end(), circle.begin(), circle.end());
    for (size_t pos = 0; pos < combined.size(); pos += circle.size())
    {
        assert(usb_stream_step(combined.data() + pos, uint16_t(combined.size() - pos),
                               &op, &payload, &len) == circle.size());
        assert(payload && op == 0x0D && len == 5);
        usb_handle_command(op, payload, len);
        usb_flush_response();
        assert(response == anonymous_rejected);
    }
    assert(path_requests == start);
    // Corrupted envelopes must not expose nested commands, even when fragmented.
    Bytes records;
    for (unsigned i = 1; i <= 5; ++i)
    {
        records.insert(records.end(), one_line.begin(), one_line.end());
        if (i >= 2) records.front() = CMD_MOVE_ABS;
        const Bytes transaction = numbered(records);
        assert(transaction.size() == 19 + i*9);
        for (uint16_t n = 0; n < transaction.size(); ++n)
            assert(!usb_stream_step(transaction.data(), n, &op, &payload, &len) && !payload);
        assert(usb_stream_step(transaction.data(), uint16_t(transaction.size()), &op, &payload, &len)
               == transaction.size() && payload && op == 0x11 && len == transaction.size() - 5);
        for (size_t pos : {size_t(1),size_t(2),transaction.size()-2})
        {
            Bytes damaged = transaction;
            damaged[pos] ^= 1;
            damaged.insert(damaged.end(), stop.begin(), stop.end());
            for (uint16_t n = 0; n < transaction.size(); ++n)
                assert(!usb_stream_step(damaged.data(), n, &op, &payload, &len) && !payload);
            assert(usb_stream_step(damaged.data(), uint16_t(damaged.size()), &op, &payload, &len) ==
                   transaction.size() && !payload);
            assert(usb_stream_step(damaged.data()+transaction.size(), 5, &op, &payload, &len) ==
                   stop.size() && payload && op == CMD_STOP);
        }
    }
    // Even a valid-looking shorter path must not consume a split longer one.
    Bytes prefix = numbered(one_line);
    const uint8_t mask = prefix[prefix.size()-2] ^ CMD_LINE_INTERP;
    prefix[8] ^= mask;
    Bytes longer(prefix.begin()+3, prefix.end()-2);
    longer.insert(longer.end(), one_line.begin(), one_line.end());
    longer[24] = 0xFF;
    const Bytes tricky = frame(CMD_SUBMIT_PATH, longer);
    for (uint16_t n = 0; n < tricky.size(); ++n)
        assert(!usb_stream_step(tricky.data(), n, &op, &payload, &len) && !payload);
    assert(usb_stream_step(tricky.data(), uint16_t(tricky.size()), &op, &payload, &len) == tricky.size());

    const uint32_t before = motion_calls;
    for (auto cmd : {CMD_SET_SOFT_LIMIT, CMD_SET_MOTION_CFG})
    {
        Bytes invalid(cmd == CMD_SET_SOFT_LIMIT ? 16U : 14U, 0);
        expect_reply(frame(cmd, invalid), frame(0xF2, {uint8_t(cmd),9}));
    }
    assert(motion_calls == before);

    // An old acknowledgement may not be delivered into a new connection.
    const uint32_t old_replies = replies;
    usb_handle_command(CMD_QUERY_STATUS, nullptr, 0);
    usb_notify_disconnect_from_isr();
    usb_flush_response();
    assert(replies == old_replies);
    check_retired_08();
    expect_reply(frame(1, {}), frame(0xF2, {1, 0x0A}));
    assert(motion_calls == before);
    assert(usb_consume_disconnect_flag() && !usb_consume_disconnect_flag());
}
} // namespace

// Model ST's asynchronous IN endpoint. It retains the pointer, not a copy.
uint8_t CDC_Transmit_FS(uint8_t *bytes, uint16_t length)
{
    if (in_flight) assert(Bytes(in_flight, in_flight + response.size()) == response);
    if (busy) { --busy; return USBD_BUSY; }
    in_flight = bytes;
    response.assign(bytes, bytes + length);
    ++replies;
    return USBD_OK;
}
void osDelay(uint32_t ticks) { waits += ticks; }
uint32_t HAL_GetTick() { return 100; }
void HAL_GPIO_TogglePin(GPIO_TypeDef *, uint16_t pin) { if (pin == LED2_Pin) ++led2; }

pid::Pid::Pid(float, float, float, float, float) {}
pid::Pid::~Pid() {}

namespace xy_platform {
using x_linear_module::LinearModule;
XYplatform::XYplatform(LinearModule *, LinearModule *, float, float, float, float, float, float)
    : soft_limit{}, pos_pid_x(0,0,0,0,0), pos_pid_y(0,0,0,0,0) {}
static PlatformError_t record(uint8_t cmd) { motion_cmd = cmd; ++motion_calls; return ERR_NONE; }
bool XYplatform::CanConfigure() const { return true; }
void XYplatform::GetAxisModes(uint8_t &mx, uint8_t &my) const { mx = my = 0; }
PlatformError_t XYplatform::SubmitPath(const PathRequest &path)
{
    assert(path.id == 0x010000FFU && path.speed == 10 && path.count == 1);
    assert(path.records[0].kind == PATH_LINE && path.records[0].value[0] == 10 &&
           path.records[0].value[1] == 20);
    ++path_requests;
    return mode == PLATFORM_MODE_ERROR ? ERR_BUSY_FAULT : ERR_NONE;
}
PlatformError_t XYplatform::FindHome() { return record(1); }
PlatformError_t XYplatform::SubmitOrExecuteMoveAbs(float,float,float) { return record(2); }
PlatformError_t XYplatform::SubmitOrExecuteMoveRel(float,float,float) { return record(3); }
PlatformError_t XYplatform::SubmitOrExecuteLine(float,float,float,float,float) { return record(4); }
PlatformError_t XYplatform::SubmitOrExecuteArc(float,float,float,float,float,bool,float) { return record(5); }
void XYplatform::Stop() { record(6); }
void XYplatform::SetSoftLimits(const SoftLimitConfig_t &) { record(9); }
void XYplatform::MotionConfig(int8_t,int8_t,float,float) { record(10); }
void XYplatform::SetInterpolationStep(float) { assert(motion_cmd == 10); }
PlatformError_t XYplatform::ClearError() { return record(11); }
void XYplatform::GetStatus(float *curr_x, float *curr_y, uint8_t *status, uint8_t *error) const
{
    *curr_x = *curr_y = 0;
    *status = PROTO_STATUS_ERROR;
    *error = uint8_t(last_error);
}
void XYplatform::GetExtendedStatus(ExtendedStatus_t *out) const
{
    *out = {};
    out->status = PROTO_STATUS_ERROR;
    out->error = uint8_t(last_error);
}
} // namespace xy_platform
xy_platform::XYplatform g_xyPlatform(nullptr, nullptr, 0, 0, 0, 0, 0, 0);

int main()
{
    check_retired_08();
    usb_set_boot_session(0x12345678U);
    check_stream_recovery();
    check_paths();
    check_original_commands();
    check_usb_boundaries();
    std::cout << "J18 path, single commands, stream recovery and async TX tests passed\n";
}
