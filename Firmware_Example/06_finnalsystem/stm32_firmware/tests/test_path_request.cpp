#ifdef NDEBUG
#undef NDEBUG
#endif
#include "path_request.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <vector>

using namespace xy_platform;
using Bytes = std::vector<uint8_t>;

static void put(Bytes &out, float v)
{
    uint8_t raw[4];
    std::memcpy(raw, &v, 4);
    out.insert(out.end(), raw, raw + 4);
}

int main()
{
    PathRequest a = {}, b = {};
    const Bytes header = {0x78,0x56,0x34,0x12,100,0};
    Bytes data = header;
    assert(!DecodePath(nullptr, 15, a));
    assert(!DecodePath(data.data(), uint8_t(data.size()), a));
    for (unsigned i = 0; i < 5; ++i)
    {
        data.push_back(PATH_LINE);
        put(data, 40.0f + i);
        put(data, 2);
        assert(DecodePath(data.data(), uint8_t(data.size()), a));
        assert(a.id == 0x12345678 && a.speed == 100 && a.count == i + 1);
        assert(a.records[i].value[0] == 40.0f + i && a.records[i].value[1] == 2);
        assert(!DecodePath(data.data(), uint8_t(data.size() - 1), b));
    }
    assert(data.size() == 51);
    assert(DecodePath(data.data(), uint8_t(data.size()), b) && a.SameProgram(b));
    data.back() ^= 1;
    assert(DecodePath(data.data(), uint8_t(data.size()), b) && !a.SameProgram(b));
    // The first record may change from an interpolated line to a point, but
    // it still consumes nine bytes. Its type and both float bits identify a retry.
    data.back() ^= 1;
    data[6] = PATH_MOVE_ABS;
    assert(DecodePath(data.data(), uint8_t(data.size()), b));
    assert(b.count == 5 && b.records[0].kind == PATH_MOVE_ABS && !a.SameProgram(b));
    a = b;
    a.records[0].value[2] = 9; // Untransmitted fields must not affect equality.
    assert(a.SameProgram(b));
    data[7] ^= 1;
    assert(DecodePath(data.data(), uint8_t(data.size()), b) && !a.SameProgram(b));
    data[7] ^= 1;
    for (uint8_t n = 6; n < 24; ++n)
        assert(!DecodePath(data.data(), n, b)); // Includes a complete lone 02.
    for (size_t offset = 15; offset < data.size(); offset += 9)
    {
        data[offset] = PATH_MOVE_ABS;
        assert(!DecodePath(data.data(), uint8_t(data.size()), b));
        data[6] = PATH_LINE;
        assert(!DecodePath(data.data(), uint8_t(data.size()), b));
        data[6] = PATH_MOVE_ABS;
        data[offset] = PATH_LINE;
    }
    data.resize(60);
    assert(!DecodePath(data.data(), uint8_t(data.size()), b));

    data = header;
    for (unsigned i = 0; i < 2; ++i)
    {
        data.push_back(PATH_ARC);
        for (float v : {100.f,90.f,20.f,-45.f,315.f}) put(data, v);
        data.push_back(uint8_t(i));
    }
    assert(DecodePath(data.data(), uint8_t(data.size()), a));
    assert(a.count == 2 && !a.records[0].clockwise && a.records[1].clockwise);
    for (size_t n = 0; n < data.size(); ++n)
        assert(DecodePath(data.data(), uint8_t(n), b) == (n == 28));
    Bytes approach = header;
    approach.push_back(PATH_MOVE_ABS);
    put(approach, 100.f);
    put(approach, 100.f);
    approach.insert(approach.end(), data.begin()+6, data.begin()+28);
    assert(DecodePath(approach.data(), uint8_t(approach.size()), b));
    assert(b.count == 2 && b.records[0].kind == PATH_MOVE_ABS && b.records[1].kind == PATH_ARC);
    for (size_t n = 0; n < approach.size(); ++n)
        assert(!DecodePath(approach.data(), uint8_t(n), b));
    data.back() = 2;
    assert(!DecodePath(data.data(), uint8_t(data.size()), b));

    for (float v : {NAN, INFINITY, -INFINITY})
    {
        data = header;
        data.push_back(PATH_LINE);
        put(data, v);
        put(data, 0);
        assert(!DecodePath(data.data(), uint8_t(data.size()), b));
    }
    data = header;
    data.resize(15);
    for (uint8_t kind : {0,1,2,3,6,0x0D,0x10,0x11,0xFF})
    {
        data[6] = kind;
        assert(!DecodePath(data.data(), uint8_t(data.size()), a));
    }
    return 0;
}
