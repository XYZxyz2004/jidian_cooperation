#include "path_request.h"
#include <cmath>
#include <cstring>

namespace xy_platform
{
  bool PathRequest::SameProgram(const PathRequest &other) const
  {
    if (id != other.id || speed != other.speed || count != other.count) return false;
    for (uint8_t i = 0U; i < count; ++i)
    {
      const PathRecord &a = records[i], &b = other.records[i];
      // Compare transmitted floats, including their sign bits, without struct padding.
      if (a.kind != b.kind || a.clockwise != b.clockwise ||
          std::memcmp(a.value, b.value, a.kind == PATH_ARC ? 20U : 8U) != 0) return false;
    }
    return true;
  }

  bool DecodePath(const uint8_t *bytes, uint8_t length, PathRequest &out)
  {
    static_assert(sizeof(float) == 4, "J18 requires 32-bit floats");
    if (!bytes || length < 15U || length > 6U + kPathRecordBytes) return false;
    std::memcpy(&out.id, bytes, 4U);
    std::memcpy(&out.speed, bytes + 4, 2U);
    if (!out.id || !out.speed || out.speed > 100U) return false;
    out.count = 0U;
    uint8_t cursor = 6U;
    while (cursor < length)
    {
      if (out.count == kPathCapacity) return false;
      const uint8_t kind = bytes[cursor++];
      if (kind != PATH_LINE && kind != PATH_ARC &&
          (kind != PATH_MOVE_ABS || out.count != 0U)) return false;
      const bool arc = kind == PATH_ARC;
      const uint8_t fields = arc ? 5U : 2U;
      if (length - cursor < (arc ? 21 : 8)) return false;

      PathRecord &record = out.records[out.count++];
      record.kind = static_cast<PathKind>(kind);
      std::memcpy(record.value, bytes + cursor, fields * 4U);
      cursor += fields * 4U;
      for (uint8_t i = 0U; i < fields; ++i)
        if (!std::isfinite(record.value[i])) return false;

      record.clockwise = false;
      if (arc)
      {
        const float *v = record.value;
        if (v[2] <= 0.05f || fabsf(v[3]) > 360.0f || fabsf(v[4]) > 360.0f ||
            fabsf(v[4] - v[3]) > 360.0f || bytes[cursor] > 1U) return false;
        record.clockwise = bytes[cursor++] != 0U;
      }
    }
    return out.count > 1U || (out.count == 1U && out.records[0].kind != PATH_MOVE_ABS);
  }
}
