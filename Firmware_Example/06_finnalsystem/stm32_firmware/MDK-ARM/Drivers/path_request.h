#pragma once
#include <stdint.h>

namespace xy_platform
{
  constexpr uint8_t kPathCapacity = 5U;
  constexpr uint8_t kPathRecordBytes = 45U;

  enum PathKind : uint8_t { PATH_MOVE_ABS = 0x02, PATH_LINE = 0x04, PATH_ARC = 0x05 };

  struct PathRecord
  {
    PathKind kind;
    // MOVE_ABS (first only) and LINE: end X/Y. ARC: center X/Y, radius, start/end in degrees.
    float value[5];
    bool clockwise;
  };

  struct PathRequest
  {
    uint32_t id;
    uint16_t speed;
    uint8_t count;
    PathRecord records[kPathCapacity];

    bool SameProgram(const PathRequest &other) const;
  };

  // The caller validates session and request numbers. Input begins at task ID.
  bool DecodePath(const uint8_t *bytes, uint8_t length, PathRequest &out);
}
