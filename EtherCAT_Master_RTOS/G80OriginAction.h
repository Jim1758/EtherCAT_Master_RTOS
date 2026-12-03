#pragma once

namespace G80
{
enum OriginAction : int {
    ZeroOrigin = 0,
    MeasureOnly = 1,
    SetOriginValue = 2,
    HalveWorkCoordinate = 3
};

inline constexpr bool ChangesWorkOrigin(int action) noexcept
{
    return action == ZeroOrigin || action == SetOriginValue || action == HalveWorkCoordinate;
}
}
