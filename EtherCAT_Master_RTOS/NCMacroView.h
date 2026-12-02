#pragma once
#include <cstddef>
#include <cstdint>

// Separate from SHM_Data. The NC owner publishes the value region under sequence;
// command metadata is released by legacy varCmd.writeReq (single writer lease).
namespace NCMacroView {
constexpr std::uint32_t Magic = 0x3156434dU;
constexpr unsigned Count = 50;
struct alignas(8) Page {
    std::uint32_t sequence, magic, size;
    std::int32_t depth;
    std::uint64_t session, frame;
    double locals[9][101];
    double extended[Count];
    std::uint8_t readOnly[1001];
    std::uint8_t padding[7];
    std::uint64_t requestedSession, requestedFrame;
    std::int32_t requestedDepth;
    std::uint32_t request, ack, outcome;
};
static_assert(offsetof(Page, requestedSession) == 8712 && sizeof(Page) == 8744,
    "Macro extension contract must match ShmApi");
Page* Get() noexcept;
}
