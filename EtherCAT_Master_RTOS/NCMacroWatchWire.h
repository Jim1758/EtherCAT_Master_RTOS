#pragma once

#include <cstddef>
#include <cstdint>

// Passive companion to SHM_Data and the existing scoped Macro view.
namespace NCMacroWatch {
constexpr std::uint32_t Magic = 0x3157434DU; // MCW1
constexpr unsigned LocalCount = 101;
constexpr unsigned GlobalCount = 1001;
constexpr unsigned SystemCount = 1001;
constexpr unsigned ExtendedCount = 50;

struct alignas(8) Page {
    std::uint32_t sequence, magic, size;
    std::int32_t depth;
    std::uint64_t session, frame;
    double local[LocalCount];
    double global[GlobalCount];
    double system[SystemCount];
    double extended[ExtendedCount];
};

static_assert(offsetof(Page, sequence) == 0 && offsetof(Page, magic) == 4 &&
    offsetof(Page, size) == 8 && offsetof(Page, depth) == 12 &&
    offsetof(Page, session) == 16 && offsetof(Page, frame) == 24 &&
    offsetof(Page, local) == 32 && offsetof(Page, global) == 840 &&
    offsetof(Page, system) == 8848 && offsetof(Page, extended) == 16856 &&
    sizeof(Page) == 17256, "MACRO watch wire contract must match the HMI reader.");

Page* Get() noexcept;
}
