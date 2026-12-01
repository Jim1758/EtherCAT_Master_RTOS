#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

// Version 1 of the independent, always-on NC history mapping. The NC thread is
// the only writer of records. Windows opens it read-only, even to catch up after
// a restart of the viewer. All integral fields are little-endian on RTX64.
namespace NCExecutionRecordWire
{
constexpr wchar_t Name[] = L"OSCARMAX_NC_EXECUTION_RECORDS";
constexpr std::uint32_t Magic = 0x3152484eU;
constexpr std::uint32_t Version = 1;
constexpr std::uint32_t Capacity = 4096;

enum Kind : std::uint32_t {
    RunStart=1, RunEnd, BlockStart, BlockEnd, RangeStart, RangeEnd, EChanged, RangeError
};
enum Status : std::uint32_t {
    Active=0, Completed, Reset, Alarm, Interrupted, Unmatched
};
enum Flag : std::uint32_t {
    Incomplete=1, TextTruncated=2, Unqualified=4, ClockUnavailable=8
};

struct Stamp {
    std::uint64_t monoUs=0, utcMs=0;
};
struct alignas(8) Event {
    std::uint64_t runId=0, blockId=0, rangeInstance=0;
    std::uint64_t startMonoUs=0, endMonoUs=0, startUtcMs=0, endUtcMs=0;
    std::uint64_t periodicFlushes=0, forcedFlushes=0, holdUs=0, blockCount=0;
    std::uint32_t kind=0, status=0, flags=0;
    std::int32_t rangeId=0, gCode=-1, sourceLine=-1, endLine=-1, firstE=-1, lastE=-1, alarm=0;
    char program[96]{}, text[256]{};
    std::uint64_t parentRangeInstance=0;
};
struct alignas(8) Header {
    std::uint32_t guard, magic, version, headerBytes, slotBytes, capacity;
    std::uint64_t bootId, writeSequence;
    std::uint32_t online, reserved[5];
};
struct alignas(8) Slot {
    std::uint32_t guard, reserved;
    std::uint64_t sequence, bootId;
    Event event;
};
struct alignas(8) Image {
    Header header;
    Slot slots[Capacity];
};
static_assert(sizeof(Header)==64 && sizeof(Event)==488 && sizeof(Slot)==512, "NC record v1 ABI size");
static_assert(offsetof(Header,bootId)==24 && offsetof(Header,online)==40 &&
    offsetof(Slot,event)==24 && offsetof(Event,parentRangeInstance)==480, "NC record v1 synchronization layout");
static_assert(offsetof(Event,startMonoUs)==24 && offsetof(Event,startUtcMs)==40 &&
    offsetof(Event,periodicFlushes)==56 && offsetof(Event,blockCount)==80 &&
    offsetof(Event,kind)==88 && offsetof(Event,alarm)==124 && offsetof(Event,program)==128 &&
    offsetof(Event,text)==224 && std::is_trivially_copyable<Event>::value, "NC record v1 payload layout");
static_assert(sizeof(Image)==64+512*Capacity, "NC record v1 mapping size");

bool Initialize() noexcept;
void Shutdown() noexcept;
bool Publish(const Event& event) noexcept;
Stamp Now() noexcept;
// Input uses the same absolute, monotonic QPC microseconds as EDM motion.
Stamp AtMonoUs(std::uint64_t monoUs) noexcept;
// UTF-8 text is retained through its last complete code point. An invalid
// source byte is escaped as '\xNN', so original legacy code-page bytes remain
// recoverable without assuming an operator's Windows locale.
void SetText(char* destination,std::size_t width,const char* source,std::uint32_t& flags) noexcept;
}
