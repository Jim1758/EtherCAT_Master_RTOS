// Compiled once in SHMManager.cpp. Startup and teardown run outside the PDO
// callback. Only the NC owner thread publishes records, at execution events.
#include "NCExecutionRecordWire.h"
#include "EDMAnalogInput.h"
#include <windows.h>
#include <rtapi.h>
#include <cstring>
#include <limits>

namespace NCExecutionRecordWire
{
namespace
{
HANDLE mapping = nullptr;
Image* image = nullptr;
std::uint64_t frequency = 0;
Stamp clockAnchor{};

std::uint32_t BeginWrite(std::uint32_t& guard) noexcept
{
    const auto odd = (guard + 1U) | 1U;
    InterlockedExchange(reinterpret_cast<volatile LONG*>(&guard), static_cast<LONG>(odd));
    MemoryBarrier();
    return odd;
}

void EndWrite(std::uint32_t& guard, std::uint32_t odd) noexcept
{
    const auto even = odd + 1U;
    MemoryBarrier();
    InterlockedExchange(reinterpret_cast<volatile LONG*>(&guard), static_cast<LONG>(even ? even : 2U));
}

bool LeapYear(unsigned year) noexcept
{
    return year % 4U == 0 && (year % 100U != 0 || year % 400U == 0);
}

std::uint64_t UnixMilliseconds(const SYSTEMTIME& utc) noexcept
{
    // GetSystemTime returns UTC. Use the Gregorian calendar without mktime,
    // TZ state, file conversion APIs or dynamic allocations in RTSS.
    constexpr unsigned daysBeforeMonth[] = {0,31,59,90,120,151,181,212,243,273,304,334,365};
    const unsigned y = utc.wYear, m = utc.wMonth;
    if (y < 1970 || y > 9999 || m < 1 || m > 12 || utc.wHour > 23 ||
        utc.wMinute > 59 || utc.wSecond > 59 || utc.wMilliseconds > 999) return 0;
    const unsigned leap = LeapYear(y) ? 1U : 0U;
    const unsigned monthLength = daysBeforeMonth[m] - daysBeforeMonth[m-1] + (m == 2 ? leap : 0U);
    if (!utc.wDay || utc.wDay > monthLength) return 0;
    const unsigned priorYear = y-1;
    constexpr unsigned leapDaysBefore1970 = 1969/4 - 1969/100 + 1969/400;
    const unsigned leapDays = priorYear/4 - priorYear/100 + priorYear/400 - leapDaysBefore1970;
    const std::uint64_t days = (y-1970)*365U + leapDays + daysBeforeMonth[m-1] +
        (m > 2 ? leap : 0U) + utc.wDay - 1U;
    return (((days * 24U + utc.wHour) * 60U + utc.wMinute) * 60U + utc.wSecond) * 1000U +
        utc.wMilliseconds;
}

std::uint64_t ReadClockAnchor() noexcept
{
    LARGE_INTEGER hz{}, before{}, after{};
    SYSTEMTIME utc{};
    const bool freqOk = RtQueryPerformanceFrequency(&hz) && hz.QuadPart > 0;
    const bool haveBefore = RtQueryPerformanceCounter(&before) && before.QuadPart >= 0;
    GetSystemTime(&utc);
    const bool haveAfter = RtQueryPerformanceCounter(&after) && after.QuadPart >= 0;
    clockAnchor = {};
    frequency = freqOk ? static_cast<std::uint64_t>(hz.QuadPart) : 0ULL;
    if (haveBefore && haveAfter && after.QuadPart >= before.QuadPart) {
        const auto midpoint = before.QuadPart + (after.QuadPart-before.QuadPart)/2;
        if (EDMAnalogInput::Publisher::QpcMicroseconds(midpoint, frequency, clockAnchor.monoUs))
            clockAnchor.utcMs = UnixMilliseconds(utc);
    }
    return haveAfter ? static_cast<std::uint64_t>(after.QuadPart) : 0ULL;
}

// Return the length of one valid UTF-8 scalar, or zero for an invalid lead or
// continuation. Stop on the first NUL, including a truncated C string.
unsigned Utf8Width(const unsigned char* p) noexcept
{
    const unsigned b = *p;
    if (b < 0x80) return 1;
    if (b < 0xc2 || b > 0xf4) return 0;
    const unsigned width = b < 0xe0 ? 2U : (b < 0xf0 ? 3U : 4U);
    for (unsigned i=1; i<width; ++i)
        if ((p[i] & 0xc0U) != 0x80U) return 0;
    if ((b == 0xe0 && p[1] < 0xa0) || (b == 0xed && p[1] >= 0xa0) ||
        (b == 0xf0 && p[1] < 0x90) || (b == 0xf4 && p[1] >= 0x90)) return 0;
    return width;
}
}

bool Initialize() noexcept
{
    if (image) return true;
    void* address = nullptr;
    HANDLE handle = RtCreateSharedMemory(PAGE_READWRITE,0,sizeof(Image),Name,&address);
    SHARED_MEMORY_INFO info{};
    if (!handle || !address || (reinterpret_cast<std::uintptr_t>(address) & 7U) ||
        !RtQuerySharedMemory(handle,&info) || info.dwSize < sizeof(Image)) {
        if (handle) RtCloseHandle(handle);
        return false;
    }
    auto* mapped = static_cast<Image*>(address);
    Header& h = mapped->header;
    const auto ticks = ReadClockAnchor();
    // RTX may keep the allocation alive through a reader's retained handle.
    // Fence the old generation and publish an empty stream in the new boot.
    const auto odd = BeginWrite(h.guard);
    const auto previousBoot = h.bootId;
    auto boot = (clockAnchor.utcMs * 0x9e3779b97f4a7c15ULL) ^ ticks ^
        (static_cast<std::uint64_t>(GetCurrentProcessId()) << 32);
    if (!boot || boot == previousBoot) {
        boot = previousBoot+1;
        if (!boot) boot = 1;
    }
    h.magic=Magic; h.version=Version; h.headerBytes=sizeof(Header);
    h.slotBytes=sizeof(Slot); h.capacity=Capacity; h.bootId=boot;
    h.writeSequence=0; h.online=1;
    std::memset(h.reserved,0,sizeof(h.reserved));
    EndWrite(h.guard,odd);
    mapping=handle;
    image=mapped;
    return true;
}

void Shutdown() noexcept
{
    if (!image) return;
    Header& h=image->header;
    const auto odd=BeginWrite(h.guard);
    h.online=0;  // Retained mappings can still drain the last committed batch.
    EndWrite(h.guard,odd);
    image=nullptr;
    RtCloseHandle(mapping);
    mapping=nullptr;
    frequency=0;
    clockAnchor={};
}

bool Publish(const Event& event) noexcept
{
    if (!image) return false;
    Header& h = image->header;
    if (h.writeSequence == (std::numeric_limits<std::uint64_t>::max)()) return false;
    const auto sequence=h.writeSequence+1;
    Slot& slot=image->slots[(sequence-1) % Capacity];
    const auto odd=BeginWrite(slot.guard);
    slot.reserved=0;
    slot.sequence=sequence;
    slot.bootId=h.bootId;
    slot.event=event;
    EndWrite(slot.guard,odd);
    // Advance the advertised tail only after the complete slot is visible.
    const auto headerOdd=BeginWrite(h.guard);
    h.writeSequence=sequence;
    EndWrite(h.guard,headerOdd);
    return true;
}

Stamp AtMonoUs(std::uint64_t monoUs) noexcept
{
    Stamp result{monoUs,0};
    if (!monoUs || !clockAnchor.monoUs || !clockAnchor.utcMs) return result;
    if (monoUs >= clockAnchor.monoUs) {
        result.utcMs=clockAnchor.utcMs+(monoUs-clockAnchor.monoUs)/1000;
    } else {
        const auto delta=clockAnchor.monoUs-monoUs;
        const auto ms=delta/1000 + (delta%1000 != 0 ? 1U : 0U);
        if (ms < clockAnchor.utcMs) result.utcMs=clockAnchor.utcMs-ms;
    }
    return result;
}

Stamp Now() noexcept
{
    LARGE_INTEGER count{};
    std::uint64_t us=0;
    if (!frequency || !RtQueryPerformanceCounter(&count) ||
        !EDMAnalogInput::Publisher::QpcMicroseconds(count.QuadPart,frequency,us)) return {};
    return AtMonoUs(us);
}

void SetText(char* destination,std::size_t width,const char* source,std::uint32_t& flags) noexcept
{
    if (!destination || !width) {
        if (source && *source) flags |= TextTruncated;
        return;
    }
    const auto* p=reinterpret_cast<const unsigned char*>(source ? source : "");
    std::size_t used=0;
    while (*p) {
        const unsigned valid=Utf8Width(p);
        const unsigned need=valid ? valid : 4U;
        if (width-used <= need) {
            flags |= TextTruncated;
            break;
        }
        if (valid) {
            std::memcpy(destination+used,p,valid);
            p+=valid;
        } else {
            constexpr char hex[]="0123456789ABCDEF";
            destination[used]='\\'; destination[used+1]='x';
            destination[used+2]=hex[*p >> 4]; destination[used+3]=hex[*p & 15U];
            ++p;
        }
        used+=need;
    }
    std::memset(destination+used,0,width-used);
}
}
