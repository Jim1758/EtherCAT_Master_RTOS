#pragma once
#include "AlarmManager.h"
#include <array>
#include <atomic>
#include <cstdint>

// One NC producer, one RT producer and one NC acknowledger. Each producer stages
// the exact 32-bit epoch in its own pair of banks. A single CAS elects the bank,
// full 31-bit sequence, cause and axis together. A losing proposal cannot change
// the pending alarm. Acknowledgement only clears bit 63, as before.
class MotionMappingAlarmMailbox
{
public:
    enum class Writer : unsigned { NC, RT };
    struct Entry {
        std::uint64_t sequence = 0;
        std::uint32_t epoch = 0;
        int code = 0;
        int axis = -1;
        bool pending = false;
        Writer writer = Writer::NC;
    };
    static constexpr std::uint64_t Pending = 1ULL << 63;
    static constexpr std::uint32_t MaxSequence = 0x7fffffffU;

    std::uint64_t load(std::memory_order order) const noexcept { return publication.load(order); }

    bool Publish(std::uint32_t epoch, int code, int axis, Writer writer) noexcept
    {
        if (!epoch || code <= 0 || code > 65535) return false;
        auto previous = publication.load(std::memory_order_acquire);
        if (previous & Pending) return false;
        const auto oldSequence = static_cast<std::uint32_t>(previous >> 32);
        const auto next = oldSequence == MaxSequence ? 1U : oldSequence + 1U;
        const unsigned lane = static_cast<unsigned>(writer) * 2U;
        const unsigned bank = (previous & 3U) == lane ? lane + 1U : lane;
        const unsigned axisField = (axis >= 0 && axis < 127) ? static_cast<unsigned>(axis + 1) : 0U;
        epochs[bank].store((static_cast<std::uint64_t>(next) << 32) | epoch, std::memory_order_release);
        const auto word = Pending | (static_cast<std::uint64_t>(next) << 32) |
            (static_cast<std::uint64_t>(code) << 10) | (axisField << 2) | bank;
        return publication.compare_exchange_strong(previous, word, std::memory_order_acq_rel, std::memory_order_acquire);
    }

    Entry Read() const noexcept
    {
        // NC owns ACK. Only an independent diagnostic reader can overlap two
        // complete ACK/new-request transactions and see its old bank reused.
        for (unsigned attempt = 0; attempt < 3; ++attempt) {
            const auto word = publication.load(std::memory_order_acquire);
            if (!word) return {};
            const auto sequence = (word >> 32) & MaxSequence;
            const auto stamp = epochs[word & 3U].load(std::memory_order_acquire);
            if ((stamp >> 32) != sequence) continue;
            return {sequence, static_cast<std::uint32_t>(stamp),
                    static_cast<int>((word >> 10) & 0xffffU),
                    static_cast<int>((word >> 2) & 0xffU) - 1, (word & Pending) != 0, (word & 2U) ? Writer::RT : Writer::NC};
        }
        return {};
    }

    // Only the NC task submits and acknowledges a synchronous producer call.
    // A new NC publication between its entry and return belongs to that call.
    int ResolveNCDispatch(int fallback, std::uint32_t expectedEpoch,
                          std::uint64_t entrySequence, int& axis) const noexcept
    {
        if (fallback != AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY || !expectedEpoch) return fallback;
        const Entry request = Read();
        if (!request.pending || request.writer != Writer::NC || request.epoch != expectedEpoch ||
            request.sequence == entrySequence) return fallback;
        axis = request.axis;
        return request.code;
    }

    bool Acknowledge(std::uint64_t sequence) noexcept
    {
        if (!sequence || sequence > MaxSequence) return false;
        auto word = publication.load(std::memory_order_acquire);
        if (!(word & Pending) || ((word >> 32) & MaxSequence) != sequence) return false;
        return publication.compare_exchange_strong(word, word & ~Pending, std::memory_order_acq_rel, std::memory_order_acquire);
    }

private:
    std::array<std::atomic<std::uint64_t>,4> epochs{{ {0ULL}, {0ULL}, {0ULL}, {0ULL} }};
    std::atomic<std::uint64_t> publication{0ULL};
};
