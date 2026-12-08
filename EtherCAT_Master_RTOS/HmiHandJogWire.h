#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>

namespace HmiHandJog
{
    // A separate mapping. The HOLD inspection and legacy PLC wire layouts stay intact.
    constexpr std::uint32_t Magic = 0x314A4248U; // HBJ1
    constexpr std::uint32_t Ready = 2U;
    constexpr std::uint64_t LeaseMs = 250U;
    constexpr std::int32_t AxisCount = 8;
    constexpr std::uint32_t CanBegin = 1U;
    constexpr std::uint32_t Active = 2U;
    constexpr std::uint32_t Stopping = 4U;

    enum class Kind : std::uint32_t { Begin = 1U, Renew = 2U, Stop = 3U };
    enum class Result : std::uint32_t { Accepted = 1U, Rejected = 2U };

    struct alignas(8) Request
    {
        std::uint64_t boot, issuedMs, token, sequence;
        std::int32_t axis, direction;
    };

    struct alignas(8) Page
    {
        std::uint32_t magic, bytes;
        std::uint64_t boot, clockMs;
        std::uint32_t commandState;
        Kind commandKind;
        Request command;
        std::uint64_t acknowledgementToken, acknowledgementSequence;
        Result disposition;
        std::uint32_t capabilities;
    };

    static_assert(sizeof(Page) == 96U, "Hand-JOG ABI size.");
    static_assert(offsetof(Page, boot) == 8U && offsetof(Page, clockMs) == 16U, "Hand-JOG status clock offsets.");
    static_assert(offsetof(Page, commandState) == 24U && offsetof(Page, commandKind) == 28U, "Hand-JOG command header offsets.");
    static_assert(offsetof(Page, command) == 32U && offsetof(Page, acknowledgementToken) == 72U, "Hand-JOG command body offsets.");
    static_assert(offsetof(Page, acknowledgementSequence) == 80U && offsetof(Page, disposition) == 88U, "Hand-JOG acknowledgement offsets.");
    static_assert(offsetof(Page, capabilities) == 92U, "Hand-JOG capability offset.");

    // Owned by the native NCPLC thread. A timed-out or released press has no
    // renewal path, even if a queued frame arrives after the RT stop completes.
    class Lease
    {
    public:
        bool Fresh(std::uint64_t now, std::uint64_t boot, const Request& r) noexcept
        {
            if (!boot || r.boot != boot || !r.token || !r.sequence ||
                !now || !r.issuedMs || r.issuedMs > now || now - r.issuedMs >= LeaseMs ||
                r.issuedMs > (std::numeric_limits<std::uint64_t>::max)() - LeaseMs ||
                r.sequence <= m_lastSequence)
                return false;
            m_lastSequence = r.sequence;
            return true;
        }

        bool CanStart(const Request& r) const noexcept
        {
            return !m_token && r.token && r.token != m_lastToken &&
                r.axis >= 0 && r.axis < AxisCount && (r.direction == -1 || r.direction == 1);
        }

        void Start(const Request& r) noexcept
        {
            m_token = r.token;
            m_lastToken = r.token;
            m_axis = r.axis;
            m_direction = r.direction;
            m_deadlineMs = r.issuedMs + LeaseMs;
        }

        bool Renew(const Request& r) noexcept
        {
            if (!IsActive() || r.token != m_token || r.axis != m_axis ||
                r.direction != m_direction || r.issuedMs + LeaseMs <= m_deadlineMs)
                return false;
            m_deadlineMs = r.issuedMs + LeaseMs;
            return true;
        }

        bool Stop(const Request& r) noexcept
        {
            if (!m_token || r.token != m_token || r.direction != 0) return false;
            Revoke();
            return true;
        }

        void Tick(std::uint64_t now, bool permit) noexcept
        {
            if (IsActive() && (!permit || !now || now >= m_deadlineMs)) Revoke();
        }

        void Revoke() noexcept { m_deadlineMs = 0U; }
        bool IsActive() const noexcept { return m_token && m_deadlineMs; }
        bool IsStopping() const noexcept { return m_token && !m_deadlineMs; }
        std::int32_t Axis() const noexcept { return m_axis; }
        std::int32_t Direction() const noexcept { return m_direction; }

        void CompleteStop() noexcept
        {
            if (!IsStopping()) return;
            m_token = 0U;
            m_axis = -1;
            m_direction = 0;
        }

    private:
        std::uint64_t m_token = 0U, m_lastToken = 0U, m_lastSequence = 0U, m_deadlineMs = 0U;
        std::int32_t m_axis = -1, m_direction = 0;
    };

    Page* Get() noexcept;
    void SetPriorityBlock(bool blocked) noexcept;
    bool TakePriorityBlock() noexcept;
}
