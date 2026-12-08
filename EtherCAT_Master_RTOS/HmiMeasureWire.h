#pragma once

#include <cstddef>
#include <cstdint>

namespace HmiMeasure
{
    constexpr std::uint32_t Magic = 0x3152534DU; // MSR1
    // Typed workpiece command discriminator in the existing MDI request header.
    constexpr std::uint32_t MdiRequestMarker = Magic;
    constexpr std::uint32_t RequestPublished = 1U;
    constexpr std::uint32_t MeasurementValid = 1U << 0U;
    constexpr std::uint32_t WorkValid = 1U << 1U;
    constexpr std::uint32_t ParkValid = 1U << 2U;
    constexpr std::uint32_t OrientationValid = 1U << 3U;
    constexpr std::uint32_t Simulated = 1U << 4U;
    constexpr std::uint32_t Indexed = 1U << 5U;
    constexpr std::uint32_t PlaneSelectionSupported = 1U << 6U;

    enum class State : std::uint32_t { None, Running, Held, Completed, Failed, Interrupted };
    enum class WriteState : std::uint32_t { None, AppliedLive, Persisted, SaveFailed };

    struct alignas(8) Page
    {
        std::uint32_t magic, bytes, sequence, flags;
        std::uint64_t boot, clockMs, runToken, programGeneration, sessionId;
        std::uint32_t gCode, action, plane, wcsCode, targetW;
        State state;
        WriteState writeState;
        std::uint32_t alarmCode, faultCode, hitCount, axisMask, phase;
        double machine[3], work[3], park[3], sizeU, sizeV, errorMm, angleDegrees;
    };

    struct alignas(8) Request
    {
        std::uint64_t boot, token, coordinateRevision;
        // The reviewed controller modal is distinct from the cycle geometry.
        std::uint32_t wcsCode, plane, unit, state;
        std::uint32_t gCode, action, targetW, measurementPlane;
    };

    struct alignas(8) Mapping
    {
        Page status;
        Request request;
    };

    static_assert(sizeof(Page) == 208U, "Measurement wire size.");
    static_assert(offsetof(Page, sequence) == 8U && offsetof(Page, flags) == 12U &&
        offsetof(Page, boot) == 16U && offsetof(Page, sessionId) == 48U,
        "Measurement wire identity offsets.");
    static_assert(offsetof(Page, gCode) == 56U && offsetof(Page, state) == 76U &&
        offsetof(Page, writeState) == 80U && offsetof(Page, phase) == 100U,
        "Measurement wire status offsets.");
    static_assert(offsetof(Page, machine) == 104U && offsetof(Page, work) == 128U &&
        offsetof(Page, park) == 152U && offsetof(Page, sizeU) == 176U &&
        offsetof(Page, angleDegrees) == 200U, "Measurement wire value offsets.");
    static_assert(sizeof(Mapping) == 264U && offsetof(Mapping, request) == 208U &&
        offsetof(Request, coordinateRevision) == 16U && offsetof(Request, wcsCode) == 24U &&
        offsetof(Request, state) == 36U && offsetof(Request, targetW) == 48U &&
        offsetof(Request, measurementPlane) == 52U,
        "Measurement request offsets.");

    inline bool IsCode(int code) noexcept
    {
        return code == 80 || (code >= 200 && code <= 207);
    }

    inline bool MatchesRequest(const Request& request, std::uint64_t boot, std::uint64_t token) noexcept
    {
        if (request.state != RequestPublished || !boot || !token ||
            request.boot != boot || request.token != token || !request.coordinateRevision ||
            request.plane < 17U || request.plane > 19U || request.unit > 1U ||
            !(request.gCode == 80U || (request.gCode >= 200U && request.gCode <= 207U)))
            return false;
        // Zero retains the active-plane behavior of existing HMI clients.
        if (request.measurementPlane &&
            (request.gCode == 80U || request.measurementPlane < 17U || request.measurementPlane > 19U))
            return false;
        if (request.gCode == 207U)
            return (request.action == 1U && !request.targetW) ||
                (request.action == 2U && request.targetW >= 1U && request.targetW <= 100U);
        return request.targetW == 0U && request.action <= (request.gCode == 80U ? 3U : 2U);
    }

    inline bool MatchesModal(const Request& request, std::uint64_t coordinateRevision,
        std::uint32_t wcsCode, std::uint32_t plane, bool inch) noexcept
    {
        return request.coordinateRevision == coordinateRevision && request.wcsCode == wcsCode &&
            request.plane == plane && request.unit == (inch ? 1U : 0U);
    }

    struct Admission
    {
        Request request{};
        std::uint64_t generation = 0U, execution = 0U;
        bool consumed = false;

        bool Owns(std::uint64_t sourceGeneration) const noexcept
        {
            return generation != 0U && generation == sourceGeneration;
        }

        bool Consume(std::uint64_t run) noexcept
        {
            if (consumed || !run || execution != run) return false;
            consumed = true;
            return true;
        }
    };

    inline bool MatchesRun(std::uint64_t token, std::uint64_t generation, std::uint64_t execution,
        std::uint64_t reportGeneration, std::uint64_t reportExecution, int sourceCode) noexcept
    {
        return token != 0U && generation != 0U && generation == reportGeneration &&
            execution != 0U && execution == reportExecution && IsCode(sourceCode);
    }

    inline bool MatchesSession(std::uint64_t token, std::uint64_t generation, std::uint64_t execution,
        std::uint64_t reportGeneration, std::uint64_t reportExecution, int sourceCode,
        std::uint64_t session, bool mdiOwner, bool admissionFailed) noexcept
    {
        return MatchesRun(token, generation, execution, reportGeneration, reportExecution, sourceCode) &&
            (session != 0U ? mdiOwner : admissionFailed);
    }

    Page* Get() noexcept;
    Request* GetRequest() noexcept;
}
