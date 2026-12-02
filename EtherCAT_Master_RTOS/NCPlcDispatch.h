// NC producer-owned state for one executing PLC control row.
#pragma once
#include "MacroParser.h"
#include "NCProgramCache.h"
#include "NCPlcExchange.h"
#include <cstdint>

struct NCPlcRowState
{
    NCProgramCommitSnapshot target{};
    std::uint64_t run = 0, ticket = 0, dispatch = 0, plcEpoch = 0;
    std::uint64_t previousMs = 0, elapsedMs = 0;
    std::int32_t value = 0;
    bool active = false, valueReady = false;

    bool Matches(const NCProgramCommitSnapshot& t, std::uint64_t r) const noexcept
    {
        return active && run == r && target.scope == t.scope && target.frameId == t.frameId &&
            target.cacheGeneration == t.cacheGeneration && target.sourcePC == t.sourcePC;
    }
    bool ObserveClock(std::uint64_t now) noexcept
    {
        if (!now || (previousMs && now < previousMs)) return false;
        if (previousMs) elapsedMs += now - previousMs;
        previousMs = now;
        return true;
    }
};

// A PLC callback is bound only during the evaluation of this executing row.
// A lease pins one published scan for all operands; no snapshot survives a tick.
class NCPlcRowReader
{
public:
    explicit NCPlcRowReader(MacroParser& parser) noexcept : m_parser(parser) {}
    ~NCPlcRowReader() noexcept { End(); }
    void End() noexcept
    {
        if (m_bound)
        {
            m_parser.SetPlcReader(nullptr,nullptr);
            NCPlcExchange::Instance().Release(m_lease);
            m_bound=false;
        }
    }
    NCPlcResult Begin() noexcept
    {
        const auto status = NCPlcExchange::Instance().Acquire(m_lease);
        if (status == NCPlcResult::Ok)
        {
            m_parser.SetPlcReader(this, &Read);
            m_bound = true;
        }
        return status;
    }
    std::uint64_t epoch() const noexcept { return m_lease.epoch; }
    NCPlcResult result() const noexcept { return m_result; }
    NCPlcAddress lastAddress() const noexcept { return m_address; }
    double lastValue() const noexcept { return m_value; }
    bool hasAddress() const noexcept { return m_read; }
private:
    static MacroEvalError Read(const void* context, NCPlcAddress address, double& value)
    {
        const auto& reader = *static_cast<const NCPlcRowReader*>(context);
        reader.m_read = true;
        reader.m_address = address;
        reader.m_result = NCPlcExchange::Instance().Read(reader.m_lease,address,value);
        if (reader.m_result != NCPlcResult::Ok) return MacroEvalError::PLC_DATA_UNAVAILABLE;
        reader.m_value = value;
        return MacroEvalError::NONE;
    }
    NCPlcRowReader(const NCPlcRowReader&) = delete;
    NCPlcRowReader& operator=(const NCPlcRowReader&) = delete;
    MacroParser& m_parser;
    NCPlcLease m_lease{};
    bool m_bound = false;
    mutable bool m_read = false;
    mutable NCPlcAddress m_address{};
    mutable NCPlcResult m_result = NCPlcResult::Ok;
    mutable double m_value = 0.0;
};
