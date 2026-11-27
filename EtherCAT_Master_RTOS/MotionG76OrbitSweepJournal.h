#pragma once
#include "EDMExecutionFeedbackChannel.h"
#include "MotionExecutionContract.h"
#include "NCG76OrbitCompletion.h"
#include <array>
#include <atomic>
#include <cstdint>

// One RT writer. Sweep evidence is not part of the cyclic motion feedback.
// A slow NC reader catches up from the oldest retained record; its sequence
// identifies any overwritten records without delaying either thread.
class MotionG76OrbitSweepJournal
{
public:
    static constexpr unsigned Capacity=8U;
    using Sweep=NCG76OrbitCompletion::SweepDiagnostic;

    void Publish(const Sweep& sweep,const MotionExecutionIdentity& identity,
                 const MotionOwnerLease& owner) noexcept
    {
        if(!sweep.session||!sweep.sequence||!identity.IsAssigned()||!owner.IsValid())return;
        Record record{};
        record.sweep=sweep;record.identity=identity;record.owner=owner;
        if(records_[(sweep.sequence-1U)%Capacity].Publish(record))
            latest_.store(sweep.sequence,std::memory_order_release);
    }

    bool ReadNext(std::uint64_t session,const MotionExecutionIdentity& identity,
                  const MotionOwnerLease& owner,std::uint64_t after,Sweep& out) const noexcept
    {
        const auto latest=latest_.load(std::memory_order_acquire);
        if(!session||latest<=after)return false;
        const auto next=(latest-after>Capacity)?latest-Capacity+1U:after+1U;
        Record record{};
        if(!records_[(next-1U)%Capacity].Read(record).Ready()||
           record.sweep.session!=session||record.sweep.sequence!=next||
           !identity.Matches(record.identity)||identity.sourceBlockId!=record.identity.sourceBlockId||
           identity.source!=record.identity.source||!owner.Matches(record.owner))return false;
        out=record.sweep;return true;
    }
private:
    struct Record
    {
        Sweep sweep{};
        MotionExecutionIdentity identity{};
        MotionOwnerLease owner{};
    };
    std::array<EDM53::Channel<Record>,Capacity> records_{};
    std::atomic<std::uint64_t> latest_{0ULL};
};
