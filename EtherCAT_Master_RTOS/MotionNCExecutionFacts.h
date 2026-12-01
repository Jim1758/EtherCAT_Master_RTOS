#pragma once

#include "EDMExecutionFeedbackChannel.h"
#include "MotionCommandRing.h"

// Single motion-runtime writer, single NC-task reader. Counts come from the
// active physical parent (periodic and forced completions have separate owners).
struct MotionNCExecutionFact
{
    std::uint64_t sequence=0, dispatch=0, session=0;
    std::uint64_t startedUs=0, eSinceUs=0, observedUs=0;
    std::uint64_t periodic=0, forced=0;
    int firstE=-1, currentE=-1;
    bool terminal=false, incomplete=false;
};

constexpr std::size_t MotionNCExecutionFactCapacity=128;

class MotionNCExecutionFacts
{
public:
    void Start(std::uint64_t dispatch,std::uint64_t session,int e,std::uint64_t monoUs) noexcept
    {
        current_={};
        current_.dispatch=dispatch;
        current_.session=session;
        current_.startedUs=current_.eSinceUs=monoUs;
        current_.firstE=current_.currentE=e>0?e:-1;
        Publish(monoUs);
    }

    void AcceptedE(int e,std::uint64_t monoUs) noexcept
    {
        if(!current_.dispatch||current_.terminal||e<=0||current_.currentE==e)return;
        current_.currentE=e;
        current_.eSinceUs=monoUs;
        Publish(monoUs);
    }

    void Observe(std::uint64_t session,std::uint64_t periodic,std::uint64_t forced,
                 bool terminal,std::uint64_t monoUs) noexcept
    {
        if(!current_.dispatch||session!=current_.session||current_.terminal)return;
        if(current_.periodic==periodic&&current_.forced==forced&&!terminal)return;
        current_.periodic=periodic;
        current_.forced=forced;
        current_.terminal=terminal;
        Publish(monoUs);
    }

    // A full queue never stalls motion. Its latest missed absolute state is
    // recoverable even if no more activity occurs. Merge by writer sequence,
    // so a mid-drain refill cannot move an older E behind a newer one.
    template<class Consumer>
    void Drain(Consumer&& accept) noexcept
    {
        MotionNCExecutionFact missed{};
        const auto currentDrop=missed_.Current();
        bool haveMiss=currentDrop.Ready()&&currentDrop.publication!=seenDrop_;
        if(haveMiss){
            const auto read=missed_.Read(missed);
            haveMiss=read.Ready();
            if(haveMiss)seenDrop_=read.publication;
        }
        auto emit=[&](const MotionNCExecutionFact& f){
            if(f.sequence>readSequence_){
                readSequence_=f.sequence;
                accept(f);
            }
        };
        MotionNCExecutionFact next{};
        for(std::size_t n=0;n<MotionNCExecutionFactCapacity&&queue_.ConsumerTryPop(next);++n){
            if(haveMiss&&missed.sequence<next.sequence){emit(missed);haveMiss=false;}
            emit(next);
        }
        if(haveMiss)emit(missed);
    }

private:
    void Publish(std::uint64_t monoUs) noexcept
    {
        current_.observedUs=monoUs;
        current_.sequence=++writeSequence_;
        if(!monoUs||current_.firstE<0)current_.incomplete=true;
        if(!queue_.ProducerTryPush(current_)){
            current_.incomplete=true;
            (void)missed_.Publish(current_);
        }
    }
    FixedCapacitySpscRing<MotionNCExecutionFact,MotionNCExecutionFactCapacity> queue_{};
    EDM53::Channel<MotionNCExecutionFact,128U> missed_{};
    MotionNCExecutionFact current_{};
    std::uint64_t writeSequence_=0;
    std::uint64_t seenDrop_=0,readSequence_=0; // NC-only cursors
};
