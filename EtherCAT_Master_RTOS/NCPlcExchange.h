// A single NC consumer, one PLC scan owner. No allocation or file access on either path.
#pragma once
#include "NCPlcOperand.h"
#include "NCPlcRuntimeFeedback.h"
#include <atomic>
#include <cmath>
#include <cstring>
#include <limits>

std::uint64_t NCPlcClockMs() noexcept;
std::uint64_t NCPlcTimeFromCounter(std::int64_t ticks) noexcept;

enum class NCPlcResult { Ok, Pending, Offline, Stale, Unmapped, ReadOnly, ReadDenied, Range, Cancelled, Busy };
struct NCPlcLease { int slot = -1; std::uint64_t scan = 0, epoch = 0; bool ioFresh = false; };

struct NCPlcPolicy {
    enum : unsigned char { Read = 1, Write = 2, Physical = 4 };
    unsigned char flags[4][1000]{};
    static bool Reserved(NCPlcAddress a) noexcept {
        if(a.bank==NCPlcBank::DR) return a.index==200;
        return a.bank!=NCPlcBank::R || a.index==1 || a.index==2 ||
            (a.index>=100 && a.index<=103) || a.index==200 || a.index==201 ||
            NCPlcRuntimeFeedback::OwnsR(a.index);
    }
};

class NCPlcExchange {
public:
    static NCPlcExchange& Instance() noexcept { static NCPlcExchange instance; return instance; }

    // Boot owner. Maps are immutable until the next startup. An interrupted reader
    // still checks its image generation even if a different configuration comes online.
    void Configure(const NCPlcPolicy& policy) noexcept {
        Stop();
        for(unsigned b=0;b<4;++b) {
            unsigned start=0;
            m_spanCounts[b]=0;
            for(unsigned i=0;i<=1000;++i) {
                unsigned flags=0;
                if(i<1000) {
                    flags=policy.flags[b][i];
                    m_flags[b][i].store(static_cast<unsigned char>(flags),std::memory_order_relaxed);
                }
                if(flags & NCPlcPolicy::Read) continue;
                if(start<i) m_spans[b][m_spanCounts[b]++]={static_cast<std::uint16_t>(start),static_cast<std::uint16_t>(i-start)};
                start=i+1;
            }
        }
        m_online.store(true, std::memory_order_release);
    }

    // Called under the PLC VM ownership lock or before/after callbacks are running.
    // Successful hot reload keeps the boot mapping but retires outstanding writes/leases.
    void NewProgram() noexcept {
        m_epoch.fetch_add(1, std::memory_order_acq_rel);
        m_visible.store(-1, std::memory_order_release);
        m_lastScanMs.store(0,std::memory_order_release);
        m_state.store(0, std::memory_order_release);
        m_appliedState=0;

    }
    void Stop() noexcept { m_online.store(false,std::memory_order_release); NewProgram(); }


    std::uint64_t Epoch() const noexcept { return m_epoch.load(std::memory_order_acquire); }

    NCPlcResult CheckAddress(NCPlcAddress a, bool write) const noexcept {
        const auto bank=static_cast<unsigned>(a.bank);
        if(bank>=4 || a.index>=1000) return NCPlcResult::Range;
        if(!m_online.load(std::memory_order_acquire)) return NCPlcResult::Offline;
        const auto flags=m_flags[bank][a.index].load(std::memory_order_relaxed);
        if(write && (NCPlcPolicy::Reserved(a) || (flags & NCPlcPolicy::Physical))) return NCPlcResult::ReadOnly;
        if(!flags) return NCPlcResult::Unmapped;
        if(write && !(flags & NCPlcPolicy::Write)) return NCPlcResult::ReadOnly;
        if(!write && !(flags & NCPlcPolicy::Read)) return NCPlcResult::ReadDenied;
        return NCPlcResult::Ok;
    }
    bool OwnedWord(NCPlcBank bank, int index) const noexcept {
        return index>=0 && index<1000 && m_online.load(std::memory_order_acquire) &&
            (m_flags[static_cast<unsigned>(bank)][index].load(std::memory_order_relaxed)&NCPlcPolicy::Write)!=0;
    }

    bool AllowsHmiSoftwareRegister(NCPlcAddress address) const noexcept {
        if ((address.bank != NCPlcBank::R && address.bank != NCPlcBank::DR) ||
            address.index >= 1000 || !m_online.load(std::memory_order_acquire) || NCPlcPolicy::Reserved(address))
            return false;
        const auto flags = m_flags[static_cast<unsigned>(address.bank)][address.index].load(std::memory_order_relaxed);
        return (flags & (NCPlcPolicy::Physical | NCPlcPolicy::Write)) == 0;
    }

    NCPlcResult Acquire(NCPlcLease& lease) noexcept {
        if(lease.slot>=0) return NCPlcResult::Busy;
        for(unsigned tries=0;tries<3;++tries) {
            if(!m_online.load(std::memory_order_acquire)) return NCPlcResult::Offline;
            const int slot=m_visible.load(std::memory_order_acquire);
            if(slot<0) return NCPlcResult::Offline;
            int free=0;
            if(!m_images[slot].owner.compare_exchange_strong(free,1,std::memory_order_acquire)) continue;
            const Image& image=m_images[slot];
            if(slot!=m_visible.load(std::memory_order_acquire)) {
                m_images[slot].owner.store(0,std::memory_order_release); continue;
            }
            const bool current=image.epoch==m_epoch.load(std::memory_order_acquire);
            const auto now=NCPlcClockMs();
            if(!current || !Fresh(now,image.timeMs,50U)) {
                m_images[slot].owner.store(0,std::memory_order_release);
                return current ? NCPlcResult::Stale : NCPlcResult::Offline;
            }
            lease.slot=slot; lease.scan=image.scan; lease.epoch=image.epoch;
            lease.ioFresh=Fresh(now,image.ioStampMs,5U);
            return NCPlcResult::Ok;
        }
        return NCPlcResult::Busy;
    }
    void Release(NCPlcLease& lease) noexcept {
        if(lease.slot>=0 && lease.slot<3) m_images[lease.slot].owner.store(0,std::memory_order_release);
        lease.slot=-1; lease.scan=0; lease.epoch=0; lease.ioFresh=false;
    }
    NCPlcResult Read(const NCPlcLease& lease, NCPlcAddress a, double& value) const noexcept {
        const auto check=CheckAddress(a,false);
        if(check!=NCPlcResult::Ok) return check;
        if(lease.slot<0 || lease.slot>=3) return NCPlcResult::Offline;
        const Image& image=m_images[lease.slot];
        if(lease.scan!=image.scan || image.epoch!=m_epoch.load(std::memory_order_acquire)) return NCPlcResult::Cancelled;
        // The PLC scan latches validity with its values; every expression sees the same image.
        if((m_flags[static_cast<unsigned>(a.bank)][a.index].load(std::memory_order_relaxed)&NCPlcPolicy::Physical)
            && !lease.ioFresh) return NCPlcResult::Stale;
        switch(a.bank) {
        case NCPlcBank::I: value=image.i[a.index]!=0; break;
        case NCPlcBank::O: value=image.o[a.index]!=0; break;
        case NCPlcBank::R: value=image.r[a.index]; break;
        case NCPlcBank::DR: value=image.dr[a.index]; break;
        }
        return NCPlcResult::Ok;
    }

    NCPlcResult Submit(NCPlcAddress a, double value, std::uint64_t& ticket, std::uint64_t expectedEpoch=0) noexcept {
        if(ticket) return NCPlcResult::Busy;
        const auto check=CheckAddress(a,true);
        if(check!=NCPlcResult::Ok) return check;
        if(!std::isfinite(value) || std::trunc(value)!=value || value<(-2147483647.0-1.0) || value>2147483647.0)
            return NCPlcResult::Range;
        if(m_state.load(std::memory_order_acquire)!=0) return NCPlcResult::Busy;
        const auto epoch=Epoch();
        if(expectedEpoch && expectedEpoch!=epoch) return NCPlcResult::Cancelled;
        // A read+write row may still pin the published slot containing its RHS.
        // Checking the publication heartbeat here needs no second lease.
        if(m_visible.load(std::memory_order_acquire)<0) return NCPlcResult::Offline;
        const auto lastScan=m_lastScanMs.load(std::memory_order_acquire);
        const auto now=NCPlcClockMs();
        if(!Fresh(now,lastScan,50U)) return NCPlcResult::Stale;
        // The NC dispatch thread alone fills payload. The PLC may access it only
        // after claiming Queued; Cancel never frees a Claimed payload until scan end.
        m_address=a; m_value=static_cast<std::int32_t>(value); m_requestEpoch=epoch;
        m_requestedMs=now;
        ticket=++m_nextTicket;
        std::uint64_t idle=0;
        if(!m_state.compare_exchange_strong(idle,Tag(ticket,Queued),std::memory_order_release)) {
            ticket=0; return NCPlcResult::Busy;
        }
        if(epoch!=m_epoch.load(std::memory_order_acquire)) {
            Cancel(ticket); ticket=0; return NCPlcResult::Cancelled;
        }
        return NCPlcResult::Pending;
    }
    NCPlcResult Poll(std::uint64_t ticket) noexcept {
        auto state=m_state.load(std::memory_order_acquire);
        if(!ticket) return NCPlcResult::Cancelled;
        if((state>>3)!=ticket) {
            // A RESET/hot reload can retire the mailbox after the PLC published
            // its acknowledgement. Preserve that outcome until the next write.
            return m_lastPublishedTicket.load(std::memory_order_acquire)==ticket ?
                NCPlcResult::Ok : NCPlcResult::Cancelled;
        }
        const auto phase=state&7;
        if(phase==Done || phase==Expired || phase==Retired) {
            if(!m_state.compare_exchange_strong(state,0,std::memory_order_acq_rel)) return NCPlcResult::Cancelled;
            if(phase==Done) return NCPlcResult::Ok;
            return phase==Expired ? NCPlcResult::Stale : NCPlcResult::Cancelled;
        }
        if(phase==Queued && !Fresh(NCPlcClockMs(),m_requestedMs,50U) &&
           m_state.compare_exchange_strong(state,0,std::memory_order_acq_rel)) return NCPlcResult::Stale;
        return NCPlcResult::Pending;
    }
    void Cancel(std::uint64_t ticket) noexcept {
        auto state=m_state.load(std::memory_order_acquire);
        while(ticket && (state>>3)==ticket) {
            const bool applying=(state&7)==Claimed;
            if((state&7)==Abandoned) return;
            if(m_state.compare_exchange_strong(state,applying?Tag(ticket,Abandoned):0,std::memory_order_acq_rel))
                return;
        }
    }

    // Only the PLC owner calls these two methods, around the interpreter under
    // its program lock. No per-address polling, allocations or NC-held locks.
    void BeginScan(std::int32_t* r,std::int32_t* dr) noexcept {
        if(!m_online.load(std::memory_order_acquire)) return;
        auto state=m_state.load(std::memory_order_acquire);
        if((state&7)!=Queued) return;
        const auto claimed=(state & ~std::uint64_t(7)) | Claimed;
        if(!m_state.compare_exchange_strong(state,claimed,std::memory_order_acq_rel)) return;
        if(m_requestEpoch!=m_epoch.load(std::memory_order_acquire) ||
           CheckAddress(m_address,true)!=NCPlcResult::Ok) { Finish(claimed,Retired); return; }
        if(!Fresh(NCPlcClockMs(),m_requestedMs,50U)) { Finish(claimed,Expired); return; }
        (m_address.bank==NCPlcBank::R ? r : dr)[m_address.index]=m_value;
        m_appliedState=claimed; // transfer won the race with Cancel
    }
    void PublishScan(const std::uint8_t* i,const std::uint8_t* o,const std::int32_t* r,const std::int32_t* dr,
                     std::uint64_t ioStampMs,std::int32_t r1,std::int32_t r2) noexcept {
        if(!m_online.load(std::memory_order_acquire)) return;
        const auto now=NCPlcClockMs();

        const int current=m_visible.load(std::memory_order_relaxed);
        for(int n=1;n<=3;++n) {
            const int slot=(current+n)%3;
            if(slot==current) continue;
            auto& img=m_images[slot];
            int free=0;
            if(!img.owner.compare_exchange_strong(free,-1,std::memory_order_acquire)) continue;
            CopyMapped(NCPlcBank::I,img.i,i); CopyMapped(NCPlcBank::O,img.o,o);
            CopyMapped(NCPlcBank::R,img.r,r); CopyMapped(NCPlcBank::DR,img.dr,dr);
            img.r[1]=r1; img.r[2]=r2;
            img.timeMs=now; img.epoch=m_epoch.load(std::memory_order_relaxed);
            img.ioStampMs=ioStampMs;
            img.scan=++m_scan;
            img.owner.store(0,std::memory_order_release);
            m_lastScanMs.store(now,std::memory_order_release);
            m_visible.store(slot,std::memory_order_release);
            if(m_appliedState) {
                m_lastPublishedTicket.store(m_appliedState>>3,std::memory_order_release);
                Finish(m_appliedState,Done);
                m_appliedState=0;
            }
            return;
        }
    }
private:
    enum Phase : unsigned { Queued=1, Claimed=2, Done=3, Expired=4, Retired=5, Abandoned=6 };
    static std::uint64_t Tag(std::uint64_t t,Phase p) noexcept { return (t<<3)|p; }
    static bool Fresh(std::uint64_t now,std::uint64_t stamp,unsigned ms) noexcept {
        return stamp && now>=stamp && now-stamp<=ms;
    }
    void Finish(std::uint64_t claimed,Phase terminal) noexcept {
        const auto ticket=claimed>>3;
        if(!m_state.compare_exchange_strong(claimed,Tag(ticket,terminal),std::memory_order_acq_rel)) {
            auto abandoned=Tag(ticket,Abandoned);
            m_state.compare_exchange_strong(abandoned,0,std::memory_order_acq_rel);
        }
    }
    struct Image {
        std::atomic<int> owner{0};
        std::uint64_t scan=0,epoch=0,timeMs=0,ioStampMs=0;
        std::uint8_t i[1000]{},o[1000]{};
        std::int32_t r[1000]{},dr[1000]{};
    };
    struct Span { std::uint16_t first, count; };
    Span m_spans[4][500]{};
    unsigned m_spanCounts[4]{};
    template<class T>
    void CopyMapped(NCPlcBank bank,T* image,const T* live) const noexcept {
        const auto b=static_cast<unsigned>(bank);
        for(unsigned n=0;n<m_spanCounts[b];++n) {
            const auto& s=m_spans[b][n];
            std::memcpy(image+s.first,live+s.first,sizeof(T)*s.count);
        }
    }
    NCPlcExchange()=default;
    std::atomic<bool> m_online{false};
    std::atomic<unsigned char> m_flags[4][1000]{};
    std::atomic<std::uint64_t> m_epoch{1},m_state{0},m_lastPublishedTicket{0};
    std::atomic<std::uint64_t> m_lastScanMs{0};
    std::atomic<int> m_visible{-1};
    Image m_images[3];
    std::uint64_t m_scan=0,m_appliedState=0;
    std::uint64_t m_nextTicket=0,m_requestEpoch=0,m_requestedMs=0;
    NCPlcAddress m_address{}; std::int32_t m_value=0;
};
