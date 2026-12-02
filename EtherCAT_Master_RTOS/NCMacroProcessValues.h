#pragma once
#include <array>
#include <cstdint>
#include <limits>
#include <cmath>

namespace NCMacroProcess
{
    constexpr int First=1001, Last=1050;
    constexpr unsigned Version=1U;

    inline bool IsMapped(int id) noexcept
    {
        return (id>=1001&&id<=1019)||(id>=1021&&id<=1028)||
               (id>=1031&&id<=1038)||(id>=1040&&id<=1050);
    }
    inline double Unavailable() noexcept { return (std::numeric_limits<double>::quiet_NaN)(); }

    // Written by the Motion owner from one validated feedback pass on request.
    struct Axes {
        std::array<double,8> mcs{}, unwrapped{};
        std::uint64_t capturedUs=0, tick=0;
        unsigned installed=0, valid=0;
    };

    struct Values {
        std::array<double,Last-First+1> cells;
        Values() noexcept
        {
            cells.fill(Unavailable());
            at(1002)=at(1005)=at(1018)=at(1041)=at(1042)=at(1043)=0.0;
            at(1040)=Version;
            at(1050)=0.0;
        }
        double& at(int id) noexcept { return cells[static_cast<unsigned>(id-First)]; }
        // QPC domains are the same. Reader clock is rounded down to whole ms.
        static bool Age(std::uint64_t nowMs,std::uint64_t capturedUs,std::uint64_t& ageMs) noexcept
        {
            if (!capturedUs||capturedUs/1000U>nowMs) return false;
            ageMs=nowMs-capturedUs/1000U;
            return true;
        }
        template<class Convert> void SetAxes(const Axes& axes,std::uint64_t nowMs,bool clockValid,Convert inverse)
        {
            at(1041)=axes.installed;
            std::uint64_t ageMs=0;
            if (!clockValid||!axes.tick||!Age(nowMs,axes.capturedUs,ageMs)||ageMs>50U) return;
            const unsigned valid=axes.valid&axes.installed;
            unsigned mcsMask=0,wcsMask=0;
            for(unsigned i=0;i<8;++i) if((valid&(1U<<i))&&std::isfinite(axes.mcs[i])&&std::isfinite(axes.unwrapped[i])){
                mcsMask|=1U<<i;
                at(1031+i)=axes.mcs[i];
            }
            at(1042)=mcsMask;
            // Rotations and eccentric compensation may couple axes. Do not use
            // one missing input as a zero in any inverse coordinate.
            if (!mcsMask || mcsMask!=axes.installed) return;
            std::array<double,8> wcs{};
            inverse(axes.mcs.data(), axes.unwrapped.data(), wcs.data());
            for(unsigned i=0;i<8;++i) if((mcsMask&(1U<<i))&&std::isfinite(wcs[i])){
                wcsMask|=1U<<i;
                at(1021+i)=wcs[i];
            }
            at(1043)=wcsMask;
        }
    };
}
