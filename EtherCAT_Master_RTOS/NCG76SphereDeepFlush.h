#pragma once
#include <cmath>
#include <cstdint>

// EDM306: E6 and E22 each contain at most six decimal places. Multiply their
// exact fixed-point integers, retaining the complete 1e-12 mm product rather
// than rounding a deep excursion to an E-field's six decimal places.
namespace NCG76SphereDeepFlush
{
constexpr std::int64_t Scale=1000000LL;
constexpr std::uint64_t MaximumExactProduct=1ULL<<53U;
inline bool ResolveScaledHeight(std::uint64_t base,std::uint64_t multiplier,
    std::uint64_t maximumHeight,double& height,bool clampToLimit=false) noexcept
{
    height=0.0;
    if(!base||base>maximumHeight||!multiplier||multiplier>20ULL*Scale)return false;
    if(clampToLimit&&multiplier>static_cast<std::uint64_t>(Scale)){
        // floor(maximumHeight * Scale / multiplier), with no overflowing product.
        const auto lastBase=(maximumHeight/multiplier)*Scale+(maximumHeight%multiplier)*Scale/multiplier;
        if(base>lastBase){
            height=static_cast<double>(maximumHeight)/Scale;
            return true;
        }
    }
    if(base>MaximumExactProduct/multiplier)return false;
    const auto product=base*multiplier;
    // Compare the complete product to the declared limit without overflowing
    // by scaling the limit. Keep the product exactly convertible to double.
    if(product/Scale+(product%Scale!=0ULL)>maximumHeight)return false;
    height=static_cast<double>(product)/1000000000000.0;
    return true;
}
inline bool ResolveHeight(double base,double multiplier,std::uint64_t maximumHeight,double& height,bool clampToLimit=false) noexcept
{
    height=0.0;
    if(!std::isfinite(base)||base<=0.0||!std::isfinite(multiplier)||
       multiplier<=0.0||multiplier>20.0)return false;
    const double baseRounded=std::round(base*Scale);
    const double multiplierRounded=std::round(multiplier*Scale);
    if(baseRounded<1.0||baseRounded>MaximumExactProduct||multiplierRounded<1.0||
       baseRounded/Scale!=base||multiplierRounded/Scale!=multiplier)return false;
    return ResolveScaledHeight(static_cast<std::uint64_t>(baseRounded),
        static_cast<std::uint64_t>(multiplierRounded),maximumHeight,height,clampToLimit);
}
}
