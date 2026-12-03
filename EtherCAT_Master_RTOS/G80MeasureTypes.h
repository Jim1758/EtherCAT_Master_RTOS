#pragma once
#include "G80GrooveOptions.h"
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace G80Measure
{
using Point=std::array<double,6>;
enum class Kind : std::uint8_t {
    None, Hole, Boss, Outside, Bore, CircleOutside, Corner, Angle, Reference, Electrode,
    TwoHole, Height, ElectrodeRemeasure
};
enum class ElectrodeMode : std::uint8_t { XYZ, XY, X, Y, XPlus, XMinus, YPlus, YMinus, ZPlus, ZMinus, Bore, Eccentric, Orientation };
constexpr bool Enabled(Kind kind) noexcept { return kind!=Kind::None; }
constexpr unsigned Number(Kind kind) noexcept { return 5000U+static_cast<unsigned>(kind); }

struct Options
{
    Kind kind=Kind::None;
    G80Groove::Options tool{}; // Dimensions, depth D, clearance H, E, shared W/C flags.
    unsigned plane=17U; // Filled from the frozen NC plane.
    unsigned axis=0U; // Native authored axis for a one-axis Boss.
    unsigned quadrant=1U;
    unsigned destination=0U; // W or H record; never a motion axis.
    unsigned axisMask=0U; // Filled by NC: installed XYZ and eligible C participants.
    int direction=1; // Angle datum face is on +normal or -normal.
    ElectrodeMode electrodeMode=ElectrodeMode::XYZ;
    double nominalU=0.0,nominalV=0.0; // R, U as two widths, circle diameter R.
    double nominalAngle=0.0; // Optional fixture/feature angle S, degrees.
    std::array<double,3> angles{{0.0,120.0,240.0}};
    Point desiredWork{}; // V and S filled into selected plane axes by NC.
    Point preparation{}; // Explicit X/Y/Z MCS for O5008.
    Point datum{}; // Frozen G954 virtual MCS for O5009.
    Point second{}; // G210 second hole's nominal XY in machine millimetres.
    std::array<Point,3> heightSites{}; // G211 samples after the starting XY.
    unsigned siteCount = 0U;
    double tolerance = 0.0; // Positive native-mm limit enables the check.
    double electrodeBaselineZ = 0.0;
    bool preparationSpecified=false,datumValid=false;
    bool electrodeBaselineValid = false;
    int action=1;
};

struct Result
{
    Point centerMCS{},parkMCS{},offset{};
    double sizeU=0.0,sizeV=0.0,angleDeg=0.0,errorMm=0.0;
    Point auxiliaryMCS{};
    std::array<double,4> heights{};
    double span = 0.0;
    double electrodeDeltaZ = 0.0;
    unsigned heightCount = 0U;
    unsigned mask=0U,toolMask=0U,touchCount=0U;
    Kind kind=Kind::None;
    bool valid=false,indexed=false,orientationValid=false,virtualCenter=false;
};

inline double TwoHoleCorrection(const Options& options, const Result& result) noexcept
{
    return std::remainder(result.angleDeg - options.nominalAngle, 360.0);
}

struct Leg
{
    Point end{},direction{},contact{};
    bool probe=false;
};
constexpr std::size_t MaxLegs=96U,MaxHits=24U;
struct Plan
{
    std::array<Leg,MaxLegs> legs{};
    std::size_t count=0U;
    Result result{};
    bool Move(const Point& end) noexcept
    {
        if(count==legs.size())return false;
        auto& leg=legs[count++];leg={};leg.end=end;return true;
    }
    bool Probe(const Point& end,const Point& direction,const Point& contact) noexcept
    {
        if(count==legs.size())return false;
        auto& leg=legs[count++];leg={};leg.end=end;leg.direction=direction;leg.contact=contact;leg.probe=true;return true;
    }
    void Clear() noexcept {count=0U;result={};}
};
}
