#pragma once

namespace G80Groove
{
enum ToolMode : unsigned { Ball=0U, RoundElectrode=1U, RectangularElectrode=2U };

// A single immutable O5000 invocation. All lengths are native millimetres.
struct Options {
    unsigned axis=0U, toolMode=Ball;
    bool enabled=false, mechanical=false, sameSide=false;
    double ballDiameter=0.0, sizeX=0.0, sizeY=0.0, sizeZ=0.0;
    double depth=0.0, nominalWidth=0.0, slowAllowance=0.5, indexClearance=0.0;
    double tolerance = 0.0;
};
}
