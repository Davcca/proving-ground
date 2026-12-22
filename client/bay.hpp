#pragma once
#include "mesh.hpp"
#include "crash.hpp"
namespace pg::art::bay {
// Surveyed packaging points in the closed body coordinates. The two
// strut ball centres are also the endpoints for the animated assembly.
using lids::upper;
using lids::lower;
inline constexpr V hinge(int s){return bonnetPivot+Y*(.685*s);}
inline constexpr V catchPin{3.565,0,.59};
inline constexpr V coolingOrigin{3.243,0,.336};
inline M coolingAxes(){return ry(-.625);}
inline constexpr double openAngle=lids::frontLimit;
void equipment(Mesh&);
void struts(Mesh&,double angle);
}
