#pragma once
#include "mesh.hpp"
#include "panelview.hpp"
namespace pg::art::luggage {
// The inner pressing follows the lid. The scuff plate, lamp wells,
// loading floor and body-side pivots remain on the rear quarter.
void equipment(Mesh&);
void linkage(Mesh&,const PanelView&);
}
