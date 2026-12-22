#pragma once
#include "mesh.hpp"
#include "lane.hpp"
#include "soil.hpp"
namespace pg::art {
// Indices for the raised parts of one bay, appended to a static batch.
// Level sections use the original road surface with the new material.
struct BayMesh {
    struct Point {F3 p,n;};
    std::vector<Point> vertices;
    std::vector<uint32_t> indices;
};
static_assert(sizeof(BayMesh::Point)==24);
// Signed lateral distance, actual surface displacement and a weighted
// local direction. Shading coordinates never feed back into the solver.
using Impression=std::array<float,4>;
std::vector<Impression> impressions(const soil::Tile&);
void appendBay(BayMesh& dst,const builder::Bay& bay,int index,const soil::Tile* bed=nullptr);
}
