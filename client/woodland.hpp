#pragma once
#include "mesh.hpp"

namespace pg::art::woodland {
// Eight full trees and one common distant mesh. Branch geometry uses
// the tree height as its unit. Only the trunk carries a fixed 2.15 m
// shoulder and a separate radius, taken from the collision cylinder.
constexpr int species=8,distant=species;
constexpr int atlasSize=2048,portraitH=768,cell=512;
constexpr double rootRadius=.0157,halfSpan=.5,atlasHeight=1.058;
enum Part:uint32_t { Branch,Foot,Shoulder,Top };
Mesh model(int variety);
std::vector<uint32_t> atlas(const std::array<Mesh,species+1>& models);
struct Instance {
    V at;
    float height,cosine,sine,width,brightness,radius;
    unsigned form;
    Instance(const pg::Tree&);
    V vertex(const Vertex& v)const;
};
struct Stand {
    V center{},extent{};
    size_t first=0,end=0;
};
struct Forest {
    const Site* site=nullptr;
    std::vector<Instance> plants;
    std::vector<Stand> stands;
    void read(const Site& map);
};
} // namespace pg::art::woodland
