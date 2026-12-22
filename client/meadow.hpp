#pragma once
#include "mesh.hpp"

namespace pg::art::meadow {
// One instance is rooted in the physical surface. Heights and gradients
// are in metres and the same base is shared across all detail levels.
struct Root {
    F3 at;
    uint32_t color;
    float cosine,sine,dx,dy;
};
static_assert(sizeof(Root)==32);
struct Patch {
    V center,extent;
    double radius;
    uint32_t first,count;
    bool branch=false;
};
struct Field {
    std::vector<Root> roots;
    std::vector<Patch> patches;
    void seed();
};
// Nested sets of blades. A shorter index prefix draws the same plant
// without the blades which are already below the distance threshold.
struct Tuft {
    Mesh mesh;
    std::array<uint32_t,3> counts{};
    Tuft();
};
inline constexpr double limits[3]={58.,28.,14.};
inline constexpr int size=768;
std::vector<uint8_t> weave();
} // namespace pg::art::meadow
