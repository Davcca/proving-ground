#pragma once
#include <cstdint>
#include <vector>
namespace pg::art {
// One repeat of broken stone sealed into a wearing course. At the fine
// paving scale a texel spans about 1 mm. RG store surface slopes, B
// stores local brightness and A the exposed area of the chips.
inline constexpr int chipSize=1024;
std::vector<uint8_t> chipTile();
// Add the thin seams left by repairs in the unused noise channel.
void tarLines(std::vector<uint8_t>& rgba,int side);
}
