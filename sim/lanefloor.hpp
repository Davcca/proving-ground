#pragma once
#include "site.hpp"
#include <memory>
namespace pg::builder {
// Immutable. A geometry request is independent of the currently displayed
// design, a parallel replay job, the weather and both surface choices.
std::shared_ptr<const Site::Relief> floorMesh(Track track);
}
