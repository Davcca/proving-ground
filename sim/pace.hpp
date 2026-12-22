#pragma once
#include "valley.hpp"

namespace pg {
struct Car;
namespace pace {
// Signed turns and stationing use the same plan distance as the clocks.
// Only the view consumes a Sheet. Steering and pedals belong to the driver.
enum class Mode : uint8_t { Off, Single, Linked, Guide, Count };
inline constexpr const char* names[]={"Off","One note","Linked notes","Notes & pace"};
static_assert(std::size(names)==int(Mode::Count));
enum class Type : uint8_t { Bend, Jump, Triple, Mud, Spring, Rock, Grade, Finish, Turn, Fork, Gate };
struct Marker {
    Type type=Type::Bend;
    double entry=0.,release=0.,sample=0.,exit=0.,turn=0.,radius=0.,grade=0.,bank=0.,limit=0.;
    int severity=0;
};
const std::vector<Marker>& catalogue(bool trail,bool down);
struct Call {
    Marker note{};
    double metres=0.;
    Surface surface{};
    int kmh=0;
    const char* name()const;
};
struct Sheet {
    std::array<Call,2> next{};
    int count=0;
    // The following event can set an earlier braking point than the
    // first note. Keep the actual reason, with its own speed and range.
    Call reason{};
    double brakeIn=0.;
    bool slowing=false;
    bool urgent()const{return slowing&&brakeIn<=0.;}
};
Sheet read(const Car&,const alpine::Reading&,Mode=Mode::Guide);
} // namespace pace
} // namespace pg
