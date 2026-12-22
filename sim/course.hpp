#pragma once
#include "site.hpp"
namespace pg::course {
inline constexpr Rect quarry{728,35,264,317};
inline constexpr bool compact(Location l){return l>=Location::DryGrade&&l<Location::Sweep;}
struct Lane {
    Location start;
    Sign legend;
    Surface surface;
    constexpr double y()const{return pg::start(start).p.y;}
};
inline constexpr Lane climbs[]={
    {Location::DryGrade,Sign::DryGrade,Surface::Dry},
    {Location::WetGrade,Sign::WetGrade,Surface::Wet},
    {Location::ShaleGrade,Sign::ShaleGrade,Surface::Gravel},
    {Location::SnowGrade,Sign::SnowGrade,Surface::Snow},
    {Location::IceGrade,Sign::IceGrade,Surface::Ice},
    {Location::SplitGrade,Sign::SplitGrade,Surface::Dry}
};
inline constexpr Lane rough[]={
    {Location::Ruts,Sign::Ruts,Surface::Mud},{Location::Garden,Sign::Garden,Surface::Rock},
    {Location::Articulation,Sign::Articulation,Surface::Gravel},{Location::Rollers,Sign::Rollers,Surface::Concrete}
};
inline constexpr double summit=861.,grade=.20;
inline constexpr V bowl{788.,92.};
inline constexpr double bowlLine=32.;
struct Opening {double x,y,width;constexpr V center()const{return {x,y};}};
// Pairs of upright cones separate the entry, lane change and recovery.
inline constexpr Opening evasive[]={
    {209.,465.,3.10},{215.,465.,3.10},{221.,465.,3.10},
    {234.5,468.7,3.54},{240.,468.7,3.54},{245.5,468.7,3.54},
    {258.,465.,3.64},{264.,465.,3.64},{270.,465.,3.64}
};
inline constexpr Opening docks[]={
    {1624,170,9},{1664,179,8},{1704,163,9},{1744,179,8},{1784,163,8},{1824,175,8},{1864,170,7}
};
inline constexpr Opening clearance[]={
    {1625,265,5.4},{1664,265,4.5},{1703,265,3.7},{1742,265,3.2},{1781,265,2.85},{1820,265,2.6},{1859,265,2.42}
};
inline constexpr V bends[]={
    {945,904},{980,916},{1020,896},{1060,915},{1100,896},{1140,912},{1180,904}
};
struct Jump {
    double y,rise,up,lip,drop,gap,land,entry,recovery;
    constexpr double takeoff()const{return up+lip;}
    constexpr double landing()const{return takeoff()+gap;}
};
inline constexpr Jump jumps[]={
    {883,1.35,734,22.,1.39,5.9,18.,12.,9.},
    {923,3.78,731,31.,4.23,18.6,39.,18.,17.}
};
} // namespace pg::course
