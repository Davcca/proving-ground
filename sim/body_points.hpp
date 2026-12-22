#pragma once
#include "math.hpp"
namespace pg::body {
// One reconstruction in the game's rear-axle datum. See reports/dimensions.md.
// Distances between holes constrain a fit but do not by themselves locate
// an assembly in the car. Coordinates are estimates in metres.
inline constexpr V lower[]={
    {3.300,.525,.393},{3.021,.401,.355},{2.611,.325,.308},{2.388,.720,.175},
    {.583,.720,.175},{.396,.538,.324},{-.220,.385,.385},{-.620,.4585,.422}
};
inline constexpr V aperture[]={
    {2.295,.800,.743},{2.271,.800,.682},{2.282,.800,.421},{2.308,.800,.363},
    {1.128,.812,.799},{1.132,.812,.745},{1.185,.812,.414},{1.171,.812,.357}
};
inline constexpr V frontBay[]={
    {2.653,.548,.776},{2.965,.509,.729},{3.160,.545,.636},{3.212,.413,.395}
};
inline constexpr V rear[]={
    {-.612,.596,.802},{-.617,.385,.610},{-.617,.384,.426},{-.617,-.532,.426}
};
inline constexpr V top[]={{1.604,.5145,1.296},{.823,.478,1.352}};
inline constexpr V cowl[]={{2.321,.7225,.792},{2.309,.730,.566}};
constexpr V side(V hole,int hand){return {hole.x,hand*hole.y,hole.z};}
}
