#pragma once
#include "model.hpp"
namespace pg::layout {
    struct Lump{double kg; V c,size;};
    constexpr double mid=spec::base*.5;
    inline constexpr Lump hardware[]={
        {485,{mid,0,.225},{2.18,1.43,.152}}, // pack
        {368,{mid,0,.647},{3.92,1.67,.858}}, // shell
        {88,{2.866,0,.392},{.57,.82,.43}}, // front motor & reducer
        {98,{.027,0,.417},{.61,.91,.46}},
        {60,{2.826,0,.293},{.88,1.38,.29}}, // cradles
        {65,{.035,0,.294},{.87,1.34,.32}},
        {64,{3.351,0,.558},{.75,1.70,.47}}, // nose
        {57,{-.502,0,.625},{.89,1.71,.56}}, // trunk
        {72,{1.221,0,1.166},{2.73,1.35,.32}}, // roof and glass
        {170,{1.321,0,.759},{2.53,1.47,.76}}, // cabin
        {113,{1.74,0,.498},{3.24,1.1,.58}} // harness, electronics and ancillaries
    };
}
