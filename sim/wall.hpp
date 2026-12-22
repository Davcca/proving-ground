#pragma once
#include "math.hpp"
namespace pg {
// Addressing follows the recorded force transducers. K-01 is the first
// channel. Pitch, height above ground and transverse sign are our assumed
// installation for this barrier. The solver sees the ordinary rigid wall.
struct WallGrid {
    static constexpr int cols=16,rows=11,size=cols*rows;
    static constexpr double pitch=.125,base=.080;
    static constexpr double z(int row){return base+pitch*(row+.5);}
    static constexpr double y(int col){return pitch*(col+.5-cols*.5);}
    static constexpr char name(int index){return char('K'-index/cols);}
    static constexpr int number(int index){return index%cols+1;}
    std::array<double,size> cell{};
    double outside=0.;
    bool operator==(const WallGrid&)const=default;
    // Partition a finite contact patch, conserving the signed impulse.
    // Box integration over each tile avoids flicker as its centre crosses
    // a cell boundary. The support width is at most one tile on either axis.
    void add(double transverse,double height,double ns,double radius){
        double w=clamp(2.*radius,.014,pitch)/pitch;
        double x=transverse/pitch+cols*.5-.5*w;
        double h=(height-base)/pitch-.5*w;
        if(x>=cols||h>=rows||x<=-w||h<=-w){outside+=ns;return;}
        int c=int(std::floor(x)),r=int(std::floor(h));
        double ax=sat((c+1.-x)/w),ay=sat((r+1.-h)/w);
        for(int j=0;j<=1;++j)for(int i=0;i<=1;++i){
            double value=ns*(i?1.-ax:ax)*(j?1.-ay:ay);
            if(c+i>=0&&c+i<cols&&r+j>=0&&r+j<rows)cell[(r+j)*cols+c+i]+=value;
            else outside+=value;
        }
    }
    double sum()const{
        double v=0;
        for(double x:cell)v+=x;
        return v;
    }
    bool valid()const{
        if(!(abs(outside)<1.e12))return false;
        for(double x:cell)if(!(abs(x)<1.e12))return false;
        return true;
    }
};
}
