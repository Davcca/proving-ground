#pragma once
#include "valley.hpp"

namespace pg::timber {
// Plan distances. The west branch of the north access road forks just
// below its timing beam. There is a level run-in at either end.
constexpr double width=3.45,edge=4.65;
constexpr double lead=102.,runout=74.;
constexpr bool bounds(double x,double y){return x>25.&&x<1475.&&y>1206.&&y<1610.;}
struct Crest {double first,last;};
constexpr Crest crests[]={{249.,249.},{1146.,1146.},{2927.,2969.}};
using alpine::Point;
using alpine::Fix;
using alpine::Bend;
using Slopes=alpine::Pass::Slopes;
struct Zone {
    double start,end;
    Surface terrain;
    const char* name;
};
class Roadbook {
public:
    Roadbook();
    Point at(double s)const;
    Fix locate(V p)const;
    alpine::Reading read(V position,V forward)const;
    // Signed displacement from the original uniform alpine grid.
    double relief(double x,double y)const;
    void slopes(double x,double y,double radius,Slopes&)const;
    const std::vector<Point>& knots()const{return points;}
    const std::vector<Bend>& turns()const{return bends;}
    double length()const{return points.back().metres;}
    double finish()const{return length()-runout;}
    double halfWidth(double s)const{return width+10.55*smooth(length()-68.,length()-24.,s);}
    const Zone& zone(double s)const;
    Surface surface(Fix f)const;
    const std::vector<Zone>& sections()const{return zones;}
private:
    struct Cell {float s=-1.,h=0.;};
    static constexpr int x0=20,y0=1200;
    static constexpr double dx=.625;
    static constexpr int cols=int(1460./dx)+1,rows=int(420./dx)+1;
    static constexpr int step=8,n=(cols-1)/step,m=(rows-1)/step;
    static constexpr double tile=step*dx;
    std::vector<Cell> field;
    std::vector<Slopes> blocks;
    std::vector<Point> points;
    std::vector<Bend> bends;
    std::vector<Zone> zones;
    double spacing=0.;
    void survey();
    void heights(const alpine::Pass& pass);
    void boundsForTiles();
};
const Roadbook& road();
inline double distance(){return road().finish()-lead;}
inline double line(int gate,bool back=false){return lead+distance()*double(back?6-gate:gate)/6.;}
constexpr const char* section(int i,bool back){
    constexpr const char* name[]={"Spring","West hairpin","The cut","Crests","Ridgeline","Wind farm"};
    return name[back?5-i:i];
}
void furnish(Site&);
}
