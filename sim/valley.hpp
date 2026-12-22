#pragma once
#include "site.hpp"
namespace pg::alpine {
// Road metres start at the foot of the north access road. The surveyed
// coordinate is plan distance so it also works on maps and in a replay.
constexpr double width=4.5,edge=6.4;
constexpr double lowLine=159.,runout=194.;
struct Point {
    V at,dir;
    double metres=0.,bank=0.,curve=0.;
};
struct Fix {
    double s=0.,d=1.e6,gap=1.e6;
    bool near(double r)const{return gap<=r;}
};
struct Bend {
    double first=0.,last=0.,apex=0.,turn=0.,radius=0.;
};
struct Reading {
    Fix fix;
    bool down=false,trail=false;
    const char* warning=nullptr;
    double elevation=0.,grade=0.,remaining=0.;
    // Distance to the entry, angle in radians (positive left) and
    // smallest radius in metres. After the apex call the next bend.
    double next=0.,turn=0.,radius=0.;
    bool active()const{return fix.near(46.);}
    bool hairpin()const{return abs(turn)>2.02&&radius<80.;}
    int severity()const{return !turn?0:hairpin()?4:radius<(trail?45.:87.)?3:radius<(trail?88.:153.)?2:1;}
    const char* label()const{
        if(warning)return warning;
        switch(severity()){
            case 4:return turn>0.?"Hairpin left":"Hairpin right";
            case 3:return turn>0.?"Sharp left":"Sharp right";
            case 2:return turn>0.?"Left bend":"Right bend";
            case 1:return turn>0.?"Easy left":"Easy right";
            default:return trail?(down?"Junction":"Wind farm"):(down?"North gate":"Summit");
        }
    }
};
class Pass {
public:
    Pass();
    Point at(double s)const;
    Fix locate(V p)const;
    Reading read(V position,V forward)const;
    const std::vector<Bend>& turns()const{return bends;}
    double length()const{return points.back().metres;}
    double topLine()const{return length()-runout;}
    double rise()const{return points.back().at.z;}
    double halfWidth(double s)const{return width+11.5*smooth(length()-76.,length()-32.,s);}
    double natural(double x,double y)const;
    double ground(double x,double y,bool forest=true)const;
    // Bound both gradient components throughout a square.
    // Outside the spline's interior the analytic fallback must be used.
    struct Slopes {
        V lower,upper;
        V limits()const{return {max(abs(lower.x),abs(upper.x)),max(abs(lower.y),abs(upper.y))};}
    };
    bool slopeBox(double x,double y,double radius,Slopes& bound,bool forest=true)const;
    Surface surface(double x,double y,bool forest=true)const;
    // Continuous grass → exposed stone → snow index. Tire compounds
    // use the midpoint of the same transitions as the shaded hillside.
    static double cover(V p,V normal);
    // Signed lateral position and distance serve both physics and the
    // renderer. No operations on the tire path require a nearest-point scan.
    const std::vector<Point>& knots()const{return points;}
    static constexpr int originX=-400,originY=1200,span=2800;
    static constexpr double spacing=2.5;
    static constexpr int cells=int(span/spacing),side=cells+1;
    static constexpr bool covers(double x,double y){
        return y>=originY&&y<originY+span&&x>originX&&x<originX+span;
    }
    static constexpr bool district(double x,double y){
        return y>=apron&&y<3400&&x>40.&&x<1960.;
    }
private:
    struct Cell {float h=0.,s=0.,d=1.e6f;};
    std::vector<Cell> grid;
    std::vector<Point> points;
    std::vector<Bend> bends;
    double interval=0.;
    void survey();
    void heights();
    const Cell* cell(double&,double&)const;
};
const Pass& pass();
// Distant ridges, also used to close the outside edge of the survey.
double surrounding(double x,double y);
double oldHills(double x,double y);
void furnish(Site& site);
}
