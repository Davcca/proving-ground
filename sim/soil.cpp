#include "soil.hpp"
#include "model.hpp"

namespace pg::soil {
namespace {
struct Behavior {
    double sink;      // limiting pressure sinkage / layer thickness
    double scour;     // extra depth permitted under shear
    double rate;      // stress relaxation, per second
    double spread;    // fraction of rut volume pushed aside
    double gain;      // grip change with compaction
    double drag;      // additional loss coefficient on fresh surface
};
// Phenomenological choices for experiments, not field measurements.
// The wheel angle, normal load, pressure and slip come from the tire.
constexpr Behavior tune(Surface surface){
    switch(surface){
    case Surface::Snow:   return {.80,.12,42.,.18,-.12,.052};
    case Surface::Mud:    return {.55,.36,31.,.74,-.08,.070};
    case Surface::Gravel: return {.34,.27,36.,.58, .22,.033};
    default:return {};
    }
}
inline double begin(int bay){return builder::begin+bay*builder::length;}
inline double looseHeight(const builder::Bay& b,int i,int j){
    double y=j*pitch-builder::half;
    // The line where the halves meet belongs to both meshes. Anchor it
    // when either half is rigid so the last triangle of asphalt never sinks.
    if(!loose(b.material(y))||(j==rows/2&&!loose(Surface(b.right))))return 0.;
    return b.thickness(i*pitch,y);
}
inline int capacityAt(const builder::Bay& b,int i,int j){
    return int(.94*looseHeight(b,i,j)/quantum);
}
}
double Tile::vertex(const builder::Bay& bay,int i,int j)const{
    return bay.rise(i*pitch,j*pitch-builder::half)-get(i,j)*quantum;
}
double Tile::height(const builder::Bay& b,double x,double y)const{
    return b.rise(x,y)-depth(x,y);
}
double Tile::depth(double x,double y)const{
    return quantum*onGrid(x,y,[&](int i,int j){return get(i,j);});
}
double Bed::depression(V p)const{
    if(p.x<builder::begin||p.x>=builder::end||abs(p.y-builder::center)>=builder::half)return 0.;
    int k=builder::Track::index(p.x);
    if(!(touched&(1u<<k)))return 0.;
    return tiles[k].depth(p.x-begin(k),p.y-builder::center);
}
double Bed::height(const Road& r,V p)const{
    if(!bed(r,p))return elevation(r,p);
    int k=r.track.index(p.x);
    return tiles[k].height(r.track.bays[k],p.x-begin(k),p.y-builder::center);
}
V Bed::normal(const Road& r,V p,double h)const{
    return unit({height(r,p-X*h)-height(r,p+X*h),height(r,p-Y*h)-height(r,p+Y*h),2*h},Z);
}
void Bed::condition(const Road& road,V p,Material& mat)const{
    if(!bed(road,p))return;
    auto& b=road.track.bays[road.track.index(p.x)];
    auto surface=b.material(p.y-builder::center);
    if(!loose(surface))return;
    auto model=tune(surface);
    auto h=b.thickness(p.x-begin(road.track.index(p.x)),p.y-builder::center);
    auto packing=sat(depression(p)/(.48*h+.0001));
    auto amount=smooth(0.,.11,h);
    mat.friction*=1.+model.gain*amount*packing;
    mat.resistance*=1.-.52*amount*packing;
    mat.resistance+=model.drag*amount*sq(1.-packing);
    mat.peakSlip*=1.-.14*packing;
}
bool Bed::valid(const Road& road)const{
    if(touched>=(1u<<count)||deepest<0||highest<0||highest>maxBerm||
       moved>pressed||pressed>(uint64_t(1)<<56))return false;
    // At most 74 percent of an imprint is pushed outwards in this
    // model. Accumulated work cannot create extra fill in another tray.
    if(100*moved>74*pressed||bool(pressed)!=bool(touched)||bool(pressed)!=bool(deepest)||
       deepest>16920||(highest&&!moved))return false;
    int64_t total=0;
    for(int k=0;k<count;k++){
        auto& b=road.track.bays[k];
        bool active=touched&(1u<<k);
        if(active&&(!road.track.enabled||!b.yields()))return false;
        int64_t tray=0;
        for(int j=0;j<rows;j++)for(int i=0;i<cols;i++){
            int v=tiles[k].get(i,j);
            if(!v)continue;
            if(!active||!i||!j||v>deepest||v< -highest||capacityAt(b,i,j)<max(v,1))return false;
            tray+=v;
        }
        if((active&&tray<=0)||(!active&&tray))return false;
        total+=tray;
    }
    for(auto& t:tires)if(!(abs(t.depth)<.22f&&t.packing>=0&&t.packing<=1&&t.loss>=0&&t.loss<100))return false;
    return total==int64_t(pressed-moved);
}

namespace {
// Return the accepted volume in integer cells. Material that runs into a
// hard boundary, a high berm or the sides of the tray is packed in place.
int deposit(Bed& layer,const builder::Bay& b,Tile& tile,int i,int j,int amount){
    if(i<=0||i>=cols||j<=0||j>=rows||amount<=0||capacityAt(b,i,j)<1)return 0;
    int16_t& dst=tile.cells[tile.id(i,j)];
    int accepted=min(amount,maxBerm+int(dst));
    dst=int16_t(dst-accepted);
    layer.highest=max(layer.highest,int16_t(-dst));
    return accepted;
}
void stamp(Bed& layer,const Road& road,int tire,const Corner& w,V f,double dt){
    auto p=w.contact;
    if(w.detached||w.load<20.||!bed(road,p))return;
    int k=road.track.index(p.x);
    auto& b=road.track.bays[k];
    V l=left(f);
    double x=p.x-begin(k),y=p.y-south;
    auto& tile=layer.tiles[k];
    // Wider, longer pressure patch at low inflation. Pressure is
    // normalized to a 4.47 kN wheel at 290 kPa. The relaxation time
    // limits imprint depth during a fast crossing or a short impact.
    double inflation=clamp(w.tire.kPa/290.,.46,1.52);
    double stress=clamp(w.load/spec::curbN,0.,4.)*std::sqrt(inflation);
    double halfLength=.161*clamp(std::sqrt(stress)/inflation,.82,1.45);
    double halfWidth=.148*clamp(1.05-.05*inflation,.94,1.10);
    double longitudinal=w.surfaceSpeed-w.omega*w.re;
    double slip=std::sqrt(sq(longitudinal)+sq(w.sideSpeed));
    double shear=slip/(slip+1.55);
    int cx=int(std::round(x*rate)),cy=int(std::round(y*rate));
    int dx=int(std::round(l.x*1.83)),dy=int(std::round(l.y*1.83));
    double split=.5+.38*std::tanh(w.sideSpeed/1.5);
    int first=max(1,cx-2),last=min(cols-1,cx+2);
    int bottom=max(1,cy-2),top=min(rows-1,cy+2);
    // Read the material the solver met before pressing any of these cells.
    auto& q=layer.tires[tire];
    double fresh=layer.depression(p);
    q.depth=float(fresh);
    q.packing=float(sat(fresh/(.48*b.thickness(x,y-builder::half)+.0001)));
    // Rolling loss is the measured band-weighted coefficient from tireContact.
    for(int j=bottom;j<=top;j++){
        auto kind=b.material(j*pitch-builder::half);
        if(!loose(kind))continue;
        auto model=tune(kind);
        for(int i=first;i<=last;i++){
            V d{i*pitch-x,j*pitch-y};
            auto across=dot(d,l)/halfWidth;
            if(abs(across)>=1.)continue;
            double along=dot(d,f)/halfLength;
            if(abs(along)>=1.)continue;
            double weight=(1.-sq(along))*(1.-sq(sq(across)));
            auto& depth=tile.cells[tile.id(i,j)];
            double h=looseHeight(b,i,j);
            if(h<=0.)continue;
            double aim=model.sink*stress/(stress+.62)+model.scour*shear;
            double gain=dt*model.rate*(1.+shear*1.84)*weight;
            auto remaining=(min(.94,aim)*h/quantum-depth)*gain/(1.+gain);
            int down=clamp(int(remaining+.5),0,int(.94*h/quantum)-depth);
            if(!down)continue;
            depth=int16_t(depth+down);
            layer.touched|=1u<<k;
            layer.deepest=max(layer.deepest,depth);
            int spread=int(model.spread*down);
            int a=int(spread*split+.5);
            int raised=deposit(layer,b,tile,i+dx,j+dy,a);
            raised+=deposit(layer,b,tile,i-dx,j-dy,spread-a);
            layer.pressed+=down;layer.moved+=raised;
        }
    }
}
}
void settle(Car& car,double dt){
    auto& road=car.spec.road;
    auto& state=car.state;
    auto& layer=state.soil;
    if(!road.track.near(state.body.p,3.8)){layer.tires={};return;}
    // Every tire sees the old surface in the force pass, then contributes
    // its signed displacement here, before the next 2 ms solve.
    for(int i=0;i<4;i++){
        auto& w=state.wheels[i];
        if(!w.detached&&w.load>=20.&&bed(road,w.contact))
            stamp(layer,road,i,w,unit((state.body.r*heading(w.angle)).flat(),X),dt);
        else layer.tires[i]={};
    }
}
} // namespace pg::soil
