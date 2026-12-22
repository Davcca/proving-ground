#include "valley.hpp"
#include "timber.hpp"
#include <cassert>
namespace pg::alpine {
namespace {
double upland(double x,double y,uint32_t seed);
// A connected road. The first 60 m lead from the existing asphalt through
// the north fence. At each end there is room to turn around on level ground.
constexpr V controls[]={
    {gate,apron},{gate,1230},{gate,1342},{1487,1447},{1638,1509},{1780,1570},{1823,1644},
    {1770,1708},{1680,1727},{1460,1675},{1325,1670},{1174,1716},{1055,1710},{930,1612},
    {850,1604},{735,1714},{566,1777},{453,1742},{349,1632},{257,1630},{160,1725},
    {148,1830},{220,1970},{354,2010},{544,2012},{661,1978},{707,1982},{731,2016},
    {709,2054},{644,2072},{437,2111},{390,2153},{420,2206},{549,2216},{708,2173},
    {793,2186},{901,2270},{1031,2308},{1147,2239},{1256,2233},{1366,2316},{1481,2295},
    {1560,2190},{1640,2160},{1740,2184},{1824,2285},{1788,2360},{1653,2446},
    {1571,2550},{1611,2660},{1646,2757},{1579,2859},{1391,2874},{1280,2841},
    {1210,2709},{1097,2675},{965,2798},{855,2835},{728,2784},{638,2785},{528,2844},
    {524,2914},{581,2979},{733,2970},{865,2915},{922,2936},{937,2980},{894,3020},
    {725,3075},{653,3168},{707,3260},{896,3335},{1080,summitY},{1290,summitY},upper
};
double grade(double s,double length){
    double high=1.-smooth(length-305.,length-155.,s);
    double slope=.058+.043*sin(s*.0042-.6)+.025*cos(s*.0101+.16)+.014*sin(s*.017-.1);
    // A short reverse grade before the second climb.
    slope+=.034*smooth(1800,2340,s)*smooth(3250,2870,s);
    slope-=.075*smooth(3740,3950,s)*smooth(4380,4180,s);
    return clamp(slope,-.073,.148)*smooth(105.,230.,s)*high;
}
double spline(double a,double b,double c,double d,double t){
    return b+.5*t*(c-a+t*((2.*a-5.*b+4.*c-d)+t*((d-a)+3.*(b-c))));
}
double blendEdge(double x,double y){
    return smooth(-385.,85.,x)*smooth(2385.,1915.,x)*smooth(3985.,3400.,y)*smooth(1204.,1480.,y);
}
double districtFloor(double x,double y){
    double roll=24.*sin(x*.0056+y*.0037)+17.*sin(y*.011-x*.002)+14.*cos(.0137*x+.006*y);
    double basin=(y-1208.)*.208+roll;
    return mix(surrounding(x,y),basin,blendEdge(x,y));
}
}
const Pass& pass(){static const Pass map;return map;}
Pass::Pass(){
    survey();
    heights();
}
void Pass::survey(){
    std::vector<V> line(std::begin(controls),std::end(controls));
    for(int k=0;k<6;k++){
        std::vector<V> next{line.front()};
        for(size_t i=1;i<line.size();++i){
            next.push_back(mix(line[i-1],line[i],.25));
            next.push_back(mix(line[i-1],line[i],.75));
        }
        next.push_back(line.back());line.swap(next);
    }
    std::vector<double> arc{0.};
    for(size_t i=1;i<line.size();++i)arc.push_back(arc.back()+gap(line[i-1],line[i]));
    int n=int(std::ceil(arc.back()/1.5));
    interval=arc.back()/n;
    points.assign(n+1,{});
    size_t i=1;
    double h=0.;
    for(int k=0;k<=n;k++){
        double s=k*interval;
        while(i+1<line.size()&&arc[i]<s)++i;
        auto& p=points[k];
        p.at=mix(line[i-1],line[i],(s-arc[i-1])/(arc[i]-arc[i-1]));
        if(k)h+=interval*grade(s-interval*.5,arc.back());
        p.metres=s;p.at.z=h;
    }
    auto pos=[&](int k){return points[clamp(k,0,n)].at.flat();};
    for(int k=0;k<=n;k++){
        auto& p=points[k];
        p.dir=unit(pos(k+2)-pos(k-2));
        auto curve=[&](int d){
            auto a=pos(k-d),b=pos(k),c=pos(k+d);
            return dot(unit(c-b)-unit(b-a),left(p.dir))/max(1.,interval*d);
        };
        p.curve=(k<=4||k>=n-4)?0.:curve(4);
    }
    for(int k=0;k<=n;k++){
        double mean=0.;
        for(int j=-12;j<=12;j++)mean+=points[clamp(k+j,0,n)].curve*(13-abs(j));
        points[k].bank=-clamp(mean*(3.74/169.),-.065,.065);
    }
    // Group contiguous curves, ending a call at a reversal or an
    // extended straight. The apex is the half-angle point, not the
    // highest curvature sample, so a compound turn has one stable call.
    for(int k=0;k<=n;){
        if(abs(points[k].curve)<.0030){++k;continue;}
        double side=sign(points[k].curve);
        int start=k,end=k;
        double angle=0.,peak=0.;
        for(;k<=n;++k){
            double v=points[k].curve*side;
            if(v<-.001||k-end>14)break;
            if(v>.0023)end=k;
            peak=max(peak,v);
            angle+=max(0.,v)*interval;
        }
        if(angle<.31||end<=start)continue;
        int apex=start;
        for(double a=0.;apex<end&&a<angle*.5;++apex)
            a+=max(0.,points[apex].curve*side)*interval;
        bends.push_back({points[start].metres,points[end].metres,points[apex].metres,angle*side,1./peak});
    }
}
Reading Pass::read(V position,V forward)const{
    Reading r;
    r.fix=locate(position);
    if(!r.active())return r;
    double s=r.fix.s;
    Point here=at(s);
    r.down=dot(here.dir,forward)<0.;
    int way=r.down?-1:1;
    auto a=at(s-5.),b=at(s+5.);
    r.grade=way*(b.at.z-a.at.z)/(b.metres-a.metres);
    r.elevation=here.at.z;
    r.remaining=max(0.,r.down?s-lowLine:topLine()-s);
    r.next=r.down?s:length()-s;
    for(size_t i=0;i<bends.size();++i){
        auto& turn=bends[r.down?bends.size()-1-i:i];
        if((turn.apex-s)*way<0.)continue;
        r.next=max(0.,r.down?s-turn.last:turn.first-s);
        r.turn=turn.turn*way;
        r.radius=turn.radius;
        break;
    }
    return r;
}
Point Pass::at(double s)const{
    double x=clamp(s,0.,length())/interval;
    int k=min(int(x),int(points.size())-2);
    double t=x-k;
    auto& a=points[k];auto& b=points[k+1];
    return {mix(a.at,b.at,t),unit(mix(a.dir,b.dir,t)),mix(a.metres,b.metres,t),
            mix(a.bank,b.bank,t),mix(a.curve,b.curve,t)};
}

void Pass::heights(){
    // Two grids serve different purposes. First diffuse the engineered
    // corridor through neighbouring hills on a ten metre grid. The finer
    // sheet carries the exact design profile, camber and shoulder transitions.
    grid.resize(side*side);
    constexpr int reach=26;
    for(size_t k=1;k<points.size();++k){
        auto& a=points[k-1];auto& b=points[k];
        int i=int(std::round((a.at.x-originX)/spacing));
        int j=int(std::round((a.at.y-originY)/spacing));
        auto u=(b.at-a.at).flat();double inv=1./norm2(u);
        for(int y=max(0,j-reach);y<=min(cells,j+reach);++y){
            V q{0.,originY+spacing*y-a.at.y};
            for(int x=i-reach;x<=i+reach;++x){
                auto& cell=grid[y*side+x];
                q.x=originX+spacing*x-a.at.x;
                double t=sat(dot(q,u)*inv);
                auto r=q-u*t;
                double d2=norm2(r);
                if(d2>=sq(double(cell.d)))continue;
                cell.s=float(a.metres+interval*t);
                cell.d=float(std::copysign(sqrt(d2),dot(left(u),r)));
            }
        }
    }
    constexpr int scale=4,n=cells/scale+1;
    std::vector<float> h(n*n),aim(n*n),base(n*n),fixed(n*n);
    auto road=[&](const Cell& sample){
        auto p=at(sample.s);
        double lateral=sample.d;
        // A broad parabolic crown resolves on the 2.5 m grid without
        // putting a narrow ridge between samples. Its slope joins the
        // verge continuously at the edge line.
        double shoulder=max(0.,abs(lateral)-width);
        double crown=.00187*(sq(min(abs(lateral),width))+2.*width*shoulder);
        double bank=p.bank*clamp(lateral,-9.,9.);
        double texture=smooth(111.,180.,p.metres)*smooth(length()-135.,length()-219.,p.metres);
        return p.at.z+texture*(bank-crown-min(.33,shoulder*.033));
    };
    for(int j=0;j<n;++j)for(int i=0;i<n;++i){
        int a=j*n+i;
        auto& sample=grid[(j*side+i)*scale];
        aim[a]=float(districtFloor(originX+i*10.,originY+j*10.));
        double offset=abs(sample.d)-(halfWidth(sample.s)-width);
        fixed[a]=float(smooth(14.,6.,offset));
        base[a]=float(road(sample));
        h[a]=mix(aim[a],base[a],fixed[a]);
    }
    // A screened elevation solve. Anchor the *road*, not a band of
    // hillside at a conflicting height. This spreads the excavation
    // over the cutting and between successive switchbacks.
    for(int pass=0;pass<140;++pass)for(int parity=0;parity<2;++parity){
        for(int j=1;j<n-1;++j)for(int i=1+((j+parity)&1);i<n-1;i+=2){
            int a=j*n+i;
            float mean=.25f*(h[a-1]+h[a+1]+h[a-n]+h[a+n]);
            float soft=mean+.00046f*(aim[a]-mean);
            float goal=soft+fixed[a]*(base[a]-soft);
            h[a]+=1.86f*(goal-h[a]);
        }
    }
    for(int j=0;j<side;++j)for(int i=0;i<side;++i){
        auto& sample=grid[j*side+i];
        double d=abs(sample.d),x=originX+spacing*i,y=originY+spacing*j;
        double u=double(i)/scale,v=double(j)/scale;
        int a=clamp(int(u),1,n-3),b=clamp(int(v),1,n-3);
        auto row=[&](int k){
            auto p=&h[k*n+a];
            return spline(p[-1],p[0],p[1],p[2],u-a);
        };
        double q=spline(row(b-1),row(b),row(b+1),row(b+2),v-b);
        double mask=smooth(1208.,1340.,y)*smooth(originY+span-10.,originY+span-110.,y)*
                    smooth(originX+10.,originX+110.,x)*smooth(originX+span-10.,originX+span-110.,x);
        double fade=smooth(8.7,26.,d-halfWidth(sample.s)+width);
        if(mask<1.)q=mix(surrounding(x,y),q,mask);
        if(fade<1.)q=mix(road(sample),q,fade);
        if(d>10.){
            double undulation=2.2*upland((.82*x+.57*y)/76.,(.82*y-.57*x)/63.,40091u)
                             +.93*upland((.45*x+.89*y)/29.,(.45*y-.89*x)/28.,23711u)
                             +.24*upland((.94*x-.34*y)/13.5,(.94*y+.34*x)/12.,13654u);
            q+=mask*fade*undulation;
        }
        sample.h=float(q);
    }
}
const Pass::Cell* Pass::cell(double& x,double& y)const{
    double u=(x-originX)/spacing,v=(y-originY)/spacing;
    int i=clamp(int(u),1,cells-2),j=clamp(int(v),1,cells-2);
    x=u-i;y=v-j;
    return &grid[j*side+i];
}
bool Pass::slopeBox(double x,double y,double radius,Slopes& bound,bool forest)const{
    if(!(x-radius>originX+5.&&x+radius<originX+span-5.&&
         y-radius>originY+5.&&y+radius<originY+span-5.))return false;
    // The four Bezier controls of a uniform Catmull-Rom span.
    // A tensor-product patch and each of its partial derivatives are
    // convex combinations of their respective control nets. Include
    // whole intersecting cells, including the normal stencil at the edge.
    using Span=std::array<double,4>;
    auto cast=[](double a,double b,double c,double d){
        return Span{b,b+(c-a)/6.,c-(d-b)/6.,c};
    };
    int left=int((x-radius-originX)/spacing),right=int((x+radius-originX)/spacing);
    int low=int((y-radius-originY)/spacing),high=int((y+radius-originY)/spacing);
    V lo{1.e9,1.e9},hi{-1.e9,-1.e9};
    auto sample=[&](int dim,double d){
        lo[dim]=min(lo[dim],d);hi[dim]=max(hi[dim],d);
    };
    for(int j=low;j<=high;++j)for(int i=left;i<=right;++i){
        Span row[4],prev{};
        for(int n=0;n<4;++n){
            auto p=&grid[(j+n-1)*side+i];
            row[n]=cast(p[-1].h,p[0].h,p[1].h,p[2].h);
        }
        for(int u=0;u<4;++u){
            Span column=cast(row[0][u],row[1][u],row[2][u],row[3][u]);
            if(u)for(int k=0;k<4;++k)sample(0,column[k]-prev[k]);
            for(int k=1;k<4;++k)sample(1,column[k]-column[k-1]);
            prev=column;
        }
    }
    V epsilon{1.e-8,1.e-8};
    bound={lo*(3./spacing)-epsilon,hi*(3./spacing)+epsilon};
    if(forest&&y-radius<1610.)timber::road().slopes(x,y,radius,bound);
    return true;
}
double Pass::ground(double x,double y,bool forest)const{
    double z=natural(x,y);
    if(forest&&timber::bounds(x,y))z+=timber::road().relief(x,y);
    return z;
}
double Pass::natural(double x,double y)const{
    if(x<=originX+5.||x>=originX+span-5.||y<=originY+5.||y>=originY+span-5.)return surrounding(x,y);
    auto p=cell(x,y);
    auto row=[&](int k){
        auto q=p+side*k;
        return spline(q[-1].h,q[0].h,q[1].h,q[2].h,x);
    };
    return spline(row(-1),row(0),row(1),row(2),y);
}
Fix Pass::locate(V p)const{
    if(!district(p.x,p.y))return {};
    if(p.y<=originY+6.){
        double d=gate-p.x;
        return {p.y-apron,d,abs(d)};
    }
    double x=p.x,y=p.y;
    auto q=cell(x,y);
    int i=int(y>.5)*side+int(x>.5);
    if(abs(q[i].d)>54.)return {};
    auto center=at(q[i].s);
    double s=clamp(center.metres+dot(p-center.at,center.dir),0.,length());
    auto a=at(s);
    double along=dot(p-a.at,a.dir);
    if(abs(along)>.003&&s>0.&&s<length()){
        // Project on the osculating arc at a hairpin.
        double across=dot(p-a.at,left(a.dir));
        s=clamp(s+along/clamp(1.-a.curve*across,.30,2.),0.,length());
        a=at(s);
    }
    return {s,dot(p-a.at,left(a.dir)),gap(p,a.at)};
}
double Pass::cover(V p,V n){
    if(p.z<43.&&n.z>.71)return 0.;
    double face=.72*n.x-.49*n.y;
    double stone=p.z+398.*(1.-n.z)+61.*upland(p.x/33.,p.y/23.,8695u);
    double snow=p.z-48.*face-211.*(1.-n.z)
                +54.*upland((.63*p.x+.78*p.y)/49.,(.63*p.y-.78*p.x)/42.,5003u)
                +21.*upland((.84*p.x-.52*p.y)/10.,(.52*p.x+.84*p.y)/14.,2701u);
    return .5*smooth(167.,338.,stone)+.5*smooth(307.,404.,snow)*smooth(.56,.79,n.z);
}
Surface Pass::surface(double x,double y,bool forest)const{
    auto fix=locate({x,y});
    double w=halfWidth(fix.s);
    if(fix.gap<=w)return Surface::Dry;
    if(fix.gap<=w+edge-width)return Surface::Gravel;
    if(forest&&timber::bounds(x,y)){
        const auto& trail=timber::road();
        auto f=trail.locate({x,y});
        if(f.gap<=trail.halfWidth(f.s)+timber::edge-timber::width)return trail.surface(f);
    }
    double h=ground(x,y,forest);
    if(h<43.)return Surface::Grass;
    constexpr double d=.38;
    auto n=unit({ground(x-d,y,forest)-ground(x+d,y,forest),ground(x,y-d,forest)-ground(x,y+d,forest),2.*d});
    double index=cover({x,y,h},n);
    return index>=.75?Surface::Snow:index>=.25?Surface::Rock:Surface::Grass;
}
// The continuous pre-pass terrain is still used by older recordings.
double oldHills(double x,double y){
    double range=std::max({-x,x-2000.,-y,y-1200.,0.});
    double v=sin(.00317*x-.0014*y)+.72*sin(.0063*y+.001*x)+.27*sin(.0157*x+.0127*y)+.15*cos(.031*y-.021*x);
    double peaks=abs(sin(.0023*y+.0016*x)+.36*cos(.011*y-.0052*x));
    return smooth(8.,323.,range)*(24+12*v+8.8*peaks)+smooth(431.,1380.,range)*(165+61*v+89*peaks)+smooth(1270.,3370.,range)*(242+87*v);
}
namespace {
// Each octave is rotated. Warp the sampling position to avoid
// repeating a regular train of peaks across the skyline.
double upland(double x,double y,uint32_t seed){
    double i=std::floor(x),j=std::floor(y);
    auto h=[&](int a,int b){
        return noise((uint32_t(a)*329573u+uint32_t(b)*17881u)^seed)*2.-1.;
    };
    int a=int(i),b=int(j);
    double s=smooth(0.,1.,x-i),t=smooth(0.,1.,y-j);
    return mix(mix(h(a,b),h(a+1,b),s),mix(h(a,b+1),h(a+1,b+1),s),t);
}
}
double surrounding(double x,double y){
    double h=oldHills(x,y);
    double range=std::max({-x,x-2000.,-y,y-1200.,0.});
    if(range<=725.)return h;
    double u=(.864*x+.504*y)/786.,v=(.864*y-.504*x)/641.;
    double warp=upland(.4+u*1.52,v*1.52,24817);
    double ridge=0.,scale=1.;
    u+=.375*warp;v+=.243*upland(v*2.,.08+u*2.,4513);
    for(int k=0;k<4;k++){
        double n=upland(u,v,348u+6511u*k);
        ridge+=scale*(sq(1.-abs(n)*.91)-.54);
        scale*=.52;
        double next=1.69*u+1.35*v+7.;
        v=1.69*v-1.35*u+11.;u=next;
    }
    double weight=smooth(725.,1890.,range);
    double backbone=430.+169.*warp+302.*ridge;
    return h+weight*(.57*(backbone-h)+76.+smooth(1810.,3630.,range)*136.);
}

void furnish(Site& site){
    const auto& road=pass();
    // Open both tiers of the catch fence. Append the new right-hand
    // spans so all existing impact IDs, including the loop, remain stable.
    for(size_t i=0;i<site.passFirst;i++){
        auto o=site.objects[i];
        if(o.kind!=Solid::Fence||o.center.y!=1198.)continue;
        constexpr double open=9.;
        const double a=o.center.x-o.half.x,b=o.center.x+o.half.x;
        site.objects[i].center.x=(a+gate-open)*.5;
        site.objects[i].half.x=(gate-open-a)*.5;
        site.place(Solid::Fence,{(gate+open+b)*.5,o.center.y,o.center.z},
                   {b-gate-open,o.half.y*2.,o.half.z*2.});
    }
    for(auto& tree:site.trees){
        auto& p=tree.p;
        if(p.y<apron)continue;
        auto at=road.locate(p);
        if(at.gap<12.){
            auto pos=road.at(at.s);
            p=pos.at+left(pos.dir)*std::copysign(12.5+noise(tree.seed+897)*9.,at.d);
        }
        p.z=site.height(p.x,p.y);
        site.objects.at(tree.object).center=p+Z*(tree.height*.393);
    }
    // Place separate solid posts in the verge. Inside tight bends the
    // lower stone parapet keeps the blind side clear of tall posts.
    auto slice=[&](double s,int side,double off){
        auto a=road.at(s);
        V q=a.at+left(a.dir)*(side*(road.halfWidth(s)+off));
        q.z=site.height(q.x,q.y);
        return q;
    };
    for(int side:{-1,1}){
        for(int k=0;k*24.+148<road.length()-98;++k){
            double s=k*24.+148.;
            auto a=road.at(s);
            auto outer=slice(s,side,13.);
            bool bank=outer.z<a.at.z-1.6;
            bool bend=side*a.curve<-.0089;
            if(bank||bend){
                for(int j=0;j<8;++j){
                    double x=s-12.+j*3.;
                    auto u=slice(x,side,1.33),v=slice(x+3.,side,1.33);
                    auto p=(u+v)*.5+Z*.238;
                    int id=site.place(Solid::Rail,p,{norm(u-v)+.090,.43,1.08},angle(v-u));
                    site.objects[id].pitch=-std::atan2(v.z-u.z,gap(u,v));
                }
            }else{
                auto p=slice(s,side,1.55);
                site.posts.push_back({MarkerType::Delineator,p,angle(a.dir),1.});
            }
        }
        for(double s:{lowLine,road.topLine()}){
            auto p=slice(s,side,1.08);
            site.place(Solid::Bollard,p+Z*1.12,{.26,.26,2.38},angle(road.at(s).dir));
        }
    }
    for(int i=0;i<36;++i){
        double t=(i+1)*pi/37.;
        auto p=upper+V{sin(t),cos(t)}*17.82;
        p.z=site.height(p.x,p.y);
        site.place(Solid::Rail,p+Z*.31,{1.59,.48,1.02},pi-t);
    }
    auto board=[&](double s,double hand,Sign label,double w=3.38){
        auto p=road.at(s);
        auto u=p.dir*hand;
        site.board(p.at-left(u)*(road.halfWidth(s)+2.58+.5*w),u,label,w,w*.25,1.16);
    };
    board(46,1,Sign::NorthPass,5.2);
    board(75,-1,Sign::Return,4.);
    board(lowLine+21.,1,Sign::Start);
    board(road.topLine()-15.,1,Sign::Climb,4.2);
    board(road.topLine()-7.,-1,Sign::Descent,4.2);
    double last=-200.;
    for(const auto& p:road.knots()){
        if(abs(p.curve)<.018||p.metres-last<130.)continue;
        last=p.metres;
        for(int hand:{-1,1}){
            double s=p.metres-49.*hand;
            board(s,hand,Sign::Hairpin);
            board(p.metres-17.*hand,hand,p.curve*hand>0.?Sign::Left:Sign::Right,2.4);
        }
    }
    // A forest edge for the cuttings, with distinct contact cylinders
    // rather than a single invisible wall. Generate in 100 m sectors.
    uint32_t seed=350765;
    auto random=[&](){return noise(++seed);};
    for(int j=14;j<34;j++)for(int i=0;i<20;i++){
        double grove=.45+.55*noise(891723u+unsigned(j*100+i));
        for(int l=0;l<int(19*grove);l++){
            V p{100.*(i+random()),100.*(j+random())};
            auto at=road.locate(p);
            if(at.gap<road.halfWidth(at.s)+7.+8.*random())continue;
            p.z=site.height(p.x,p.y);
            if(p.z>435.||p.z>340.+135.*random())continue;
            double dx=site.height(p.x+1.,p.y)-site.height(p.x-1.,p.y);
            double dy=site.height(p.x,p.y+1.)-site.height(p.x,p.y-1.);
            if(dx*dx+dy*dy>sq(1.47))continue;
            double h=(5.57+9.84*random())*mix(1.,.51,smooth(238.,424.,p.z));
            double r=clamp(.0157*h,.092,.272);
            int k=site.place(Solid::Trunk,p+Z*(.393*h),{2*r,2*r,.786*h});
            site.trees.push_back({p,h,r,seed,(p.z<129&&random()<.38?4:0)+int(hash32(seed)%4),k});
        }
    }
}
}
