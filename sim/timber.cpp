#include "timber.hpp"
#include <cassert>
namespace pg::timber {
namespace {
// Four traverses across the foothills. The two hairpins at the west
// end have different radii. Keep the start and the turning circle level.
constexpr V control[]={
    {1440,1246},{1392,1246},{1350,1246},{1270,1246},{1205,1246},
    {1122,1264},{1082,1259},{1020,1234},{934,1236},
    {847,1268},{778,1279},{715,1264},{659,1233},{600,1242},
    {559,1276},{507,1285},{432,1253},{338,1253},{257,1235},
    {187,1236},{122,1267},{111,1303},{147,1327},
    {215,1324},{247,1302},{294,1300},{337,1326},{377,1350},
    {437,1352},{485,1325},{561,1333},{612,1295},{659,1291},
    {717,1341},{794,1334},{826,1344},{861,1380},{912,1382},
    {987,1301},{1046,1295},{1095,1348},{1130,1362},{1186,1343},
    {1240,1311},{1307,1312},{1354,1347},{1346,1380},{1308,1395},
    {1238,1394},{1143,1430},{1101,1421},{1025,1362},{996,1377},
    {958,1448},{907,1468},{845,1455},{788,1409},{742,1394},
    {698,1417},{636,1407},{601,1376},{553,1385},{494,1444},
    {454,1436},{401,1399},{341,1402},{264,1443},{196,1427},
    {143,1398},{95,1414},{83,1448},{104,1485},{158,1493},
    {226,1530},{278,1525},{344,1471},{387,1472},{450,1536},
    {506,1543},{551,1506},{592,1467},{645,1471},{697,1513},
    {783,1490},{824,1526},{901,1543},{936,1531},{997,1482},
    {1041,1493},{1094,1540},{1140,1540},{1184,1540},east
};
double ease(double a,double b,double s,double edge){
    return smooth(a,a+edge,s)*smooth(b,b-edge,s);
}
double cubic(double a,double b,double c,double d,double t){
    return b+.5*t*(c-a+t*((2.*a-5.*b+4.*c-d)+t*((d-a)+3.*(b-c))));
}
}
const Roadbook& road(){static const Roadbook book;return book;}
Roadbook::Roadbook(){
    survey();
    heights(alpine::pass());
    boundsForTiles();
}
void Roadbook::survey(){
    std::vector<V> line(std::begin(control),std::end(control));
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
    int count=int(std::ceil(arc.back()/.535));
    spacing=arc.back()/count;
    points.assign(count+1,{});
    size_t i=1;
    for(int k=0;k<=count;++k){
        double s=k*spacing;
        while(i+1<line.size()&&arc[i]<s)++i;
        auto& p=points[k];
        p.at=mix(line[i-1],line[i],(s-arc[i-1])/(arc[i]-arc[i-1]));
        p.metres=s;
    }
    auto pos=[&](int k){return points[clamp(k,0,count)].at;};
    for(int k=0;k<=count;k++){
        auto& p=points[k];p.dir=unit(pos(k+2)-pos(k-2));
        if(k>6&&k<count-6)
            p.curve=dot(unit(pos(k+6)-pos(k))-unit(pos(k)-pos(k-6)),left(p.dir))/(spacing*6.);
    }
    for(int k=0;k<=count;k++){
        double mean=0.;
        for(int j=-17;j<=17;j++)mean+=points[clamp(k+j,0,count)].curve*(18-abs(j));
        auto& p=points[k];
        double roll=.022*sin(.072*p.metres)+.019*sin(.123*p.metres+.4);
        p.bank=clamp(mean*(-2.54/324.)+roll,-.103,.103)*ease(130.,length()-99.,p.metres,26.);
    }
    for(int k=0;k<=count;){
        if(abs(points[k].curve)<.0048){++k;continue;}
        double side=sign(points[k].curve);
        int start=k,end=k;
        double angle=0.,peak=0.;
        for(;k<=count;++k){
            double v=points[k].curve*side;
            if(v<-.002||k-end>29)break;
            if(v>.003)end=k;
            peak=max(peak,v);angle+=v*spacing;
        }
        if(angle<.19)continue;
        int a=start;
        for(double sum=0;a<end&&sum<angle*.5;++a)sum+=points[a].curve*side*spacing;
        bends.push_back({points[start].metres,points[end].metres,points[a].metres,angle*side,1./peak});
    }
}
Point Roadbook::at(double s)const{
    double x=clamp(s,0.,length())/spacing;
    int i=min(int(x),int(points.size())-2);
    double t=x-i;
    auto& a=points[i];auto& b=points[i+1];
    return {mix(a.at,b.at,t),unit(mix(a.dir,b.dir,t)),mix(a.metres,b.metres,t),
            mix(a.bank,b.bank,t),mix(a.curve,b.curve,t)};
}
Fix Roadbook::locate(V p)const{
    if(!bounds(p.x,p.y))return {};
    int i=int((p.x-x0)/dx+.5),j=int((p.y-y0)/dx+.5);
    double s=field[j*cols+i].s;
    if(s<0.)return {};
    auto center=at(s);
    double ds=dot(p-center.at,center.dir);
    s=clamp(s+ds/clamp(1.-center.curve*dot(p-center.at,left(center.dir)),.33,2.),0.,length());
    auto a=at(s);
    return {s,dot(p-a.at,left(a.dir)),gap(p,a.at)};
}
alpine::Reading Roadbook::read(V position,V forward)const{
    alpine::Reading r;
    r.fix=locate(position);
    if(!r.active())return r;
    r.trail=true;
    double s=r.fix.s;
    auto here=at(s);r.down=dot(here.dir,forward)<0.;
    int way=r.down?-1:1;
    auto a=at(s-5.),b=at(s+5.);
    r.grade=way*(b.at.z-a.at.z)/(b.metres-a.metres);
    r.elevation=here.at.z;
    r.remaining=max(0.,r.down?s-lead:finish()-s);
    r.next=r.down?s:length()-s;
    for(size_t i=0;i<bends.size();++i){
        auto& turn=bends[r.down?bends.size()-1-i:i];
        if((turn.apex-s)*way<0.)continue;
        r.next=max(0.,r.down?s-turn.last:turn.first-s);
        r.turn=turn.turn*way;
        r.radius=turn.radius;
        break;
    }
    auto warn=[&](double marker,const char* text){
        double dist=way*(marker-s);
        if(dist< -1.||dist>202.||dist>=r.next)return;
        r.next=max(0.,dist);r.warning=text;r.turn=r.radius=0.;
    };
    for(auto& c:crests)warn(r.down?c.last:c.first,c.last==c.first?"Jump":"Three crests");
    for(auto& z:zones){
        const char* cue=z.terrain==Surface::Mud?"Mud ruts":z.terrain==Surface::Water?"Spring":
            z.terrain==Surface::Rock?"Bedrock":nullptr;
        if(cue)warn(r.down?z.end:z.start,cue);
    }
    return r;
}
const Zone& Roadbook::zone(double s)const{
    for(auto& z:zones)if(s<z.end)return z;
    return zones.back();
}
Surface Roadbook::surface(Fix f)const{
    if(f.gap>halfWidth(f.s))return Surface::Gravel;
    const auto& z=zone(f.s);
    if(z.terrain==Surface::Water){
        double border=min(f.s-z.start,z.end-f.s);
        double across=abs(f.d+.17*sin(.8*f.s));
        double extent=.29+2.76*smooth(.1,5.7,border)+.29*sin(1.71*f.s)+.24*sin(.743*f.s);
        if(across>extent)return Surface::Gravel;
    }
    return z.terrain;
}
void Roadbook::heights(const alpine::Pass& pass){
    field.resize(cols*rows);blocks.resize(n*m);
    // Seed close chainages with chords about 2 m apart. A short tangent
    // projection at lookup gives the sub-cell position across the road.
    std::vector<float> distances(cols*rows,40.f*40.f);
    for(size_t k=0;k+1<points.size();k+=4){
        auto& a=points[k];auto& b=points[min(k+size_t(4),points.size()-1)];
        V u=b.at-a.at;double inv=1./norm2(u);
        int i=int((a.at.x-x0)/dx+.5),j=int((a.at.y-y0)/dx+.5);
        for(int y=max(0,j-68);y<=min(rows-1,j+68);y++){
            V q{0.,y0+dx*y-a.at.y};
            for(int x=max(0,i-68);x<=min(cols-1,i+68);x++){
                int cell=y*cols+x;
                q.x=x0+dx*x-a.at.x;
                double t=sat(dot(q,u)*inv);
                double d2=norm2(q-u*t);
                if(d2>=distances[cell])continue;
                distances[cell]=float(d2);
                field[cell].s=float(mix(a.metres,b.metres,t));
            }
        }
    }
    // Fit a cut through the actual hillside. Limit grade first, then
    // round both grade changes and crests along the surveyed distance.
    int last=int(points.size())-1;
    std::vector<double> h(last+1),temp(h);
    for(int k=0;k<=last;k++){
        auto& p=points[k];
        double s=p.metres;
        double z=pass.natural(p.at.x,p.at.y);
        z=mix(2.42,z,smooth(138.,218.,s));
        z=mix(z,56.,smooth(length()-172.,length()-99.,s));
        h[k]=z+ease(150.,length()-107.,s,100.)*(.92*sin(s*.035)+.73*sin(s*.067));
    }
    for(int stage=0;stage<3;++stage){
        double grade=.219*spacing;
        for(int k=1;k<=last;k++)h[k]=min(h[k],h[k-1]+grade);
        for(int k=last-1;k>=0;k--)h[k]=min(h[k],h[k+1]+grade);
        int w=stage?17:25;
        for(int k=0;k<=last;k++){
            double sum=0.;
            for(int j=-w;j<=w;++j)sum+=(w+1-abs(j))*h[clamp(k+j,0,last)];
            temp[k]=sum/sq(double(w+1));
        }
        temp.swap(h);
    }
    for(int k=0;k<=last;k++){
        auto& p=points[k];double s=p.metres;
        // Two crests, then a short series of rollers on the return
        // traverse. The shape, not a velocity change, gives the lift.
        auto knoll=[&](double center,double radius,double height){
            double t=abs(s-center)/radius;
            return t<1.?height*sq(1.-t*t):0.;
        };
        h[k]+=knoll(crests[0].first,11.85,.76)+knoll(crests[1].first,15.4,1.04);
        h[k]+=knoll(crests[2].first,9.28,.34)+knoll(2948.,9.28,.42)+knoll(crests[2].last,9.28,.34);
        double mouth=smooth(9.,46.,s);
        p.at.z=mix(pass.natural(p.at.x,p.at.y),h[k],mouth);
    }
    // Regions are ordered and abut. The finish apron stays on gravel.
    using enum Surface;
    zones={{0.,409.,Gravel,"Launch"},{409.,478.,Mud,"Silt"},
        {478.,626.,Gravel,"Lower track"},{626.,656.,Water,"Spring"},
        {656.,1080.,Gravel,"Meadow"},{1080.,1215.,Rock,"Table rock"},
        {1215.,1746.,Gravel,"West hairpin"},{1746.,1812.,Mud,"Logging ruts"},
        {1812.,2331.,Gravel,"Esses"},{2331.,2474.,Rock,"Upper shelf"},
        {2474.,3252.,Gravel,"Three crests"},{3252.,3420.,Mud,"Marsh"},
        {3420.,3672.,Gravel,"Cross slope"},{3672.,3978.,Rock,"Crags"},
        {3978.,4798.,Gravel,"Ridgeline"},{4798.,4976.,Rock,"Stone steps"},
        {4976.,length(),Gravel,"Wind farm"}};
    for(int j=0;j<rows;++j)for(int i=0;i<cols;++i){
        auto& c=field[j*cols+i];
        if(c.s<=5.||distances[j*cols+i]>=sq(35.))continue;
        V a{x0+i*dx,y0+j*dx};
        auto f=locate(a);
        double s=f.s,d=f.d,w=halfWidth(s),free=f.gap-w;
        if(free>17.8)continue;
        auto p=at(s);
        double outer=smooth(17.6,.88,free);
        double strength=outer*smooth(8.5,23.,s);
        double tire=ease(145.,length()-86.,s,24.);
        double h=p.at.z+p.bank*clamp(d,-5.,5.);
        h-=tire*(.0038*sq(min(f.gap,w))+.024*max(0.,min(free,4.)));
        // Draw both tire grooves in the height field. Between them the
        // crown undulates independently. Local stone outcrops and ruts
        // alternate between wheels, with the wider road still passable.
        auto& z=zone(s);
        double mixIn=ease(z.start,z.end,s,7.);
        double rut=exp(-sq((abs(d+.16*sin(.171*s))-.844)*2.34));
        double height=.010*sin(.858*s+1.39*d)+.014*sin(.498*s-.69*d)+.005*sin(1.47*s+.81*d);
        height+=.009*(noise(uint32_t(j*cols+i))-.5)-.022*rut;
        if(z.terrain==Mud)height-=mixIn*(.041*rut+.023*sin(s*.98+d*2.)+.013*cos(s*1.25-d*.57));
        if(z.terrain==Water)height-=mixIn*(.042+.009*cos(.66*s));
        if(z.terrain==Rock){
            double shelf=ease(1072.,1121.,s,8.)+.7*ease(2330.,2474.,s,13.)+
                         ease(3672.,3978.,s,18.)+.83*ease(4798.,4976.,s,19.);
            double stone=sin(.904*s+1.89*d)*sin(1.472*s-d*.283);
            height+=shelf*(.061*stone+.034*sin(1.463*s-1.771*d)+.025*cos(.531*s+.895*d));
            for(double center:{2384.,2404.,3710.,3740.,3860.,3918.,4842.,4906.}){
                if(abs(center-s)>=6.)continue;
                double right=sin(center)>.0?-1.:1.;
                double k=(s-center)*.62-right*d*.31;
                height+=.139*exp(-k*k-sq((d-.81*right)*1.23));
                height+=.103*exp(-sq(k-2.37)-sq((d+.81*right)*1.12));
            }
        }
        double jump=ease(206.,293.,s,20.)+ease(1095.,1200.,s,21.)+ease(2893.,3012.,s,18.);
        height*=1.-.77*jump;
        height-=.15*exp(-sq((free-1.82)*.93));
        h+=tire*height*smooth(5.1,.54,free);
        c.h=float((h-pass.natural(a.x,a.y))*strength);
    }
}
double Roadbook::relief(double x,double y)const{
    if(!bounds(x,y))return 0.;
    x=(x-x0)/dx;y=(y-y0)/dx;
    int i=int(x),j=int(y);auto p=&field[j*cols+i];
    if(p->s<0.)return 0.;
    x-=i;y-=j;
    auto row=[&](int k){
        auto q=p+cols*k;
        return cubic(q[-1].h,q[0].h,q[1].h,q[2].h,x);
    };
    return cubic(row(-1),row(0),row(1),row(2),y);
}
void Roadbook::boundsForTiles(){
    // Project the cubic tensor patches to Bernstein form once, alongside
    // the height data. Every derivative lies inside the hull of the
    // first differences. Union the bounds in 5 m squares.
    using Span=std::array<double,4>;
    auto cast=[](double a,double b,double c,double d){
        return Span{b,b+(c-a)/6.,c-(d-b)/6.,c};
    };
    for(int j=1;j<rows-2;j++)for(int i=1;i<cols-2;i++){
        if(field[j*cols+i].s<0.)continue;
        auto& cell=blocks[(j/step)*n+i/step];
        auto sample=[&](int axis,double d){
            cell.lower[axis]=min(cell.lower[axis],d);
            cell.upper[axis]=max(cell.upper[axis],d);
        };
        Span row[4],prev{};
        for(int k=0;k<4;++k){
            auto p=&field[(j+k-1)*cols+i];
            row[k]=cast(p[-1].h,p[0].h,p[1].h,p[2].h);
        }
        for(int u=0;u<4;++u){
            Span column=cast(row[0][u],row[1][u],row[2][u],row[3][u]);
            if(u)for(int k=0;k<4;++k)sample(0,column[k]-prev[k]);
            for(int k=1;k<4;++k)sample(1,column[k]-column[k-1]);
            prev=column;
        }
    }
}
void Roadbook::slopes(double x,double y,double radius,Slopes& bound)const{
    if(x-radius>1475.||x+radius<25.||y-radius>1610.||y+radius<1206.)return;
    int a=clamp(int((x-x0-radius)/tile),0,n-1),b=clamp(int((x-x0+radius)/tile),0,n-1);
    int c=clamp(int((y-y0-radius)/tile),0,m-1),d=clamp(int((y-y0+radius)/tile),0,m-1);
    V lo{},hi{};
    for(int j=c;j<=d;j++)for(int i=a;i<=b;i++){
        auto& p=blocks[j*n+i];
        for(int k=0;k<2;k++){
            lo[k]=min(lo[k],p.lower[k]);hi[k]=max(hi[k],p.upper[k]);
        }
    }
    bound.lower+=lo*(3./dx);bound.upper+=hi*(3./dx);
}

void furnish(Site& site){
    const auto& track=road();
    const auto& pass=alpine::pass();
    // Signs and their posts use the same installations as the paved
    // road. Keep them outside both the track and its gravel shoulders.
    auto board=[&](double s,int hand,Sign label,double w=3.1){
        auto p=track.at(s);
        auto u=p.dir*hand;
        double reach=track.halfWidth(s)+2.12+w*.5;
        auto at=p.at-left(u)*reach;
        site.board(at,u,label,w,w*.25,1.05);
    };
    // Drivers approach the junction from either side on the main pass.
    // The branch lies to the west, across the lane from the northbound board.
    auto junction=track.at(0.).at;
    site.board(junction-X*9.52+Y*18.,-Y,Sign::TimberRight,5.2,1.3,1.18);
    site.board(junction+X*9.52-Y*18.,Y,Sign::TimberLeft,5.2,1.3,1.18);
    board(36.,1,Sign::Timber,4.4);
    board(lead,1,Sign::Start);
    board(lead,-1,Sign::Start);
    board(track.finish(),1,Sign::Start);
    board(track.finish(),-1,Sign::Start);
    board(track.finish()+41.,-1,Sign::Timber,4.4);
    board(60.,-1,Sign::Return);
    for(auto& turn:track.turns()){
        if(turn.radius>45.&&abs(turn.turn)<1.29)continue;
        bool tight=abs(turn.turn)>2.02||turn.radius<18.;
        for(int hand:{-1,1}){
            double s=(hand>0?turn.first:turn.last)-hand*37.;
            board(s,hand,tight?Sign::Hairpin:Sign::Slow);
            board(turn.apex-hand*12.,hand,turn.turn*hand>0.?Sign::Left:Sign::Right,2.4);
        }
    }
    for(double s:{249.,1146.})for(int hand:{1,-1})board(s-hand*59.,hand,Sign::Jump,2.7);
    for(auto& z:track.sections())if(z.terrain==Surface::Mud||z.terrain==Surface::Water){
        auto name=z.terrain==Surface::Mud?Sign::Ruts:Sign::Ford;
        board(z.start-21.,1,name);board(z.end+21.,-1,name);
    }
    // Move any intersecting trunks out to the cut. Preserve all earlier
    // object ids and random seeds. Only add new trees after the survey.
    constexpr int stride=760,rows=226;
    std::vector<uint8_t> slots(stride*rows);
    auto mark=[&](V a,int radius,bool test=false){
        int x=int(a.x*.5),y=int((a.y-1180.)*.5);
        if(x<radius||x>=stride-radius||y<radius||y>=rows-radius)return true;
        if(test)return slots[y*stride+x]!=0;
        for(int j=y-radius;j<=y+radius;j++)
            for(int i=x-radius;i<=x+radius;i++)slots[j*stride+i]=1;
        return false;
    };
    for(auto& sign:site.structures)if(sign.type==Furnishing::Board)mark(sign.p,2);
    auto plantable=[&](V p){
        if(!bounds(p.x,p.y)||mark(p,1,true))return false;
        auto f=track.locate(p);
        if(f.gap<track.halfWidth(f.s)+3.42||pass.locate(p).near(18.))return false;
        double dx=site.height(p.x+1.,p.y)-site.height(p.x-1.,p.y);
        double dy=site.height(p.x,p.y+1.)-site.height(p.x,p.y-1.);
        return (dx*dx+dy*dy)<sq(1.6);
    };
    for(auto& tree:site.trees){
        auto& p=tree.p;
        if(!bounds(p.x,p.y))continue;
        auto f=track.locate(p);
        if(f.gap<track.halfWidth(f.s)+4.08){
            auto u=track.at(f.s);
            double dir=std::copysign(1.,f.d);
            for(unsigned k=0;k<36;++k){
                double d=track.halfWidth(f.s)+4.3+noise(tree.seed+7*k)*9.4;
                auto q=u.at+left(u.dir)*(dir*d)+u.dir*(k*.62*(noise(tree.seed+13*k)-.5));
                if(k<35&&!plantable(q))continue;
                p=q;break;
            }
        }
        mark(p,1);
        p.z=site.height(p.x,p.y);
        site.objects.at(tree.object).center=p+Z*(tree.height*.393);
    }
    uint32_t seed=93170054;
    auto random=[&](){return noise(++seed);};
    for(int j=12;j<16;++j)for(int i=0;i<14;++i){
        double grove=.45+.55*random();
        for(int k=0;k<119*grove;++k){
            V p{100.*(i+random()),100.*(j+random())};
            auto at=track.locate(p);
            if(!at.near(27.)||at.s<64.||!plantable(p))continue;
            double meadow=ease(302.,810.,at.s,72.)+ease(4110.,4440.,at.s,59.);
            if(meadow*.92>random())continue;
            double h=6.36+random()*11.46;
            double r=clamp(.0157*h,.092,.272);
            p.z=site.height(p.x,p.y);
            int id=site.place(Solid::Trunk,p+Z*(.393*h),{2*r,2*r,.786*h});
            site.trees.push_back({p,h,r,seed,int(hash32(seed)%4)+(random()<.33?4:0),id});
            mark(p,1);
        }
    }
}
} // namespace pg::timber
