#include "mesh.hpp"
#include "bay.hpp"
#include "luggage.hpp"
#include <utility>
#include <fstream>
#include <cstring>
#include <string_view>
#include <stdexcept>
namespace pg::art {
using namespace spec;
namespace {
template<class F> void strip(Mesh& m,int n,F f,double r,Paint paint,int sides=6){
    std::vector<V> path;path.reserve(n+1);for(int i=0;i<=n;i++)path.push_back(f(double(i)/n));
    m.line(path,r,paint,sides);
}
V radial(double a,double r,double y){return {r*cos(a),y,r*sin(a)};}
#if defined(PG_PUBLIC_BUILD)
// Raised three-piece Proving Ground emblem. Each cap has an inset edge,
// rolled lip and a shallow foot above the paint. Stamp the assembly
// on every vertex so that the badge follows the lid through a separation.
void crest(Mesh& m,V at,V right,V up,double size,int group=0,int panel=0){
    V n=unit(cross(right,up),Z);
    auto piece=[&](V a,V b,V c,V d,bool small=false){
        V corners[4]={a,b,c,d};
        auto first=m.vertices.size();
        V center=(a+b+c+d)*.25;
        auto atCorner=[&](int i,double k,double depth){
            V t=mix(center,corners[i%4],k);
            return at+(right*(t.x-16)+up*(16-t.y))*(size/32.)+n*depth;
        };
        auto face=[&](int i){return atCorner(i,.928,0.);};
        auto lip=[&](int i){return atCorner(i,1.,-.007*size);};
        auto root=[&](int i){return atCorner(i,.98,(group==1?-.033:-.096)*size);};
        // Every face of the hood emblem is mounted on the outer skin.
        // The small underhood hardware uses a separate latch anchor.
        Kind finish=group==1?Chrome:WheelMetal;
        m.face(face(0),face(3),face(2),face(1),{small?0xff662cu:0xc9d2dcu,finish},n);
        for(int i=0;i<4;i++){
            m.face(face(i),face(i+1),lip(i+1),lip(i),{0xf6f7f8,Chrome});
            m.face(lip(i),lip(i+1),root(i+1),root(i),{0x3c4047,finish});
        }
        for(size_t j=first;j<m.vertices.size();j++){
            m.vertices[j].weights=group;
            m.vertices[j].joints=panel;
        }
    };
    piece({0,27},{12,5},{19,5},{7,27});
    piece({11,27},{23,5},{30,5},{18,27});
    piece({22,27},{29,14},{32,20},{29,27},true);
}
void prototypeDetails(Bodywork& art){
    crest(art.shell,{3.594,0,.6736},Y,unit({-1.,0,.502},Z),.069,1,5);
    crest(art.shell,{-.8982,0,.922},-Y,unit({.218,0,1.},Z),.039,0,6);
    auto& m=art.steering;
    crest(m,{-.0593,0,.006},-Y,unit({.116,0.,1.},Z),.029);
    // Recessed thumbwheels with knurled edges, index marks and tactile keys.
    // These are in the rotating handwheel's sloped local frame.
    for(int s:{-1,1}){
        V p={-.046,.098*s,.009};
        m.bevel(p+X*.002,{.010,.023,.022},.004,{0x151619,Trim});
        m.cylinder(p-.008*Y,p+.008*Y,.0081,{0x71777e,WheelMetal},36);
        m.cylinder(p-.0065*Y,p+.0065*Y,.00855,{0x2a2a2c,RimBlack},40);
        for(int j=0;j<20;j++){
            V bar=p+ry(j*pi/10.)*X*.00853;
            m.cylinder(bar-.0061*Y,bar+.0061*Y,.00041,{0x555962,WheelMetal},5);
        }
        for(int side:{-1,1}){
            V o=p+Y*(side*.0175);
            o.x-=.0045+.005*side*s;
            m.bevel(o+X*.0035,{.006,.0105,.014},.0028,{0x292d32,Trim});
            m.line({o+Z*.002,o+Y*(side*.0025),o-Z*.002},.00046,silver,5);
        }
        V key=p-Y*(s*.022)+Z*.018;
        key.x=-.04;
        m.bevel(key+X*.004,{.007,.019,.009},.003,{0x272b30,Trim});
        m.line({key+Y*.004,key-Y*.004},.00051,silver,5);
        V head=key+Y*(s*.004);
        m.line({head-Y*(s*.0025)+Z*.002,head,head-Y*(s*.0025)-Z*.002},.0005,silver,5);
    }
}
#endif
constexpr double coverPitch=2*pi/7,coverHome=1.521;
void roadCover(Mesh& m){
    // Form the cover as seven matte blades, each with a separate piano black
    // window, recessed throat and rim return. The disc behind is visible.
    constexpr Paint gloss{0x15161a,RimBlack},graphite{0x414247,Rim};
    for(int k=0;k<7;k++){
        double center=coverHome+k*coverPitch;
        auto y=[](double t,double w){return .1065+.0117*sin(.25+2.55*t)+.0023*w*(1-t);};
        auto blade=[&](double u,double v,double lift=0.){
            double t=.5-.5*cos(u*pi);
            double a=center+.175+.058*(1-t)+v*(coverPitch-.349-.089*(1-t));
            double r=.055+.178*t+.014*sq(v-.47)*4*std::exp(-t*45.);
            return radial(a,r,y(t,v)-.0024*sq(2*v-1)+lift);
        };
        m.patch(15,8,graphite,[&](double u,double v){return blade(u,v);});
        for(int edge:{0,1}){
            m.patch(15,3,gloss,[&](double t,double v){return blade(t,edge,-v*.014);});
            strip(m,15,[&](double t){return blade(t,edge,-.0012);},.0016,gloss,7);
            m.patch(8,3,gloss,[&](double t,double v){return blade(edge,t,-v*.012);});
        }
        strip(m,10,[&](double v){return blade(0,v,-.001);},.0017,gloss,7);
        // Rolled edges around each aperture. Truncate a rounded superellipse
        // down to the opening, then turn the surface back toward the rotor.
        auto slot=[&](double phi,double layer){
            double a=cos(phi),b=sin(phi);
            double t=std::copysign(pow(abs(a),.40),a);
            double v=std::copysign(pow(abs(b),.47),b);
            double r=mix(.145+.049*t,.144+.089*t,layer);
            double half=mix(.067+.013*(1-t),.174+.042*(1-t)*.5,layer);
            double twist=.018*(1.-t)+.015;
            return radial(center+twist+v*half,r,mix(.085,y(sat((r-.055)/.178),0)-.002,layer)-.004*sin(layer*pi));
        };
        m.patch(36,5,gloss,[&](double u,double v){return slot(u*2*pi,v);});
        m.patch(36,1,{0x16181b,Grill},[&](double u,double v){return slot(u*2*pi,0)-Y*(.013*v);});
        m.patch(12,3,gloss,[&](double u,double v){
            return radial(center+(v-.5)*.49,.033+.063*u,.105-.015*sq(u)+.005*sin(v*pi)*sin(u*pi));
        });
        m.patch(9,3,gloss,[&](double u,double v){
            return radial(center+.15+v*(coverPitch-.25),.037+.077*u,.104-.005*u);
        });
    }
}
void wheels(Bodywork& art){
    // Local Y faces out. The same geometry is mirrored by the assembly transform.
    auto& m=art.wheel;
    std::vector<V> tire={{-.101,.229},{-.112,.244},{-.1174,.269},{-.1175,.288},{-.112,.311},
        {-.105,.321},{-.098,.328},{-.087,.3325},{-.07,.3338},{-.058,.3339},{-.054,.32690},{-.049,.32696},
        {-.045,.3342},{-.024,.3343},{-.022,.32720},{-.016,.32722},{-.014,.33435},{.013,.33435},
        {.015,.32722},{.021,.32720},{.023,.3343},{.046,.3342},{.048,.32697},{.055,.32689},{.059,.3339},
        {.07,.3338},{.086,.3325},{.099,.327},{.108,.317},{.112,.31},{.116,.294},{.1175,.278},
        {.116,.261},{.111,.242},{.106,.227},{.088,.219},{-.10,.221}};
    // The four circumferential grooves are 7.1 mm below the crowned
    // running surface. The lands recede independently with band wear.
    art.tires[0].profile({},Y,tire,rubber,116);
    for(int i=1;i<TireSet::count;++i)makeTread(art.tires[i],Compound(i));
    m.profile({},Y,{{.108,.229},{.112,.233},{.114,.236},{.107,.239},{-.11,.239},{-.111,.229},{.108,.229}},black,72);
    m.ring(Y*.114,Y,.254,.0018,{0x28282a,Rubber},76,4);
    m.ring(Y*.115,Y,.297,.0015,{0x292a2b,Rubber},76,4);
    // Apply the tire name to the curved outer wall. Two copies leave
    // one above the contact patch at any wheel angle.
    auto lettering=[](Mesh& m,int id,double a,double span,RGB ink,double height){
        auto begin=m.vertices.size();
        m.patch(40,5,{ink,TyreLetter},[&](double u,double v){
            double t=a+(u-.5)*span;
            double r=.2775+height*(.5-v);
            return radial(t,r,.1185-6.1*sq(r-.2775));
        });
        for(auto i=begin;i<m.vertices.size();i++){
            auto& v=m.vertices[i];
            v.u=(int(id)%boardCols+.004+.992*v.u)/boardCols;
            v.v=(int(id)/boardCols+.015+.97*v.v)/boardRows;
        }
    };
    for(int k=0;k<2;k++){
        lettering(m,int(Sign::Sidewall),k*pi+.40,.68,0x64676a,.021);
        constexpr std::array<RGB,TireSet::count> dye={0x797d80,0xa7cddd,0xe6f3ff,0xdac6a0,0xf7eed4};
        for(int i=0;i<TireSet::count;i++){
            int id=i?int(Sign::Count)+i-1:int(Sign::WheelName);
            lettering(art.tires[i],id,k*pi+1.64,.98,dye[i],i?.033:.026);
        }
    }
    constexpr Paint gloss{0x15161a,RimBlack};
    roadCover(art.tires[int(Compound::Road)]);
    m.profile({},Y,{{.080,.216},{.096,.222},{.105,.229},{.109,.230},{.109,.236},
        {.107,.238},{.096,.238},{.085,.232},{-.106,.227},{-.107,.214},{.080,.216}},{0x2d3034,Rim},98);
    m.profile({},Y,{{.091,.033},{.103,.033},{.106,.037},{.108,.049},{.104,.087},
        {.092,.099},{.08,.099},{.08,.047},{.091,.033}},gloss,98);
    m.ring(Y*.107,Y,.2315,.0012,{0x4d5055,Rim},98,5);
    V valve=radial(coverHome-2*coverPitch,.21,.091);
    m.cylinder(valve,valve+Y*.018,.006,black,12);
    m.cylinder(valve+Y*.018,valve+Y*.022,.0063,steel,12);
    m.cylinder(-Y*.03,Y*.082,.071,{0x1e2022,Rim},56,.061);
    m.cylinder(Y*.096,Y*.108,.035,gloss,56);
    m.cylinder(Y*.107,Y*.110,.026,{0x212227,RimBlack},48);
    m.ring(Y*.11,Y,.026,.0008,{0x727379,Rim},52,5);
#if defined(PG_PUBLIC_BUILD)
    crest(m,Y*.1112,-X,Z,.036);
#else
    auto badge=Paint{0x919195,WheelMetal};
    strip(m,13,[&](double t){double x=(t-.5)*.035;return V{x,.111,.014-10*x*x};},.001,badge,6);
    m.line({{-.015,.111,.008},{-.005,.111,.010},{0,.111,.007},{.005,.111,.010},{.015,.111,.008}},.0017,badge,6);
    m.triangle({-.004,.111,.008},{.004,.111,.008},{0,.111,-.019},badge);

#endif
    for(int j=0;j<2;j++){
        auto& b=art.discs[j];double r=j?.1675:.16,thickness=j?.020:.025;
        b.cylinder(-Y*.068,Y*.042,.075,black,24);
        for(int k:{-1,1}){
            V c=Y*(.034+k*thickness*.388);
            b.cylinder(c-Y*.003,c+Y*.003,r,{0x909396,Rotor},52);
        }
        for(int k=0;k<44;k++){
            double a=2*pi*k/44;
            b.box(radial(a,r-.007,.034),{.012,.013,.0035},steel,ry(-a));
        }
        b.cylinder(Y*.046,Y*.052,.082,{0x48494a,RimBlack},36);
        for(double rad:{.116,.137,.154})b.ring(Y*(.034+.39*thickness+.0031),Y,rad,.0006,steel,56,4);
        auto& cal=art.brakes[j];
        cal.bevel({j?.136:-.144,.035,.01},{.068,.086,.155},.021,{0x535459,RimBlack},ry(j?.07:-.07),2);
        cal.bevel({j?.14:-.15,.079,.01},{.045,.009,.118},.004,{0x74777b,WheelMetal},ry(j?.07:-.07),1);
        for(int s:{1,-1}){
            V head={j?.144:-.150,.082,.01+s*.044};
            cal.cylinder(head,head+Y*.006,.0068,steel,6);
        }
    }
}

// Preprocessed little-endian arrays. Resolve material names at runtime so an
// enum insertion cannot change a car's paint into another shader by accident.
Kind shader(std::string_view name){
    constexpr std::pair<std::string_view,Kind> kinds[]={
        {"Body",Body},{"Chrome",Chrome},{"Glass",Glass},{"BlackGlass",BlackGlass},
        {"Interior",Interior},{"Leather",Leather},{"Fabric",Fabric},{"Trim",Trim},
        {"Display",Display},{"Led",Led},{"Brake",Brake},{"Tail",Tail},{"Lens",Lens},
        {"Mirror",Mirror},{"DashLight",DashLight},{"WheelMetal",WheelMetal},
        {"Grill",Grill},{"Indicator",Indicator},{"Cover",Cover}};
    for(auto [key,value]:kinds)if(name==key)return value;
    throw std::runtime_error("Unrecognized Highland material");
}
void readCar(const fs::path& path,Bodywork& car){
    std::ifstream in(path,std::ios::binary);
    if(!in)throw std::runtime_error("Missing car mesh: "+path.string());
    auto fail=[](){throw std::runtime_error("Corrupt Highland mesh");};
    auto read=[&](void* data,size_t n){if(!in.read(static_cast<char*>(data),n))fail();};
    struct Header{char tag[4];uint32_t count;} h;
    read(&h,sizeof(h));
    if(memcmp(h.tag,"PGA2",4)||h.count>200)fail();
    using Item=std::pair<std::string_view,Mesh*>;
    const Item slots[]={{"shell",&car.shell},{"fitting",&car.shell},{"windows",&car.windows},{"cabin",&car.cabin},
        {"frontSeat",&car.frontSeat},{"steering",&car.steering},{"dashboard",&car.dashboard}};
    struct Row{F3 p,n;float u,v;};
    struct Section{char group[16],shader[16];uint32_t rgb,vertices,faces;};
    static_assert(sizeof(Row)==32&&sizeof(Section)==44);
    std::vector<Row> rows;
    for(uint32_t i=0;i<h.count;i++){
        Section s;read(&s,sizeof(s));
        if(s.vertices>500000||s.faces>500000||s.group[15]||s.shader[15])fail();
#if defined(PG_PUBLIC_BUILD)
        // The bundle has these removed at packaging time. Apply the same
        // change to development tests that read the full asset directly.
        if((s.rgb==0xf3f5ff&&s.vertices==357)||(s.rgb==0xeeeef1&&s.vertices==4856)||
           (s.rgb==0xcfd4d9&&s.vertices==345)){
            in.seekg(32*s.vertices+12*s.faces,std::ios::cur);
            if(!in)fail();
            continue;
        }
#endif
        Mesh* target=nullptr;
        std::string_view group(s.group);auto delimiter=group.find('_');
        int tag=delimiter==group.npos?0:std::atoi(s.group+delimiter+1);
        for(auto [name,mesh]:slots)if(name==group.substr(0,delimiter))target=mesh;
        if(!target)fail();
        Paint paint{s.rgb,shader(s.shader)};
        auto& m=*target;
        auto base=uint32_t(m.vertices.size());
        rows.resize(s.vertices);
        read(rows.data(),s.vertices*sizeof(Row));
        m.vertices.reserve(m.vertices.size()+s.vertices);
        for(auto& row:rows){
            auto k=m.vertex(row.p,row.n,paint,row.u,row.v);
            // Until skinRig builds the final skin, store the assembly
            // and the small-scale deformation group independently.
            m.vertices[k].weights=uint32_t(tag&255);
            m.vertices[k].joints=uint32_t(tag>>8);
        }
        auto start=m.indices.size();
        m.indices.resize(start+s.faces*3);
        read(m.indices.data()+start,s.faces*3*sizeof(uint32_t));
        for(size_t j=start;j<m.indices.size();j++){
            if(m.indices[j]>=s.vertices)fail();
            m.indices[j]+=base;
        }
    }
}

void wheelHouses(Mesh& shell){
    // Liner and return behind each rolled fender. The metal edge and the
    // felt travel with the shell, while the upright and arm move below them.
    const Paint felt{0x15181c,Grill};
    for(double x:{0.,spec::base})for(int s:{-1,1}){
        size_t first=shell.vertices.size();
        auto arch=[=](double a,double r,double y){
            return V{x+r*std::cos(a),y*s,.337+r*std::sin(a)};
        };
        shell.patch(58,12,felt,[&](double u,double v){
            double a=mix(-.43,pi+.43,u);
            return arch(a,.394+.013*v,mix(.891,.5,v));
        });
        shell.patch(58,3,felt,[&](double u,double v){
            double a=mix(-.43,pi+.43,u);
            return arch(a,mix(.366,.394,v),mix(.899,.891,v));
        });
        shell.patch(48,9,felt,[&](double u,double v){
            double a=mix(-.43,pi+.43,u);
            return mix(arch(a,.407,.505),V{x,.505*s,.301},v);
        });
        for(size_t k=first;k<shell.vertices.size();k++)shell.vertices[k].weights=16;
    }
}
void numberPlates(Mesh& m){
    for(int s:{1,-1}){
        auto first=m.vertices.size();
        V pivot=s==1?V{3.738,0,.444}:V{-.893,0,.747};
        M r=ry(s==1?.207:.275);
        V center=pivot+r.a*(s*.0118);
        // Rounded moulding, with a second small step at the lip of the
        // holder. The metal face keeps all 51 stations of the bend solve.
        auto panel=[&](double u,double v,double d){
            auto ordinate=[](double t,double half,int n){
                double k=(2.*t-1.)*n*.5;
                double sign=k<0.?-1.:1.;
                double edge=n*.5-abs(k);
                double l=edge<.5?0.:edge<1.5?.0021:edge<2.5?.0059:
                    .009+(edge-3.)*(half-.009)/(n*.5-3.);
                return (half-l)*sign;
            };
            V q{0,ordinate(u,.2645,56),ordinate(v,.0595,15)};
            V edge{0,clamp(q.y,-.2555,.2555),clamp(q.z,-.0505,.0505)};
            q=edge+cap(q-edge,.009);
            q*=d<-.003?.987:d>.008?.996:1.;
            return pivot+Y*(s*q.y)-r.c*q.z+r.a*(s*d);
        };
        for(int j:{0,1}){
            m.patch(56,15,black,[&](double u,double v){return panel(u,v,j?.0095:-.009);});
            for(auto part:{std::pair{-.009,-.003},std::pair{-.003,.0078},std::pair{.0078,.0095}}){
                m.patch(56,1,black,[&](double u,double v){return panel(u,j,mix(part.first,part.second,v));});
                m.patch(1,15,black,[&](double u,double v){return panel(j,v,mix(part.first,part.second,u));});
            }
        }
        auto start=m.vertices.size();
        m.patch(50,9,{0xffffff,Plate},[&](double u,double v){return center+Y*(s*.518*(u-.5))-r.c*(.109*(v-.5));});
        for(size_t k=start;k<m.vertices.size();k++){
            auto& v=m.vertices[k];
            v.u=(int(Sign::Plate)%boardCols+.005+.99*v.u)/boardCols;
            v.v=(int(Sign::Plate)/boardCols+.007+.986*v.v)/boardRows;
        }
        for(int j:{-1,1}){
            V head=center+Y*(.232*j)+r.c*.044;
            m.cylinder(head,head+r.a*(s*.0018),.0025,steel,10);
        }
        for(size_t k=first;k<m.vertices.size();k++)m.vertices[k].weights=s>0?14:15;
    }
}
} // namespace
Bodywork makeCar(const fs::path& resources){
    Bodywork car;
    readCar(resources/"Highland.pgmesh",car);
#if !defined(PG_PUBLIC_BUILD)
    auto personal=resources/"Steering.pgmesh";
    if(!fs::exists(personal))personal=resources/"local/Steering.pgmesh";
    if(fs::exists(personal)){
        car.steering.clear();
        readCar(personal,car);
        sign(car.steering,{-.0534,0,.009},-Y*.069,-Z*.012,Sign::Brand,Plate,0xb7b9c1);
    }
#else
    prototypeDetails(car);
#endif
    wheelHouses(car.shell);
    bay::equipment(car.shell);
    luggage::equipment(car.shell);
    numberPlates(car.shell);
    wheels(car);
    return car;
}
} // namespace pg::art

