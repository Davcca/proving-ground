#include "crash.hpp"
#include "body_points.hpp"
#include <stdexcept>
#include <unordered_set>
namespace pg {
namespace {
using S=Stock;
using J=JointType;
using D=Zone;
// Public material families, reduced to effective stress and joint parameters.
// The listed gauges, stocks per part and section properties are engineering
// estimates. Steel strength bands in the repair guide are tensile, not yield.
constexpr Sheet grades[]{
    {"5xxx aluminium",2700,70,133,.48,.235,.011},
    {"6xxx aluminium",2700,69,248,.37,.164,.013},
    {"Al extrusion",2700,69,244,.27,.15,.014},
    {"Cast aluminium",2680,72,187,.14,.071,.011},
    {"Mild steel",7840,202,183,.55,.31,.028},
    {"High-strength steel",7850,205,424,.40,.196,.033},
    {"UHSS",7850,208,875,.26,.115,.023},
    {"Polymer",1020,1.35,27,.56,.52,.039},
    {"Laminated glass",2420,65,41,.03,.021,.005},
    {"Tempered glass",2490,67,86,.014,.018,.006},
    {"Polycarbonate",1200,2.4,62,.35,.12,.028}
};
// One column of a folded member, or a supported patch of outer sheet.
// width x gauge sets the section. stability condenses the force loss from
// initial buckling, cutouts, member orientation and additional folds.
// The door outer, waist, inner pressing, bar and two rocker flanges share
// their respective load paths. Do not assign each the whole door capacity.
constexpr Section profiles[]{
    {"Front fascia",S::Polymer,3.0,65,.0152,.793,.059,.1046,{.104,.083,.2,1}},
    {"Rear fascia",S::Polymer,3.1,63,.052,.663,.055,.24},
    {"Headlamp",S::Polycarbonate,2.3,59,.01238,.691,.01736,.1394,{.104,.083,.2,1}},
    {"Rear lamp",S::Polycarbonate,2.2,62,.078,.561,.013,.30},
    {"Front fender",S::Al6,.91,72,.008023,.621,.0186,.1089,{.104,.083,.2,1}},
    {"Rear quarter",S::Mild,.82,75,.074,.444,.016,.28},
    {"Hood",S::Al6,.95,77,0.00419069,.752,.01736,0.0635653,{.104,.083,.2,1}},
    {"Deck lid",S::Al5,1.02,79,.071,.568,.016,.23},
    {"Front door",S::Al6,.98,72,.00359138,.452,.0101359,.195988,{.059,.036,.47,.56}},
    {"Rear door",S::Al6,.98,72,.00359138,.439,.0101359,.195988,{.059,.036,.47,.56}},
    {"Sill cover",S::Polymer,3.1,76,.0356718,.367,.00868,.408,{.059,.036,.47,.56}},
    {"Roof edge",S::Mild,.83,72,.0919113,.281,.015,.29},
    {"Side glass",S::Laminate,4.2,69,.0418427,.484,.009,.157205},
    {"Windscreen",S::Laminate,4.9,81,.051,.445,.012,.18},
    {"Glass roof",S::Laminate,5.6,81,.055,.371,.012,.19},
    {"Backlight",S::Toughened,3.8,73,.036,.438,.013,.17},
    {"Mirror",S::Polymer,2.7,30,.096,.275,.017,.24},
    {"Floor shield",S::Al5,1.8,113,.0809028,.148,.0119,.476},
    {"Undertray",S::Polymer,3.8,108,.01221,.309,.01984,.1046,{.104,.083,.2,1}},
    {"Front beam",S::Extrusion,2.9,92,.1836,.625,.01692,.1264,{.167,.193,.09,1,.278}},
    {"Crash box",S::Extrusion,2.2,168,.08877,.452,.01974,.1177,{.1052,.193,.09,1,.278}},
    {"Front rail",S::HSS,1.55,177,.026906,.383,.0248,.1351,{.015,.036,.1,1}},
    {"Upper rail",S::HSS,1.14,136,.03711,.412,.02232,.122,{.015,.036,.1,1}},
    {"Rear rail",S::HSS,1.54,174,.138,.399,.021,.31},
    {"Rear beam",S::Extrusion,2.9,95,.095,.544,.018,.28},
    {"Door guard",S::UHSS,1.45,72,.0106549,.23733,.00657,.140467,{.055,.053,.56,.56}},
    {"Rocker",S::Extrusion,2.6,118,.498058,.187,.00565765,.515732,{.0391,.035904,.13276,.526}},
    {"A-pillar",S::UHSS,1.62,90,.09133,.22,.018,.27},
    {"B-pillar",S::UHSS,1.83,91,.11551,.174,.01043,.23044},
    {"C-pillar",S::HSS,1.5,102,.123,.262,.021,.27},
    {"Roof rail",S::UHSS,1.46,86,.04335,.192,.019,.28},
    {"Roof header",S::HSS,1.1,111,.104,.243,.017,.23},
    {"Floor crossmember",S::HSS,1.64,138,.172,.143,.016,.30},
    {"Battery case",S::Extrusion,3.6,121,.208574,.094,.01275,.527},
    {"Suspension tower",S::Casting,4.0,112,.172,.261,.017,.31},
    {"Subframe",S::Extrusion,3.1,144,.168,.267,.021,.28},
    {"Dash beam",S::HSS,1.48,171,.144,.186,.018,.30},
    {"Cooling cassette",S::Al5,1.25,172,0.0079326,.338,.02356,0.149694,{.015,.036,.1,1}},
    {"Front drive unit",S::Casting,4.72,147,.003441,.158,.02108,.1394,{.118,.04,3,1}},
    {"Door waist rail",S::HSS,1.08,80,.00962919,.2254,.00739,.298762,{.055,.053,.56,.56}},
    {"Door inner frame",S::Al5,1.32,69,.0128664,.381,.00657,.389,{.055,.053,.56,.56}},
    {"Inner rocker",S::HSS,1.65,120,.100922,.138,.00565765,.34407,{.0238,.053,.277,.526}},
    {"Ankle catcher",S::Extrusion,1.93,76,.04537,.515,.0178,.1359,{.142,.122,.069,.89}},
    {"Lower crash box",S::Extrusion,2.1,128,.03333,.345,.0188,.1137,{.0994,.122,.069,.89}},
    {"Rear drive unit",S::Casting,4.8,153,.011,.172,.022,.18,{.122,.05,2.6,.68}},
    {"Trunk floor",S::Mild,.82,96,.026,.354,.015,.235,{.061,.12,.43,.65}},
    {"Rear end panel",S::Mild,.91,104,.048,.383,.016,.23,{.087,.114,.52,.71}},
    {"Parcel shelf",S::HSS,.86,117,.065,.253,.019,.24,{.061,.143,.61,.41}},
    {"Rear seat brace",S::HSS,1.3,136,.112,.206,.014,.29},
    {"Toeboard",S::HSS,1.04,99,.083,.176,.015,.25,{.046,.072,.63,.54}},
    {"Wheelhouse",S::HSS,1.26,126,.101,.224,.017,.24,{.079,.091,.52,.62}},
    {"Lower rocker",S::Extrusion,2.1,97,.225184,.171,.00557566,.428221,{.055154,.059544,.2462,.59}},
    {"Rocker lip",S::HSS,1.35,84,.023704,.165,.010,.282,{.028,.051,.23,.47}},
    {"Door inner sheet",S::Al5,1.02,98,.009,.17013,.020115,.16236,{.065,.044,.481,.42}},
    {"Front lock carrier",S::Mild,.95,74,0.00991134,.516,0.00667382,0.0615043,{.068,.064,.236,.53}}
};
static_assert(std::size(profiles)==zoneCount&&std::size(grades)==int(S::Count));
struct Sample {int16_t x,y,z;Zone zone;uint8_t face,j,k;};
constexpr Sample samples[]={
#include "envelope.inc"
};
constexpr std::array<V,6> normals={V{},Y,-Y,X,-X,Z};
}
const Sheet& stock(Stock s){return grades[int(s)];}
const Sheet& Section::metal()const{return pg::stock(stock);}
const Section& section(Zone z){return profiles[int(z)];}
int paneIndex(Zone zone,V p){
    if(zone==D::Windscreen)return int(Pane::Front);
    if(zone==D::RoofGlass)return int(Pane::Roof);
    if(zone==D::Backlight)return int(Pane::Rear);
    return int(p.y<0)+2*(p.x<1.17);
}
FrameDef::FrameDef(){
    patch.reserve(pointLimit);links.reserve(memberLimit);
    auto add=[&](V at,V n,double r,Zone zone,int mount=-1){
        const auto& d=section(zone);const auto& mat=d.metal();
        double yield=d.area()*mat.yield*d.stability;
        // A span of bumper between the cans bends much sooner than the
        // supported section in front of either flange. The lower member
        // has a different span and its own end attachments.
        if(zone==D::Reinforcement||zone==D::LowerBeam){
            bool lower=zone==D::LowerBeam;
            double bearing=std::exp(-sq((abs(at.y)-(lower?.491:.469))/.142));
            double span=lower?1.:.215;
            yield*=mix(span,3.33-span,bearing);
        }
        // The grille opening and the lip carry little pressure before
        // the contact reaches the separate beam underneath.
        if(zone==D::Nose&&at.z<.336)yield*=at.z<.244?.122:.42;
        // Formed ribs in the toe pan and the return into the front floor
        // increase the fraction of stock carrying load. Change the local
        // collapse factor, not the measured width or the steel thickness.
        if(zone==D::ToeBoard)yield*=at.z<.44?4.6:1.7;
        double k=yield/d.elastic;
        // A generalized coordinate has a local participation mass. The gross
        // sprung mass/inertia already contains the structure. These are not
        // additional rigid bodies or ballast.
        double modal=isSkin(zone)?clamp(.24+mat.density*d.gauge*8.6e-6,.26,.48):
            clamp(.52+d.area()*mat.density*1.6e-7,.63,2.9);
        // The drive casings are compact, trussed assemblies. Their anchor
        // points move together until the castings themselves start to crack.
        if(zone==D::FrontDrive)modal=88./28.;
        if(zone==D::RearDrive)modal=98./28.;
        modal=max(modal,k*3.1e-7);
        // Reduce modal loss toward the unsupported nose, leaving
        // damping in the cabin and the rear structure unchanged.
        double damping=d.drag*2*sqrt(k*modal)*mix(1.,.809,smooth(2.54,2.77,at.x));
        int index=int(patch.size());
        patch.push_back({at,at-n*r,n,r,modal,k,yield,mat.hardening*yield/d.stroke,d.stroke,damping,mat.rate,zone,mount});
        return index;
    };
    int grid[6][56][61]{};
    for(auto& d:samples){
        double r=d.face==5?.054:d.face<=2?.046:.043;
        int i=add(V{double(d.x),double(d.y),double(d.z)}*.001,normals[d.face],r,d.zone);
        grid[d.face][d.j][d.k]=i+1;
    }
    outer=int(patch.size());
    for(int i=0;i<outer;++i)if(patch[i].zone==D::Mirror)
        housings[int(patch[i].at.y<0)].push_back(i);
    // Triangulate each sampled face, respecting apertures in the skin.
    // These facets carry no extra mass or stiffness.
    for(auto& table:grid)for(int y=0;y<55;y++)for(int x=0;x<60;x++){
        int a=table[y][x]-1,b=table[y][x+1]-1;
        int c=table[y+1][x+1]-1,e=table[y+1][x]-1;
        auto facet=[&](int i,int j,int k){
            if(min({i,j,k})<0)return;
            V p=patch[i].at,q=patch[j].at,r=patch[k].at;
            if(max({norm2(p-q),norm2(p-r),norm2(q-r)})<sq(.187))faces.push_back({i,j,k});
        };
        if(a<0)facet(b,c,e);
        else if(c<0)facet(a,b,e);
        else {facet(a,b,c);facet(a,c,e);}
    }
    std::unordered_set<uint32_t> pairs;
    auto join=[&](int a,int b,J type,bool closureMount=false){
        if(a==b)return;
        if(a>b)std::swap(a,b);
        if(!closureMount&&doorOf(patch[a].zone,patch[a].at)!=doorOf(patch[b].zone,patch[b].at))return;
        if(!closureMount&&(patch[a].zone==D::Hood)!=(patch[b].zone==D::Hood))return;
        uint32_t key=uint32_t(a)*65536+uint32_t(b);
        if(!pairs.insert(key).second)return;
        auto& i=patch[a];auto& j=patch[b];
        auto across=[&](D x,D y){return (i.zone==x&&j.zone==y)||(i.zone==y&&j.zone==x);};
        if(type==J::Seam&&across(D::Lid,D::Apron))return;
        V delta=j.center-i.center;double l=norm(delta);
        if(l<.002)return;
        auto& x=section(i.zone);auto& y=section(j.zone);
        auto& mx=x.metal();auto& my=y.metal();
        // The beam anchors sample one flange. Shearing across a complete
        // hollow extrusion also loads the return flange and the two webs.
        bool box=i.zone==j.zone&&(i.zone==D::Reinforcement||i.zone==D::RearBeam||i.zone==D::LowerBeam);
        double aeff=min(x.area(),y.area())*(box?3.05:1.);
        double elastic=min(mx.young,my.young)*1000*aeff/l;
        double capacity=min(mx.yield,my.yield)*aeff;
        bool glass=glazing(i.zone)||glazing(j.zone);
        // The beam and its joints work in series. The joint stiffness includes
        // flexibility of sheet corrugations and unsampled short sections.
        double limit[]={.40e6,.21e6,.137e6,2.78e6,.69e6,.44e6};
        double squeeze[]={.054,.031,.018,.227,.091,.071};
        double draw[]={.278,.14,.137,.46,.184,.174};
        double hinge[]={.21,.17,.15,.35,.40,.48};
        double fatigue[]={1.52,1.55,.61,1.43,.93,.95};
        int t=int(type);
        double strength=glass?.48:1.;
        // The large, unsupported door skins have less effective width
        // than a formed edge. This leaves the guard and rocker to carry
        // the line load while permitting broad indentation of both skins.
        auto door=[](Zone z){return z==D::FrontDoor||z==D::BackDoor;};
        if(door(i.zone)||door(j.zone)){strength*=.16233;limit[t]*=.16233;}
        bool fascia=i.zone==j.zone&&(i.zone==D::Nose||i.zone==D::Apron);
        if(fascia){
            // A curved thermoplastic cover can take up considerable
            // movement by local bending before the bend becomes plastic.
            limit[t]*=.56;
            hinge[t]*=.83;
            draw[t]*=1.31;
            squeeze[t]*=1.66;
        }
        double k=1/(1/elastic+1/(limit[t]*(box?1.52:1.)));
        double fail=clamp(min(mx.ductility,my.ductility)*2.6,.12,.79)*fatigue[t];
        if(glass)fail=.096;
        if(type==J::Seam&&!glass)fail=min(fail,.31);
        // Gauges across the inner and outer sheets of a closure can
        // have near-coincident centres. Use a finite local flange width
        // in the rupture test irrespective of the sampling separation.
        if(type==J::Mount||type==J::Seam)fail*=max(1.,.026/l);
        links.push_back({a,b,delta/l,l,k,capacity*squeeze[t]*strength,capacity*draw[t]*strength,
                         hinge[t]*k,fail,.5*(mx.rate+my.rate),type});
    };
    // Two-way sheet trusses. The small off-diagonal stiffness is the cost
    // of shearing a panel before folding. Boundaries get separate fasteners.
    for(int i=0;i<outer;++i){
        auto& s=samples[i];
        for(auto offset:std::array<std::array<int,2>,4>{{{1,0},{0,1},{1,1},{1,-1}}}){
            int x=s.j+offset[0],y=s.k+offset[1];if(y<0||x>=56||y>=61)continue;
            int k=grid[s.face][x][y]-1;
            if(k<0||norm2(patch[k].center-patch[i].center)>.181*.181)continue;
            bool seam=patch[i].zone!=patch[k].zone;
            bool diagonal=offset[0]!=0&&offset[1]!=0;
            if(seam&&diagonal)continue;
            join(i,k,seam?J::Seam:diagonal?J::Diagonal:J::Membrane);
        }
        // Attach opposite sampling faces across the wheel lips, fascia caps,
        // upper belts and roof rails. No shortcut through an open wheel well.
        for(int face=1;face<s.face;++face){
            int best=-1;double d2=sq(.111);
            for(int j=0;j<outer;j++)if(samples[j].face==face){
                double d=norm2(patch[i].center-patch[j].center);
                if(d<d2){best=j;d2=d;}
            }
            if(best>=0)join(i,best,patch[i].zone==patch[best].zone?J::Membrane:J::Seam);
        }
    }
    // Underside strips. All three are exposed contact surfaces. The floor
    // shield transfers local loads into the battery case and crossmembers.
    // The plastic trays terminate before the suspension and tyre openings.
    auto underside=[&](Zone z,int nx,int ny,V origin,double dx,double dy){
        int first=int(patch.size());
        double r=.5*max(dx,dy)+.005;
        for(int i=0;i<nx;i++)for(int j=0;j<ny;j++){
            V at=origin+X*(i*dx)+Y*(j*dy);
            int k=add(at,-Z,r,z);
            if(j)join(k,k-1,J::Membrane);
            if(i)join(k,k-ny,J::Membrane);
            if(i&&j){
                join(k,k-ny-1,J::Diagonal);
                join(k-1,k-ny,J::Diagonal);
                faces.push_back({k-ny-1,k-ny,k});
                faces.push_back({k-ny-1,k,k-1});
            }
        }
        for(int i=first;i<int(patch.size());++i){
            int best=-1;double distance=sq(.152);
            for(int j=0;j<first;++j){
                double gap=norm2(patch[j].center-patch[i].center);
                if(gap<distance){best=j;distance=gap;}
            }
            if(best>=0)join(best,i,J::Seam);
        }
    };
    underside(D::Shield,15,11,{.453,-.724,.138},.141,.1448);
    underside(D::Tray,5,6,{-.388,-.420,.171},.165,.168);
    underside(D::Tray,5,6,{2.600,-.420,.163},.166,.168);
    outer=int(patch.size());
    auto row=[&](Zone z,V a,V b,int count,double r,int mount=-1){
        int last=-1,older=-1;
        for(int i=0;i<=count;i++){
            int t=add(mix(a,b,double(i)/count),{},r,z,mount);
            if(last>=0)join(last,t,J::Beam);
            if(older>=0)join(older,t,J::Spot);
            older=last;last=t;
        }
    };
    auto crosscar=[&](Zone t,double x,double y,double z,int n,double r){
        row(t,{x,-y,z},{x,y,z},n,r);
    };
    auto bumper=[&](Zone z,double x,double half,double height,double sweep,double radius=.062){
        int prev=-1;
        auto* profile=z==D::RearBeam?&rearBumper:&frontBumpers[int(z==D::LowerBeam)];
        profile->first=int(patch.size());
        for(int i=-7;i<=7;++i){
            double f=i/7.;
            int j=add({x-sweep*sq(sq(f)),half*f,height},{},radius,z);
            if(prev>=0){
                profile->spans[i+6]=int(links.size());
                join(prev,j,J::Beam);
            }
            if(i>=-5)join(j-2,j,J::Spot);
            if(i>=-4)join(j-3,j,J::Spot);
            prev=j;
        }
    };
    // Independent upper and lower paths. The lower cans run into the
    // subframe, with a connection to the cooling unit above. Locations,
    // effective sections and crushed thicknesses here are estimates.
    bumper(D::Reinforcement,3.478,.681,.475,.105);
    bumper(D::LowerBeam,3.460,.632,.267,.043,.041);
    bumper(D::RearBeam,-.723,.67,.491,-.076);
    for(double x:{.54,1.153,1.825,2.293}){
        crosscar(D::FloorBeam,x,.694,.326,10,.052);
        crosscar(D::Enclosure,x,.659,.226,10,.062);
    }
    // Crown the two roof bows through the reconstructed gauge points.
    // The front header follows the slight arc of the windscreen edge.
    for(auto at:body::top){
        int first=int(patch.size());
        for(int q=-6;q<=6;q++){
            double f=q/5.,crown=1.-f*f;
            int j=add({at.x+(at.x>1.?.031:.007)*crown,at.y*f,at.z+.042*crown},{},.041,D::Bow);
            if(j>first)join(j-1,j,J::Beam);
            if(j>first+1)join(j-2,j,J::Spot);
        }
    }
    crosscar(D::DashBar,2.345,.721,.709,10,.054);
    // Ramped footwell closing the space between the front floor,
    // outboard hinge pillars and dash crossmember.
    crosscar(D::ToeBoard,2.374,.655,.398,12,.052);
    crosscar(D::ToeBoard,2.451,.670,.505,12,.056);
    crosscar(D::ToeBoard,2.474,.682,.624,12,.054);
    cooling=int(patch.size());
    crosscar(D::Cooling,3.257,.36,.517,Cooler::cols-1,.048);
    crosscar(D::Cooling,3.239,.36,.35,Cooler::cols-1,.056);
    // Sample all four faces of the cast units. Locations average to the
    // centres used by the mass quadrature, to within the grid resolution.
    crosscar(D::FrontDrive,3.049,.276,.373,6,.067);
    crosscar(D::FrontDrive,2.868,.262,.516,6,.075);
    crosscar(D::FrontDrive,2.868,.262,.288,6,.072);
    crosscar(D::FrontDrive,2.680,.262,.391,6,.077);
    crosscar(D::Cradle,2.553,.281,.264,6,.052);
    crosscar(D::Cradle,3.034,.282,.258,6,.051);
    // Rear axle package. The centre of the casting sits inside the
    // subframe. The trunk floor and panel carry the bumper load towards
    // the rails at either side, leaving a cavity above the floor.
    crosscar(D::RearDrive,-.171,.266,.425,6,.083);
    crosscar(D::RearDrive,.014,.266,.541,6,.084);
    crosscar(D::RearDrive,.014,.266,.299,6,.082);
    crosscar(D::RearDrive,.211,.266,.403,6,.083);
    crosscar(D::Cradle,-.294,.282,.340,6,.055);
    crosscar(D::Cradle,.313,.288,.311,6,.055);
    rearWall=int(patch.size());
    crosscar(D::EndPanel,-.623,.436,.455,8,.052);
    crosscar(D::EndPanel,-.615,.436,.602,8,.043);
    crosscar(D::TrunkFloor,-.608,.415,.308,8,.049);
    crosscar(D::TrunkFloor,-.470,.415,.284,8,.049);
    crosscar(D::TrunkFloor,-.335,.415,.294,8,.049);
    crosscar(D::RearShelf,-.176,.586,.891,10,.047);
    crosscar(D::RearShelf,-.028,.586,.924,10,.047);
    crosscar(D::RearBrace,.265,.524,.574,8,.052);
    for(int s:{1,-1}){
        int f=int(s<0);
        auto side=[&](double x,double y,double z){return V{x,y*s,z};};
        row(D::CrashBox,side(3.425,.495,.463),side(3.212,.412,.36),2,.062);
        row(D::LowerBox,side(3.402,.486,.272),side(3.113,.387,.255),3,.042);
        row(D::FrontRail,side(3.123,.401,.344),side(2.393,.358,.307),6,.072);
        row(D::UpperRail,side(3.279,.555,.607),side(2.708,.626,.747),5,.051);
        row(D::RearRail,side(-.625,.436,.408),side(.417,.513,.331),8,.062);
        row(D::Cradle,side(2.426,.282,.294),side(3.018,.269,.273),5,.065);
        row(D::Cradle,side(-.215,.281,.334),side(.361,.287,.285),5,.063);
        row(D::Sill,side(.404,.79862,.25844),side(2.433,.79862,.25844),21,.060798);
        row(D::LowerRocker,side(.431,.77997,.184),side(2.399,.77997,.184),20,.036352);
        row(D::RockerLip,side(.509,.7428,.32876),side(2.332,.7428,.32876),18,.042869);
        row(D::Enclosure,side(.418,.674,.229),side(2.401,.674,.229),16,.064);
        row(D::DoorBar,side(1.191,.80163,.36723),side(2.265,.78543,.56785),11,.038);
        row(D::DoorBar,side(.299,.796,.566),side(1.105,.797,.445),8,.041);
        row(D::APost,side(2.308,.77,.352),side(2.335,.77,.851),5,.062);
        row(D::APost,side(2.328,.75,.913),side(1.693,.583,1.299),7,.045);
        row(D::WheelHouse,side(2.429,.719,.331),side(2.509,.698,.661),3,.052);
        row(D::WheelHouse,side(2.509,.690,.676),side(2.725,.574,.754),2,.046);
        row(D::BPost,side(1.134,.794,.344),side(1.098,.784,.884),5,.061);
        row(D::BPost,side(1.095,.754,.957),side(1.085,.61,1.342),4,.047);
        // The rear striker bears on the return around the wheel arch.
        // Continue the aperture down to the sill so this is not a long
        // unsupported link to the roof-side portion of the C-pillar.
        row(D::CPost,side(.476,.741,.323),side(.344,.745,.642),3,.044);
        row(D::CPost,side(.310,.747,.683),side(.219,.742,.819),2,.040);
        row(D::CPost,side(.218,.775,.639),side(.003,.693,1.073),4,.054);
        row(D::CPost,side(.013,.669,1.122),side(.479,.557,1.338),5,.049);
        // The rail runs just inboard of the rolled roof edge. The door
        // inners close the load path between the guard beam, waist rail,
        // latch and hinges. There is deliberately no post over a window.
        // The visible black strip over the frameless pane is backed by the
        // rolled lip of the rail. The pressure face lies just inside the
        // surveyed skin at y ≈ 0.67 m.
        row(D::RoofRail,side(.517,.588,1.324),side(1.635,.612,1.289),12,.066);
        row(D::BeltRail,side(1.177,.7742,.846),side(2.243,.7828,.832),10,.031);
        row(D::BeltRail,side(.238,.803,.911),side(1.071,.829,.857),8,.031);
        row(D::DoorEnd,side(1.231,.811,.333),side(1.181,.836,.846),5,.029);
        row(D::DoorEnd,side(2.273,.804,.342),side(2.243,.7828,.832),5,.029);
        row(D::DoorEnd,side(1.083,.822,.351),side(1.071,.829,.857),5,.029);
        row(D::DoorEnd,side(.436,.807,.493),side(.238,.803,.911),5,.029);
        // The inner pressing sits behind the rolled-down glass channel.
        // Its outline follows the inside trim envelope, narrowing around
        // the rear wheel. Model the narrow webs around service openings
        // with a reduced section. The perimeter connects to the folded
        // ends and upper rail. The anti-intrusion bar can close the gap
        // under load without being welded to the entire inner pressing.
        for(int j=0;j<4;j++){
            double z=.408+.123*j;
            row(D::DoorInner,side(1.307-.022*j,.73857,z),side(2.204,.73164,z),8,.035);
            row(D::DoorInner,side(.646-.103*j,.720,z),side(1.041,.742,z),5,.035);
        }
        row(D::InnerSill,side(.43,.69359,.296),side(2.422,.69359,.296),19,.044);
        row(D::Tower,body::side(body::frontBay[0],s),body::side(body::frontBay[1],s),3,.064,f);
        row(D::Tower,side(-.157,.517,.722),side(.31,.527,.6),4,.065,2+f);
        row(D::RearBrace,side(.248,.501,.558),side(-.022,.543,.909),4,.039);
        row(D::EndPanel,side(-.617,.429,.594),side(-.195,.524,.711),4,.037);
        // Stamped returns under the two tail light pockets and the
        // transverse flange on the quarter, beyond the rear rails.
        row(D::EndPanel,body::side(body::rear[1],s),body::side(body::rear[0],s),3,.042);
        int pocket=int(patch.size())-1;
        row(D::EndPanel,side(-.524,.609,.798),side(-.349,.635,.790),2,.037);
        join(pocket,pocket+1,J::Beam);
    }
    // Wrapped upper carrier behind the nose. Keep its flanges independent
    // of the cross-car bumper extrusion and the two lid hinge mounts.
    int saddle=int(patch.size());
    for(int k=-8;k<=8;++k){
        double t=k/8.;
        int j=add({3.526-.149*t*t,.574*t,0.541365+.029*t*t},{},.034,D::LockCarrier);
        if(j>saddle)join(j-1,j,J::Beam);
        if(j>saddle+1)join(j-2,j,J::Spot);
    }
    // Weld the internal rails to each other. Every supporting member also
    // has distributed section anchors for unsampled mass and structure.
    for(int j=outer;j<int(patch.size());j++){
        auto& support=patch[j];
        if(support.zone==D::LockCarrier)continue;
        for(int k=outer;k<j;k++){
            if(powerUnit(support.zone)&&patch[k].zone==support.zone){
                if(norm2(patch[k].center-support.center)<sq(.421))join(j,k,J::Beam);
                continue;
            }
            // The casting is isolated from its neighbours. Do not weld
            // it to all surrounding sheet metal by nearest distance.
            if(powerUnit(support.zone)||powerUnit(patch[k].zone))continue;
            if(support.zone==D::DoorInner||patch[k].zone==D::DoorInner){
                auto z=support.zone==D::DoorInner?patch[k].zone:support.zone;
                if(z==D::DoorInner||z==D::DoorEnd||z==D::BeltRail){
                    if(norm2(patch[k].center-support.center)<sq(.152))join(j,k,J::Spot);
                }
                continue;
            }
            if(support.zone==patch[k].zone&&(support.zone==D::TrunkFloor||
               support.zone==D::EndPanel||support.zone==D::RearShelf||support.zone==D::ToeBoard)){
                if(norm2(patch[k].center-support.center)<sq(.195))join(j,k,J::Spot);
                continue;
            }
            if(patch[k].zone==support.zone&&norm2(patch[k].center-support.center)>sq(.106))continue;
            if(norm2(patch[k].center-support.center)<sq(.164))join(j,k,J::Spot);
        }
    }
    for(int i=0;i<outer;i++){
        auto& skin=patch[i];
        int closest=-1;
        double d=sq(glazing(skin.zone)?.125:skin.zone==D::Nose?.159:.135);
        for(int j=outer;j<int(patch.size());j++){
            auto& member=patch[j];
            if(powerUnit(member.zone)||member.zone==D::DoorInner||member.zone==D::LockCarrier)continue;
            if(doorOf(skin.zone,skin.at)!=doorOf(member.zone,member.at))continue;
            double d2=norm2(member.center-skin.center);
            if(d2<d){closest=j;d=d2;}
        }
        if(closest>=0)join(i,closest,J::Mount);
    }
    // Independent inner bracket, lower lug and outer return. The finite
    // release distances are in metres for these discrete fasteners. The
    // point selection, gauge and break loads are estimates. Reuse an
    // existing seam where it coincides with the specified retainer.
    auto nearest=[&](Zone z,V station,int closure=-1){
        int best=-1;double distance=.32*.32;
        for(size_t i=0;i<patch.size();i++)if(patch[i].zone==z){
            if(closure>=0&&doorOf(z,patch[i].at)!=closure)continue;
            double r=norm2(patch[i].at-station);
            if(r<distance){distance=r;best=int(i);}
        }
        if(best<0)throw std::runtime_error("Missing mounting surface");
        return best;
    };
    // Three compliant mounts per drive unit. Stroke, rate and pull-out
    // are estimates. Keep the case free to slide after bracket rupture.
    auto bushing=[&](int unit,int index,V casting,V cage,double stroke,double yield){
        int i=nearest(unit?D::RearDrive:D::FrontDrive,casting),j=nearest(D::Cradle,cage);
        size_t start=links.size();
        join(i,j,J::Mount);
        if(start==links.size())throw std::runtime_error("Invalid motor isolator");
        isolators[unit][index]=int(start);
        auto& m=links.back();
        m.kind=J::Isolator;m.k=yield/(.26*stroke);m.bend=m.k;
        m.tension=yield;m.compression=yield*1.52;m.breakPoint=stroke;m.rate=.032;
    };
    for(int s:{1,-1}){
        bushing(0,s<0,{2.868,s*.262,.516},{2.867,s*.282,.27},.061,14500.);
        bushing(1,s<0,{.014,s*.266,.541},{.026,s*.281,.317},.063,17300.);
        flanges[s<0]={nearest(D::FrontDrive,{2.868,s*.262,.516}),nearest(D::FrontDrive,{2.868,s*.262,.288})};
        flanges[2+(s<0)]={nearest(D::RearDrive,{.014,s*.266,.541}),nearest(D::RearDrive,{.014,s*.266,.299})};
    }
    bushing(0,2,{3.049,0.,.373},{3.018,0.,.273},.054,12100.);
    bushing(1,2,{-.171,0.,.425},{-.294,0.,.340},.059,14000.);
    for(int s:{1,-1}){
        int end=saddle+8+s*8,foot=end-s;
        join(end,nearest(D::UpperRail,patch[end].at),J::Mount);
        join(foot,nearest(D::Reinforcement,patch[foot].at),J::Mount);
    }
    // The hinges load the two spring towers through the inner wings.
    // The striker engages the centre of the carrier. None of the many
    // samples across the cowl, lights and side gaps can carry tension.
    for(int j=0;j<3;++j){
        bool catchPin=j==2;
        V base=catchPin?V{3.613,0,.664}:V{2.643,j==0?.609:-.609,.87};
        int pickup=nearest(D::Hood,base);
        int plate=catchPin?saddle+8:nearest(D::Tower,base);
        int index=int(links.size());
        join(pickup,plate,J::Mount,true);
        if(int(links.size())!=index+1)throw std::runtime_error("Missing hood anchor");
        closures[4][j]=index;
        auto& m=links.back();
        m.kind=catchPin?J::Latch:J::Hinge;
        m.k=catchPin?1.86e6:1.55e6;m.bend=m.k;
        m.tension=catchPin?5100:13100.;m.compression=m.tension*1.52;
        m.breakPoint=catchPin?0.0467445:.072;m.rate=.032;
    }
    // Two hinges toward the front of each aperture and one latch at
    // its trailing edge. Skin, guard and moving glass are not welded to
    // the pillars. The door can still bear against its aperture below.
    for(int id=0;id<4;++id){
        int side=id%2?-1:1;
        bool front=id<2;
        for(int p=0;p<3;++p){
            bool latch=p==2;
            double x=front?(latch?1.19:2.26):(latch?.35:1.079);
            double z=latch?.666:p==0?.744:.436;
            V at{x,.814*side,z};
            if(front&&!latch)at=body::side(mix(body::aperture[2*p],body::aperture[2*p+1],.5),side);
            if(!front&&!latch)at=body::side(mix(body::aperture[4+2*p],body::aperture[4+2*p+1],.5),side);
            int i=nearest(D::DoorEnd,at,id),j=nearest(front?(latch?D::BPost:D::APost):(latch?D::CPost:D::BPost),at);
            size_t index=links.size();
            join(i,j,J::Mount,true);
            if(index==links.size()||doorOf(patch[i].zone,patch[i].at)!=id)
                throw std::runtime_error("Door anchorage mismatch");
            closures[id][p]=int(index);
            auto& m=links.back();
            m.kind=latch?J::Latch:J::Hinge;
            m.k=latch?1.83e6:2.62e6;m.bend=m.k;
            m.tension=latch?14600.:18200.;m.compression=m.tension*1.52;
            m.breakPoint=latch?.048:.061;m.rate=.032;
        }
    }
    for(int s:{1,-1}){
        auto point=[&](Zone z,double x,double y,double h){return nearest(z,V{x,s*y,h});};
        auto fix=[&](Fitting part,int lug,int i,int j,double travel,double load){
            auto& fixture=assemblies[mountIndex(part,int(s<0))];
            fixture.pickup[lug]=i;
            join(i,j,J::Seam);
            auto member=std::find_if(links.begin(),links.end(),[&](const auto& m){
                return m.a==min(i,j)&&m.b==max(i,j);
            });
            if(member==links.end()||member->kind==J::Retainer)throw std::runtime_error("Invalid fastener");
            auto& m=*member;
            fixture.link[lug]=int(member-links.begin());
            m.kind=J::Retainer;m.tension=load;m.compression=load*1.52;
            m.k=load/(.27*travel);m.bend=m.k*.61;m.breakPoint=travel;m.rate=.023;
        };
        auto head=[&](double x,double y,double z){return point(D::Lamp,x,y,z);};
        auto tail=[&](double x,double y,double z){return point(D::TailLamp,x,y,z);};
        auto front=[&](double x,double y,double z){return point(D::Nose,x,y,z);};
        auto rear=[&](double x,double y,double z){return point(D::Apron,x,y,z);};
        auto part=Fitting::Headlamp;
        fix(part,0,head(3.54,.522,.667),point(D::UpperRail,3.28,.555,.646),.039,1370.);
        fix(part,1,head(3.433,.75,.643),front(3.49,.75,.496),.025,810.);
        fix(part,2,head(3.268,.831,.687),point(D::Wing,3.132,.802,.726),.028,1070.);
        part=Fitting::RearLight;
        // All three fasteners are on the liftable lid. The outer
        // reflector belongs to the quarter, across a free shut line.
        fix(part,0,tail(-.839,.450,.872),point(D::Lid,-.854,.300,.95),.022,770.);
        fix(part,1,tail(-.751,.675,.794),point(D::Lid,-.76,.675,.716),.034,930.);
        fix(part,2,tail(-.710,.712,.924),point(D::Lid,-.689,.675,.95),.026,1060.);
        part=Fitting::Fascia;
        fix(part,0,front(3.682,.372,.42),point(D::Reinforcement,3.48,.390,.438),.061,1380.);
        fix(part,1,front(3.53,.677,.569),head(3.491,.675,.643),.022,540.);
        fix(part,2,front(3.278,.886,.452),point(D::Wing,3.264,.875,.574),.027,510.);
        part=Fitting::RearCover;
        fix(part,0,rear(-.934,.383,.481),point(D::RearBeam,-.724,.39,.491),.056,1120.);
        fix(part,1,rear(-.735,.735,.573),point(D::Quarter,-.634,.843,.634),.03,610.);
        fix(part,2,rear(-.466,.872,.406),point(D::Quarter,-.461,.87,.591),.024,620.);
    }
    for(auto& assembly:assemblies)for(int j=0;j<3;j++)
        assembly.chord[j]=norm(patch[assembly.pickup[j]].at-patch[assembly.pickup[(j+1)%3]].at);
    // Load through layers which meet only after a gap closes. A captured
    // backing lies on the same axial load path as its supported patch.
    // The compressed thickness includes folded sheet and the remaining
    // depth of the folded rail, cooling module or bumper absorber.
    auto support=[&](int i,int j,V axis,double gap,double k,double reach){
        const auto& a=patch[i];const auto& b=patch[j];
        double mass=a.mass*b.mass/(a.mass+b.mass);
        // A folded skin compacts and then slips out of the stack. The
        // backing width and the effective masses set the pressure footprint
        // and the elastic unloading range. These are estimated limits.
        double depth=min(.066,53.*sqrt(mass/k));
        if(axis.x>.5){
            // Effective compression directions at initial engagement.
            // Project the free clearance and tangent onto that same
            // direction to preserve the installed axial stiffness.
            double slope=0.;
            if(a.zone==D::Nose&&b.zone==D::LockCarrier){
                slope=0.0578428;
            }else if(a.zone==D::Nose){
                double height=abs(a.at.z-b.at.z);
                if(height>.131)return;
                double flange=1.-smooth(.095,.167,height);
                double bearing=std::exp(-sq((abs(a.at.y)-.469)/.132));
                k*=mix(.28,1.,flange)*mix(0.023228,1.26045,bearing);
                k*=a.at.z<.46?0.444897:a.at.z>.54?1.66335:1.;
                gap+=.0175*(1.-bearing);
                reach=.131;
                // The contact resultant follows the forward sweep of the
                // cover and the curvature above and below the beam.
                slope=-0.137987+0.0654906*clamp((a.at.z-.484)/.087,-1.,1.);
            }else if(a.zone==D::LockCarrier)slope=-0.178258;
            else if(a.zone==D::Reinforcement)slope=-0.245755;
            else if(a.zone==D::CrashBox)slope=0.0478578;
            else if(a.zone==D::LowerBeam){
                if(b.zone==D::Cooling)k*=.252;
                slope=0.189231;
            }
            axis=unit(X+Z*slope);
            gap*=axis.x;
            k/=sq(axis.x);
            if(a.zone!=D::Nose)gap=clamp(gap,.002,max(.002,dot(axis,a.center-b.center)));
        }
        supports.push_back({i,j,axis,gap,k,.53*sqrt(k*mass),reach,depth,axis.x>.5?mass:0.});
        if((a.zone==D::Nose&&b.zone==D::Reinforcement)||(a.zone==D::Apron&&b.zone==D::RearBeam)){
            // Integrate the strip over the portion of the pressure
            // patch facing the bumper. The rear infill is a proxy for
            // compliance of the cover, its spacers and attachments.
            bool front=a.zone==D::Nose;
            double width=.078;
            double height=front?.067:.072;
            double z=a.at.z-b.at.z;
            double overlap=min(height,z+.0365)-max(-height,z-.0365);
            if(overlap>0&&gap>.009&&abs(a.at.y)<.694){
                double clearance=front?.005:.009;
                double thickness=clamp((gap-clearance)/.714,.036,.145);
                foam.push_back({i,j,axis,clearance,thickness,width*overlap*(front?.82:.61)});
            }
        }
    };
    auto back=[&](Zone from,Zone to,V axis,double reach,double depth,double folded,double k){
        for(int i=0;i<int(patch.size());++i){
            auto& g=patch[i];
            if(g.zone!=from)continue;
            if(axis.y*g.center.y<0.)continue;
            int best=-1;
            double cost=1e9,gap=0;
            for(int j=outer;j<int(patch.size());++j){
                auto& b=patch[j];
                if(b.zone!=to)continue;
                V line=g.center-b.center;
                double length=dot(axis,line);
                if(length<.012||length>depth)continue;
                double d=norm2(reject(line,axis));
                if(d>sq(reach)||d+.23*sq(length)>=cost)continue;
                cost=d+.23*sq(length);best=j;
                gap=max(.002,length-min(folded,.96*length));
            }
            if(best>=0)support(i,best,axis,gap,k,reach);
        }
    };
    back(D::Nose,D::Reinforcement,X,.146,.258,0.113797,439161);
    back(D::Nose,D::LockCarrier,X,.092,.225,0.0462727,572658);
    back(D::LockCarrier,D::Cooling,X,.116,.301,0.030454,64784.8);
    // The intake gap leaves the lower beam exposed when the lip folds.
    back(D::LowerBeam,D::LowerBox,X,.137,.201,0.0247458,1.37751e+06);
    back(D::LowerBeam,D::Cooling,X,.145,.288,.085,.61e6);
    back(D::LowerBox,D::LowerBox,X,.112,.129,.026,1.38e6);
    back(D::LowerBox,D::Cradle,X,.147,.168,.0095,1.56e6);
    back(D::Reinforcement,D::CrashBox,X,.181,.256,0.079035,1.30982e+06);
    back(D::Reinforcement,D::Cooling,X,.133,.323,0.029365,1.20197e+06);
    back(D::CrashBox,D::CrashBox,X,.121,.159,.0156,1.85e6);
    back(D::CrashBox,D::FrontRail,X,.141,.161,0.023646,1.68011e+06);
    back(D::FrontRail,D::FrontRail,X,.123,.155,.017,2.1e6);
    back(D::UpperRail,D::UpperRail,X,.122,.157,.0129,1.17e6);
    back(D::Cooling,D::FrontDrive,X,.178,.317,.096,.88e6);
    back(D::Apron,D::RearBeam,-X,.137,.28,.112,.51e6);
    back(D::RearBeam,D::RearRail,-X,.20,.267,.056,1.51e6);
    back(D::RearRail,D::RearRail,-X,.122,.153,.037,1.78e6);
    back(D::RearBeam,D::EndPanel,-X,.105,.208,.053,.91e6);
    back(D::EndPanel,D::EndPanel,-X,.124,.146,.018,.76e6);
    back(D::TrunkFloor,D::TrunkFloor,-X,.086,.165,.024,.72e6);
    for(V out:{Y,-Y}){
        // Door skins fold onto their waist and intrusion beams. Below
        // the aperture the rocker walls can press the enclosure in turn.
        for(auto door:{D::FrontDoor,D::BackDoor}){
            back(door,D::DoorBar,out,.114,.139,.009,.17592e6);
            back(door,D::BeltRail,out,.081,.099,.0048,.066498e6);
            back(door,D::Sill,out,.083,.167,.008,.36857e6);
            back(door,D::RockerLip,out,.081,.168,.012,.46029e6);
            back(door,D::DoorInner,out,.088,.173,.0058122,.21939e6);
        }
        back(D::DoorBar,D::DoorInner,out,.093,.122,.014233,.63999e6);
        back(D::RockerLip,D::InnerSill,out,.102,.127,.016,.82e6);
        back(D::DoorEnd,D::BPost,out,.101,.111,.008,.66e6);
        back(D::DoorEnd,D::APost,out,.115,.111,.008,.66e6);
        back(D::DoorEnd,D::CPost,out,.118,.111,.008,.66e6);
        back(D::SillCover,D::Sill,out,.109,.115,.0188,.19887e6);
        back(D::Sill,D::InnerSill,out,.128,.145,.033937,.5255e6);
        back(D::LowerRocker,D::Enclosure,out,.112,.129,.034436,1.2782e6);
        back(D::InnerSill,D::Enclosure,out,.124,.119,.024775,1.253e6);
        back(D::InnerSill,D::FloorBeam,out,.09,.121,.0084882,1.112e6);
        back(D::Cant,D::RoofRail,out,.117,.123,.027,.75e6);
        back(D::Glass,D::RoofRail,out,.077,.101,.017,.32e6);
    }
    // A sliding stack needs new partners as it folds around a casting.
    // Keep these sets disjoint from bonded and axial backing pairs.
    auto contact=[&](auto first,auto second,double stiffness,double hardening,double friction){
        LayerContact h{{},{},stiffness,hardening,friction};
        for(size_t i=0;i<patch.size();i++){
            auto& g=patch[i];
            if(first(g.zone,g.at))h.first.push_back(uint16_t(i));
            if(second(g.zone,g.at))h.second.push_back(uint16_t(i));
        }
        interfaces.push_back(std::move(h));
    };
    auto drive=[](D z,V at){return z==D::RearDrive||(z==D::Cradle&&at.x<.4);};
    auto cabin=[](D z,V at){return z==D::RearBrace||((z==D::FloorBeam||z==D::Enclosure)&&at.x<.7);};
    auto tail=[](D z,V){return z==D::RearBeam||z==D::TrunkFloor||z==D::EndPanel;};
    auto closure=[](D z,V at){return z==D::Apron||z==D::Lid||z==D::TailLamp||(z==D::Tray&&at.x<0);};
    contact(tail,drive,1.15e6,3.8e6,.246);
    contact(closure,drive,.48e6,1.74e6,.189);
    contact(closure,[](D z,V){return z==D::RearShelf||z==D::RearBrace;},.37e6,1.08e6,.154);
    contact(drive,cabin,1.85e6,4.6e6,.237);
    contact(tail,cabin,1.36e6,3.1e6,.218);
    auto motor=[](D z,V){return z==D::FrontDrive;};
    auto front=[](D z,V){return z==D::Reinforcement||z==D::LowerBeam||z==D::CrashBox||z==D::LowerBox;};
    auto toe=[](D z,V){return z==D::ToeBoard||z==D::WheelHouse||z==D::DashBar;};
    contact(motor,[](D z,V p){return z==D::Cradle&&p.x>2.;},1.06e6,3.28e6,.244);
    contact([](D z,V){return z==D::RearDrive;},[](D z,V p){return z==D::Cradle&&p.x<.4;},1.08e6,3.36e6,.245);
    contact(front,motor,1.19e6,3.85e6,.241);
    contact(motor,toe,1.31e6,3.43e6,.242);
    contact(front,toe,1.16e6,3.39e6,.268);
    contact([](D z,V){return z==D::Nose||z==D::Hood;},motor,.43e6,1.57e6,.189);
    contact([](D z,V){return z==D::LockCarrier;},motor,.74e6,1.91e6,.187);
    contact([](D z,V){return z==D::Hood;},[](D z,V){
        return z==D::UpperRail||z==D::LockCarrier||z==D::Tower||z==D::Bow;
    },.31e6,1.02e6,.173);
    if(outer>skinLimit||patch.size()>pointLimit||links.size()>memberLimit||supports.size()>supportLimit||foam.size()>foamLimit)
        throw std::runtime_error("Impact structure exceeds state capacity");
    adjacency.resize(patch.size());
    shape.reserve(patch.size());
    for(auto& p:patch){
        // A diagonal fold in the front floor carries the hinge post and
        // the toe pan with it. Dampen participation near the seats, the
        // transmission tunnel and the top of the windscreen. The local
        // material still folds, shears and breaks about this moving support.
        auto z=p.zone;V a=p.at;
        if(z==D::APost||z==D::WheelHouse||z==D::ToeBoard||z==D::DashBar||
           z==D::RockerLip||z==D::Sill||z==D::LowerRocker||z==D::InnerSill||z==D::FloorBeam){
            double across=smooth(.01,.25,abs(a.y));
            double span=smooth(1.58,2.29,a.x)*(1.-smooth(2.46,2.82,a.x));
            double u=(.52+.48*smooth(.165,.395,a.z))*(1.-smooth(.45,1.10,a.z))*span*across;
            // Pressed sheet runs into the outer cowl, the centre span
            // follows the fold. A taller lever carries the post above it.
            if(z==D::ToeBoard||z==D::DashBar)u*=1.-.38*smooth(.302,.697,abs(a.y));
            if(z==D::FloorBeam)u*=.75;
            if(z==D::APost)u*=1.58;
            if(u>.001){
                p.web=V{-1.,-.28*sign(a.y),.08}*u;
                p.root=int(a.y<0);
                webbing[p.root].push_back(int(&p-patch.data()));
            }
        }
        shape.push_back(basis(p.center));
        for(int i=0;i<nFlex;i++)envelope[i]=max(envelope[i],norm(shape.back().u[i]));
    }
    for(size_t i=0;i<links.size();i++){
        auto& b=links[i];adjacency[b.a].push_back(int(i));adjacency[b.b].push_back(int(i));
        auto u=patch[b.a].zone,v=patch[b.b].zone;
        if(u==D::ToeBoard&&v==D::ToeBoard){
            // Ribs spanning adjacent stations resist bending more strongly
            // than extension. They can still hinge and fail in overload.
            b.bend*=2.;b.k*=sqrt(2.);b.tension*=sqrt(2.);b.compression*=sqrt(2.);
        }
        if((u==D::RoofRail&&v==D::RoofGlass)||(u==D::RoofGlass&&v==D::RoofRail))
            roofBonds.push_back(int(i));
    }
    assemblePanels(*this);
}
const FrameDef& frameDef(){static const FrameDef chassis;return chassis;}
}
