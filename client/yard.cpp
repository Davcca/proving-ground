#include "pavement.hpp"
#include "course.hpp"
namespace pg::art {
using namespace paving;
using namespace course;
namespace {
constexpr Paint icePaint{0x22536a,Marking},ochre{0xe79826,Trackside},whiteTrack{0xe4e4dc,Trackside};
void yardBox(Mesh& m,const Object& o){
    constexpr RGB shades[]={0x8e3f2a,0x30706e,0x255071,0x1d4858,0xb65e26};
    Paint panel{shades[o.id%std::size(shades)],Trackside};
    Paint trim{tint(panel.rgb,.72),Trackside};
    auto h=o.half;
    m.box({},h*2.-V{.07,.083,.05},panel);
    for(int s:{-1,1}){
        for(int z:{-1,1}){
            m.box({0,s*(h.y-.053),z*(h.z-.063)},{h.x*2.,.105,.125},trim);
            m.box({s*(h.x-.074),0,z*(h.z-.063)},{.148,h.y*2.,.125},trim);
            m.box({s*(h.x-.073),z*(h.y-.075),0},{.146,.15,h.z*2.},trim);
        }
        // Ribbed steel flanks and two locking bars on each door.
        for(int k=-20;k<=20;k++)m.box({k*.283,s*(h.y-.042),0},{.126,.065,2*h.z-.24},panel);
        V end=X*((h.x-.023)*s);
        m.box(end,{.035,.035,2.38},deep);
        for(double y:{-.86,-.27,.27,.86}){
            for(double z:{-.93,-.62,.62,.93})m.box(end+V{0,y,z},{.055,.084,.093},zinc);
            V q=end+Y*y;
            m.cylinder(q-Z*1.14,q+Z*1.14,.024,zinc,6);
            m.box(q-Z*.43,{.06,.29,.037},zinc);
        }
        for(int j:{-1,1})for(int z:{-1,1}){
            V q={s*h.x,j*(h.y-.14),z*(h.z-.23)};
            m.box(q,{.014,.098,.25},ochre);
        }
    }
}
void equipment(Mesh& m,const Object& o,const bundles::Stack* pile=nullptr){
    auto h=o.half;
    auto save=m.pose;m.pose={o.center,rz(o.yaw)};
    if(o.kind==Solid::Container)yardBox(m,o);
    else if(o.kind==Solid::Bundle){
        // Retaining post, used tires and two visible securing straps.
        m.cylinder(-Z*h.z,Z*h.z,.14,zinc,12);
        for(int i=-2;i<=2;++i){
            V move=pile?pile->belts[2+i].at:V{};
            V p=Z*bundles::z(2+i)+move;
            auto start=m.vertices.size();
            // Two recessed grooves and a fresh outer edge on the used
            // tires. The bore, shoulder and tread all follow this tier.
            Paint used{tint(0x393c40,1.+.067*i),Rubber};
            m.profile(p,Z,{{-.091,.31},{-.121,.432},{-.12,.49},{-.107,.545},
                {-.078,.565},{-.053,.57},{-.042,.569},{-.039,.557},
                {-.029,.557},{-.025,.57},{.025,.57},{.029,.557},{.039,.557},
                {.042,.569},{.053,.57},{.078,.565},{.107,.545},
                {.12,.49},{.121,.432},{.091,.31},{-.091,.31}},used,32);
            if(norm2(move)>sq(.157)){
                // Squeeze the bore against the post rather than letting
                // the shaft emerge through a displaced inner sidewall.
                for(size_t j=start;j<m.vertices.size();j++){
                    V world=m.vertices[j].p,local=world-o.center;
                    V d=unit((local-p).flat());
                    double r=dot(d,local-move);
                    if(r>.49)continue;
                    double projection=-dot(move,d);
                    double inside=sq(.157)-norm2(move)+sq(projection);
                    if(inside>0.){
                        double low=projection+sqrt(inside);
                        double t=sat((.545-r)/(.545-.31));
                        m.vertices[j].p=world+d*(max(0.,low-.31)*t);
                    }
                }
            }
            // Shallow, staggered cuts across the two shoulders.
            for(int j=0;j<32;j++)for(int s:{1,-1}){
                V along=heading((j+.5*s+.24*i)*(2.*pi/32.));
                V side=left(along)*.008;
                V a=p+along*.571+Z*(s*.042),b=p+along*.565+Z*(s*.083)+side*(s*3.);
                m.face(a-side,a+side,b+side,b-side,{0x13181a,Matte},along);
            }
        }
        if(!pile)for(int j:{-1,1}){
            m.box({0,.566*j,0},{.071,.012,1.26},ochre);
            m.box({.566*j,0,0},{.012,.071,1.26},ochre);
        }else for(auto side:{X,Y,-X,-Y}){
            auto& at=pile->belts;
            V from=side*.566+at.front().at-Z*.63;
            auto strap=[&](V end){
                V along=unit(end-from),across=unit(cross(side,along));
                m.box((from+end)*.5,{.071,.012,norm(end-from)+.002},ochre,
                      {across,cross(along,across),along});
                from=end;
            };
            for(int i=0;i<bundles::layers;i++){
                V mid=side*.566+at[i].at+Z*bundles::z(i);
                strap(mid-Z*.077);
                strap(mid+Z*.077);
            }
            strap(side*.566+at.back().at+Z*.63);
        }
        V top=Z*.628+(pile?pile->belts.back().at:V{});
        for(int j=0;j<2;++j)m.box(top,{1.14,.074,.009},ochre,rz(j*pi*.5));
    }else if(o.kind==Solid::Bollard){
        m.cylinder(-Z*h.z,Z*h.z,h.x,ochre,18);
        for(int j:{-1,1}){
            V q=Z*(h.z-.44+.19*j);
            m.cylinder(q,q+Z*.16,h.x+.002,deep,18);
        }
        m.cylinder(Z*(h.z-.043),Z*h.z,h.x+.002,whiteTrack,18);
        m.cylinder(-Z*h.z,-Z*(h.z-.05),h.x+.064,zinc,12);
    }else{
        m.precast({},h*2.,0xa6a7a3);
        m.box(Z*(h.z-.091),{h.x*2.+.012,h.y*2.+.012,.182},whiteTrack);
        m.box(Z*(-h.z+.137),{h.x*2.+.012,h.y*2.+.012,.274},deep);
        for(int i=0;i<2;++i){
            double x=i?h.y:h.x,y=i?h.x:h.y;
            if(y<x)continue;
            M turn=rz(i*pi*.5);
            for(int s:{1,-1})for(double edge=.18;edge<2*y;edge+=1.48){
                V c={s*(x+.008),edge-y,.042};
                m.box(turn*c,{.013,.32,2.*h.z-.26},(int(edge/1.48)%2)?whiteTrack:orange,turn*rx(.24));
            }
        }
    }
    m.pose=save;
}
void brackets(Mesh& m,V p,double width,Paint paint){
    for(int s:{-1,1}){
        V q=p+Y*(s*width*.5);
        ribbon(m,q,q-Y*(s*.76),.2,paint,.22,.025);
        ribbon(m,q,q+X*1.46,.17,paint,.23,.025);
    }
}
void chevrons(Mesh& m,V a,V b,Paint paint){
    for(int s:{1,-1}){
        V dir=unit(b-a),perp=left(dir);
        for(double t=0;t<gap(a,b);t+=2.8){
            V q=a+dir*t;
            ribbon(m,q,q+dir*.86+perp*(.73*s),.125,paint,.4,.023);
        }
    }
}
void quarryMarkings(World& w){
    auto& m=w.mesh;
    // The undulating side walls use the same height field as the tread.
    for(const auto& lane:climbs){
        auto y=lane.y();
        auto ink=lane.surface==Surface::Snow||lane.surface==Surface::Ice?icePaint:chalk;
        for(int s:{1,-1}){
            double edge=y+s*5.31;
            ribbon(m,{748,edge},{954,edge},.139,ink,.50,.024);
            for(double x=790;x<=934;x+=10.)
                ribbon(m,{x,edge},{x,edge-s*1.24},.147,ink,.5,.031);
        }
        for(double x:{757.,782.,818.,884.,934.})arrow(m,{x,y},X,ink,.87);
        brackets(m,{751,y},5,ink);
        for(double line:{790.,860.,932.})ribbon(m,{line,y-4.3},{line,y+4.3},.23,amber,.51,.025);
    }
    w.end({850,280,8},150,1);
    for(const auto& lane:rough){
        double y=lane.y();
        brackets(m,{751,y},4,amber);arrow(m,{761,y},X,chalk,.8);
        for(int s:{-1,1}){
            double edge=y+s*3.54;
            stripes(m,{748,edge},{771,edge},.13,chalk,5.,2.8);
            stripes(m,{920,edge},{956,edge},.13,chalk,5.,2.8);
        }
        brackets(m,{919,y},6,mint);
        for(auto x:{775.,917.})ribbon(m,{x,y-3.},{x,y+3.},.22,x<900?amber:mint);
    }
    for(int i=0;i<4;i++){
        double x=775.+i*36.;
        for(int s:{1,-1}){
            V a{x,181+2.86*s};
            ribbon(m,a,a+X*26.,.16,amber);
            for(int n=0;n<=i;n++)ribbon(m,a+X*n,a+X*n+Y*(.93*s),.24,chalk);
        }
    }
    w.end({850,188},139,1);
    circle(m,bowl+Z*.017,bowlLine,.155,icePaint,true);
    circle(m,bowl+Z*.017,bowlLine+5.4,.15,icePaint);
    circle(m,bowl+Z*.017,24.8,.134,icePaint);
    for(int k=0;k<8;k++){
        V r=heading((k+.5)*pi*.25);
        arrow(m,bowl+r*bowlLine,-left(r),icePaint,.84);
    }
    ribbon(m,{788,119},{788,129},.25,icePaint);
    arrow(m,{852,111},X,chalk,.84);arrow(m,{961,80},-X,mint,.87);
    for(int s:{-1,1}){
        stripes(m,{850,80+5.75*s},{966,80+5.75*s},.116,amber,5.,2.5);
        ribbon(m,{859,111+4.6*s},{965,111+4.6*s},.112,chalk,.28,.026);
    }
    for(int j:{-1,1}){
        double x=j>0?967.:863.;
        for(int i=0;i<=8;i++){
            V turn=heading(j*(pi*.5-i*pi/8.));
            if(j<0)turn.x=-turn.x;
            arrow(m,V{x,95.5}+turn*15.5,-left(turn),chalk,.55);
        }
    }
    w.end({853,94},145,1);
}

void mainMarkings(World& w){
    auto& m=w.mesh;
    ribbon(m,{135,461.6},{135,468.4},.2,chalk);
    ribbon(m,{138,488.6},{138,495.4},.2,chalk);
    for(int s:{1,-1}){
        V last{135,465+2.55*s};
        for(auto g:evasive){
            V p=g.center()+Y*(s*(g.width*.5+.35));
            ribbon(m,last,p,.15,chalk);last=p;
        }
        ribbon(m,last,{365,465+2.94*s},.15,chalk);
        ribbon(m,{145,492+s*4.44},{417,492+s*4.44},.13,mint);
    }
    for(int i=0;i<12;i++){
        V q{180.+18*i,492.+(i%2?2.45:-2.45)};
        arrow(m,q,X,mint,.61);
    }
    arrow(m,{187,465},X,amber);
    brackets(m,{282,465},4.41,amber);
    w.end({272,481},154,1);
    for(auto& j:jumps){
        for(int s:{1,-1}){
            double y=j.y+s*4.12;
            ribbon(m,{612,y},{j.takeoff()-.11,y},.18,chalk,.29,.031);
            ribbon(m,{j.landing()+.11,y},{894,y},.18,chalk,.29,.031);
            for(double d=0.;d<70.;d+=5.){
                double x=j.takeoff()+d;
                if(abs(x-j.landing())<1.||d<1.6)continue;
                ribbon(m,{x,y},{x,y+s*(int(d)%10==0?1.41:.76)},.19,mint,.24,.046);
            }
        }
        for(double x:{633.,661.,687.})arrow(m,{x,j.y},X,amber,1.28);
        chevrons(m,{706,j.y},{726,j.y},mint);
        ribbon(m,{j.takeoff()-.24,j.y-4.1},{j.takeoff()-.24,j.y+4.1},.33,amber,.5,.031);
        ribbon(m,{j.landing()+.29,j.y-4.1},{j.landing()+.29,j.y+4.1},.24,mint,.5,.031);
        brackets(m,{874,j.y},6,mint);
    }
    w.end({750,903},179,1);
    auto line=spline({bends[0],bends[1],bends[2],bends[3],bends[4],bends[5],bends[6]},34);
    for(int s:{-1,1}){
        for(size_t i=1;i<line.size();++i){
            V d=Y*(5.68*s);
            ribbon(m,line[i-1]+d,line[i]+d,.19,chalk,.35,.021);
        }
    }
    for(V p:bends)arrow(m,p,X,amber,.96);
    w.end({1065,904},157,1);
    arrow(m,{1604,170},X,chalk);arrow(m,{1604,265},X,chalk);
    V last{1608,170};
    for(auto g:docks){
        stripes(m,last,g.center(),.176,amber,4.,1.95);
        brackets(m,g.center(),g.width-.4,mint);last=g.center();
    }
    for(auto g:clearance){
        brackets(m,g.center(),g.width-.13,mint);
        for(int s:{1,-1})ribbon(m,{g.x-11,g.y+s*(g.width*.5+.7)},{g.x,g.y+s*g.width*.5},.119,chalk);
    }
    stripes(m,{1606,265},{1874,265},.091,amber,7.,2.8);
    for(int j=0;j<5;++j){
        double x=1684+j*16.;
        Paint color=j==2?mint:chalk;
        for(int s:{-1,1})ribbon(m,{x+s*1.72,284},{x+s*1.72,294.86},.156,color);
        ribbon(m,{x-1.72,284},{x+1.72,284},.156,color);
        if(j==2)arrow(m,{x,290},Y,mint,.81);
    }
    arrow(m,{1793,302},-X,mint,1.16);
    w.end({1735,236},203,1);
}
}
void stackMesh(Mesh& m,const Object& o,const bundles::Stack& stack){equipment(m,o,&stack);}
void testAreas(World& w){
    for(auto id:site().equipment){
        auto& o=site().objects.at(id);
        equipment(w.mesh,o);
        w.end(o.center,norm(o.half)+.5,o.bundle>=0?tireStackGroup+o.bundle:3);
    }
    mainMarkings(w);
    quarryMarkings(w);
    apronLines(w);
    loopTrack(w);
    worksTrack(w);
}
} // namespace pg::art
