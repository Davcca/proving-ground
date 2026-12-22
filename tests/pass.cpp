#include "game.hpp"
#include "valley.hpp"
#include "directions.hpp"
#include "weather.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void survey(std::ostream& out){
    auto& l=alpine::pass();const auto& map=site();
    require(map.surface(1035.,1168.)==Surface::Dry,"North pits were covered by the approach");
    double curvature=0.,slope=0.,dip=0.,loss=0.,bank=0.,ds=0.,dd=0.,dz=0.,clearance=1.e6;
    size_t probes=0;
    for(double s=0.;s<l.length()-.5;s+=.5){
        auto a=l.at(s),b=l.at(s+.5);
        auto u=l.read(a.at,a.dir),d=l.read(a.at,-a.dir);
        require(!u.down&&d.down&&abs(u.grade+d.grade)<1.e-10,"Inconsistent road reading");
        curvature=max(curvature,abs(a.curve));
        slope=max(slope,u.grade);dip=min(dip,u.grade);bank=max(bank,abs(a.bank));
        clearance=min(clearance,directions::clearance(a.at.flat()));
        loss+=max(0.,a.at.z-b.at.z);
        for(double dist=-4.;dist<=4.;dist+=.5){
            auto p=a.at+left(a.dir)*dist;
            auto fix=l.locate(p);
            ds=max(ds,abs(fix.s-s));dd=max(dd,abs(fix.d-dist));
            if(dist==0.)dz=max(dz,abs(map.height(p.x,p.y)-a.at.z));
            if(map.surface(p.x,p.y)!=Surface::Dry){
                std::cerr<<"s "<<s<<" d "<<dist<<" at "<<p.x<<" "<<p.y<<"\n";
                throw std::runtime_error("Missing road");
            }
            probes++;
        }
    }
    int hairpins=0;
    for(auto& b:l.turns()){
        auto a=l.at(b.first-1.),c=l.at(b.last+1.);
        auto up=l.read(a.at,a.dir),down=l.read(c.at,-c.dir);
        require(up.turn*down.turn<0.&&abs(up.turn+down.turn)<.00001,"Wrong turn in descent");
        require(abs(up.next-1.)<.08&&abs(down.next-1.)<.08,"Bend entry drift");
        hairpins+=up.hairpin();
    }
    double length=l.topLine()-alpine::lowLine;
    double rise=l.at(l.topLine()).at.z-l.at(alpine::lowLine).at.z;
    out<<"# North Pass\n\n"
       <<length<<" m between the painted lines in plan, "<<rise<<" m of net climb. "
       <<"The full access road is "<<l.length()<<" m long and rises "<<l.rise()<<" m above the site. "
       <<l.turns().size()<<" bend calls including "<<hairpins<<" hairpins, tested both ways. "
       <<"Minimum radius "<<1./curvature<<" m. Grade "<<100.*dip<<"% to "<<100.*slope<<"% including "<<loss<<" m of descent on the climb. "
       <<"Maximum bank "<<100.*bank<<"%. Minimum navigation clearance "<<clearance<<" m.\n\n"
       <<probes<<" cross section samples. Maximum forward projection error "<<ds*1000.<<" mm, "
       <<"lateral error "<<dd*1000.<<" mm. Center profile deviation "<<dz*1000.<<" mm.\n\n";
    out.flush();
    require(hairpins>=6&&l.turns().size()>=20&&length>8500.&&rise>500.&&loss>20.,"Lost a climb or switchback");
    require(curvature<.04&&slope<.14&&bank<=.065&&clearance>4.5,"Obstruction or excessive curvature");
    require(ds<.06&&dd<.01&&dz<.005,"Road profile or projection error");
}
void materials(std::ostream& out){
    auto& l=alpine::pass();auto& map=site();
    int mids=0;
    std::array<int,int(Surface::Count)> types{};
    for(double s=61.;s<l.length()-1.;s+=1.){
        auto p=l.at(s);double w=l.halfWidth(s);
        for(double dir:{-1.,1.}){
            auto at=[&](double d){
                auto q=p.at+left(p.dir)*(d*dir);
                return map.surface(q.x,q.y);
            };
            auto tip=p.at+left(p.dir)*((w+1.96)*dir);
            bool branch=dir>0.&&abs(tip.y-1246.)<=4.65;
            require(at(w-.04)==Surface::Dry&&at(w+.04)==Surface::Gravel&&
                    at(w+1.85)==Surface::Gravel&&(at(w+1.96)==Surface::Gravel)==branch&&
                    postSite().surface(tip.x,tip.y)!=Surface::Gravel,"Pavement width or gravel junction");
            types[int(at(w+3.))]++;types[int(at(w+9.))]++;
        }
        // Run the tire material lookup at the surveyed center under all
        // five weather conditions. The weather model decides drainage.
        Road r;
        for(int i=0;i<int(Weather::Count);++i){
            r.weather=Weather(i);
            auto center=surfaceAt(r,p.at);
            switch(r.weather){
                case Weather::Clear:require(center==Surface::Dry,"Clear");break;
                case Weather::Rain:require(center==Surface::Wet,"Rain");break;
                case Weather::Downpour:require(center==Surface::Water||center==Surface::Wet,"Storm");break;
                case Weather::Snow:require(center==Surface::Snow,"Snow");break;
                case Weather::Frost:require(center==Surface::Ice,"Ice");break;
                default:break;
            }
            mids++;
        }
    }
    out<<mids<<" center surface probes in five weather presets. Beyond the gravel, "
       <<types[int(Surface::Grass)]<<" grass, "<<types[int(Surface::Rock)]<<" bedrock and "
       <<types[int(Surface::Snow)]<<" snow checks in clear weather.\n\n";
    for(auto t:{Surface::Grass,Surface::Rock,Surface::Snow})require(types[int(t)]>3000,"Missing hillside material");
}
struct Strike {
    const char* label;
    Solid kind;
    double near,d,advance;
};
void reflectors(std::ostream& out,const fs::path& dir){
    out<<"## Verge posts\n\nA 1.86 kg marker has a weighted socket and a light shaft. A free collision uses a finite-mass impulse. "
       <<"The upright can spin, fall across a wheel and slide into a parapet. Test each side, then repeat above the snowline.\n\n"
       <<"| Road m | Side | Entry km/h | Speed after 0.6 s | Peak marker speed | Peak rad/s | Damage % | Replay |\n"
       <<"|---:|:---|---:|---:|---:|---:|---:|:---:|\n";
    auto& l=alpine::pass();const auto& map=site();
    auto car=std::make_unique<Car>();auto& c=*car;
    for(double s:{148.,8210.})for(int side:{-1,1}){
        auto it=std::min_element(map.posts.begin(),map.posts.end(),[&](const auto& a,const auto& b){
            auto cost=[&](V p){auto h=l.locate(p);return abs(h.s-s)+(h.d*side<0.?1.e4:0.);};
            return cost(a.foot)<cost(b.foot);
        });
        require(it!=map.posts.end(),"No plastic posts");
        int idx=int(it-map.posts.begin());
        auto fix=l.locate(it->foot);
        V ray=left(l.at(fix.s).dir)*side;
        c.place(it->foot.flat()-ray*6.35-left(ray)*.61,angle(ray),50./3.6);
        auto drive=std::make_unique<Recording>();
        auto mid=std::make_unique<Car>();
        drive->begin(c);
        double speed=0.,spin=0.;
        auto& m=c.state.posts;
        require(!m.count,"A marker failed to return on reset");
        for(int i=0;i<300;++i){
            if(i==180)*mid=c;
            if(i==180)require(m.live(idx),"No motion to capture");
            auto input=Controls{0.,0.,0.,0.,1,Controls::Coast};
            drive->record(c,input);
            speed=max(speed,norm(m.bodies[idx].velocity.value()));
            spin=max(spin,norm(m.bodies[idx].spin.value()));
        }
        auto end=c.hash();
        auto replay=std::make_unique<Recording>();
        auto path=dir/("marker-"+std::to_string(idx)+".pgr");
        bool ok=drive->save(path)&&replay->load(path)&&replay->verify()==-1;
        if(ok){
            replay->seek(c,119);
            for(int i=119;i<replay->size();++i)replay->play(c,i);
            ok=c.hash()==end;
        }
        if(ok){
            auto tail=std::make_unique<Recording>();
            tail->begin(*mid);
            for(int i=180;i<300;++i)tail->record(*mid,{0.,0.,0.,0.,1,Controls::Coast});
            auto part=dir/"flying-post.pgr";
            ok=mid->hash()==end&&tail->save(part)&&replay->load(part)&&replay->verify()==-1;
            if(ok){replay->seek(*mid,replay->size());ok=mid->hash()==end;}
        }
        out<<"| "<<fix.s<<" | "<<(side>0?"Left":"Right")<<" | 50 | "<<c.speed()*3.6<<" | "
           <<speed*3.6<<" | "<<spin<<" | "<<c.damage()*100.<<" | "<<(ok?"OK":"Failed")<<" |\n";
        out.flush();
        require(ok,"Post motion lost on replay");
        require(m.count==1&&m.displaced(idx)&&m.strikes&&m.valid(c.spec.road,true)&&c.healthy(),"Post motion state invalid");
        require(c.damage()<.001&&speed>5.&&spin>1.&&c.speed()>11.,"Post reacted like a rigid object");
        m.awake[0]|=3;
        require(!m.valid(c.spec.road,true),"Invalid post mask accepted");
    }
}
void impacts(std::ostream& out,const fs::path& dir){
    out<<"## Rigid scenery on the mountain\n\n"
       <<"A fresh car approaches each fixture at 50 km/h. Each run must load the actual target, deform the car, "
       <<"survive a save and reload, then give the same result after a seek inside the collision.\n\n"
       <<"| Target | Road m | Ground m | Object | Pitch | Body kN | Local motion mm | Damage % | Replay |\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|:---:|\n";
    auto& l=alpine::pass();const auto& map=site();
    auto car=std::make_unique<Car>();auto& c=*car;
    for(Strike shot:{
        Strike{"Timing post",Solid::Bollard,alpine::lowLine,-5.58,0.},
        {"Sloping parapet",Solid::Rail,643.,-5.8,0.},
        {"Exit, glancing",Solid::Rail,5615.,-5.8,1.3},
        {"Summit wall",Solid::Rail,l.length(),0.,0.},
        {"Tree trunk",Solid::Trunk,5500.,13.,0.},
        {"Turbine base",Solid::Tower,1111.,-33.,0.},
        {"Sign support",Solid::Girder,7592.,-8.,0.}
    }){
        double cost=1.e7;
        int idx=-1;
        for(auto& o:map.objects){
            if(o.kind!=shot.kind||o.center.y<1200.||(o.kind==Solid::Girder&&o.half.z<.51))continue;
            auto at=l.locate(o.center);
            double diff=abs(at.s-shot.near)+2.*abs(at.d-shot.d);
            if(diff<cost){idx=o.id;cost=diff;}
        }
        require(idx>=0,"Target absent");
        auto& o=map.objects.at(idx);
        auto fix=l.locate(o.center);
        auto p=l.at(fix.s);
        V aim=unit(o.center.flat()-p.at.flat()+p.dir*(shot.advance*fix.gap));
        if(shot.kind==Solid::Girder)aim=heading(o.yaw);
        V start=o.center.flat()-aim*(6.85+(o.kind==Solid::Tower?o.half.x:0.));
        c.place(start,angle(aim),50./3.6);
        auto drive=std::make_unique<Recording>();
        drive->begin(c);
        double force=0.;
        bool contact=false;
        for(int i=0;i<345;++i){
            drive->record(c,{0.,0.,0.,0.,1,Controls::Coast});
            auto& a=c.state.shell;
            int id=a.impactFrame.object;
            auto match=[&](int k){
                if(k==idx)return true;
                if(k<0||k>=int(map.objects.size()))return false;
                const auto& obj=map.objects.at(k);
                return obj.kind==o.kind&&gap(obj.center,o.center)<3.8;
            };
            contact|=match(a.lastObject)||match(id);
            force=max(force,a.contact);
            require(c.healthy(),"Invalid car on a mountain strike");
        }
        auto end=c.hash();auto path=dir / (std::to_string(idx)+".pgr");
        auto recording=std::make_unique<Recording>();
        bool ok=drive->save(path)&&recording->load(path)&&recording->verify()==-1;
        if(ok){
            recording->seek(c,153);
            for(int i=153;i<recording->size();++i)recording->play(c,i);
            ok=c.hash()==end;
        }
        double deform=c.state.shell.impactFrame.peakDisplacement;
        out<<"| "<<shot.label<<" | "<<fix.s<<" | "<<map.height(o.center.x,o.center.y)<<" | "<<idx<<" | "<<o.pitch/deg
           <<"° | "<<force*.001<<" | "<<deform*1000.<<" | "<<c.damage()*100.<<" | "<<(ok?"OK":"Failed")<<" |\n";
        out.flush();
        if(!contact)std::cerr<<"Expected "<<idx<<", got "<<c.state.shell.lastObject<<" / "<<c.state.shell.impactFrame.object<<"\n";
        require(contact&&force>60000.&&deform>.009,"Missed target on mountain");
        require(ok,"Replay mismatch on mountain");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"results/pass";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        survey(out);
        materials(out);
        reflectors(out,dir);
        out<<"\n";
        impacts(out,dir);
        out.close();require(bool(out),"No dynamics report");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
