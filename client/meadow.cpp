#include "meadow.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include "arch.hpp"

namespace pg::art::meadow {
namespace {
struct Seeds {
    uint32_t i;
    double operator()(){return noise(++i);}
};
// The broader clumps have more seed stalks and a dry outer fringe. Vary
// grouping on two scales to leave passages of mown ground between them.
double stand(V p){
    double grove=sin(.427*p.x+.294*p.y)*cos(.226*p.y-.573*p.x);
    double plant=sin(2.184*p.x+.237*p.y)*cos(1.411*p.y-1.153*p.x);
    return sat(.42+.47*grove+.32*plant);
}
}
void Field::seed(){
    const auto& survey=site();
    const auto& pass=alpine::pass();
    patches.clear();roots.clear();
    roots.reserve(1420000);patches.reserve(6000);
    uint32_t end=0;
    auto close=[&]{
        if(end==roots.size())return;
        V low=roots[end].at,high=low;
        for(auto i=end+1;i<roots.size();i++){
            V pt=roots[i].at;
            low={min(low.x,pt.x),min(low.y,pt.y),min(low.z,pt.z)};
            high={max(high.x,pt.x),max(high.y,pt.y),max(high.z,pt.z)};
        }
        V extent=(high-low)*.5+V{.59,.59,.63};
        auto n=uint32_t(roots.size());
        patches.push_back({(high+low)*.5,extent,norm(extent),end,n-end});
        end=n;
    };
    auto plant=[&](V p,Seeds& r,bool hill){
        // Test the same rounded coordinates we upload to the GPU.
        p=F3(p);
        if(!hill&&arch::paved(p))return;
        if(survey.surface(p.x,p.y)!=Surface::Grass)return;
        double coverage=stand(p);
        if(r()>(hill?.55:.32)+coverage*.88)return;
        p.z=survey.height(p.x,p.y);
        double grow=hill?smooth(364.,218.,p.z+68.*(coverage-.5)):1.;
        if(grow<.12||r()>grow)return;
        double dx=0.,dy=0.;
        if(hill||!survey.localFeatures(p.x,p.y).empty()){
            constexpr double h=.18;
            dx=(survey.height(p.x+h,p.y)-survey.height(p.x-h,p.y))/(2.*h);
            dy=(survey.height(p.x,p.y+h)-survey.height(p.x,p.y-h))/(2.*h);
            if(dx*dx+dy*dy>1.12)return;
        }
        double yaw=2.*pi*r();
        double growth=(hill?.58:.48)+.45*coverage+.23*r();
        RGB mature=colorMix(0x637439,0xa59859,r()*.81);
        RGB young=colorMix(0x394d28,0x607635,r());
        double sun=.5+.4*sin(.061*p.x+.114*p.y)*cos(.056*p.y-.048*p.x);
        RGB leaf=colorMix(mature,young,sat(.42*coverage+.55*sun+.34*r()-.09));
        leaf=tint(leaf,.77+.38*r());
        // Taller flower stalks follow the dense patches, with finer
        // short tufts through the recently cut stretches.
        double height=growth*(.075+.735*sq(r())+.118*coverage)*grow;
        roots.push_back({p,pack(leaf,height),float(cos(yaw)),float(sin(yaw)),float(dx),float(dy)});
    };
    // Small contiguous cells keep the vertex workload local even in a
    // wheel close-up. Every choice is independent of the view and time.
    for(int y=0;y<1200;y+=16)for(int x=0;x<2000;x+=16){
        Seeds r{hash32(317u+x+4096*y)};
        for(int i=0;i<640;i++){
            double a=x+16.*r(),b=y+16.*r();
            plant({a,b},r,false);
        }
        close();
    }
    // Both sides of the pass, with extra cover just past the drainage
    // strip. Ask the same survey as the wheels, including the switchbacks.
    for(int offset=32;offset<pass.length();offset+=16){
        Seeds r{hash32(7931u+offset)};
        for(int j=0;j<168;j++){
            double s=offset+(j+r())*(16./168.);
            if(s>=pass.length())break;
            auto cut=pass.at(s);
            for(double side:{-1.,1.}){
                double d=pass.halfWidth(s)+1.97+10.*sq(r());
                V at=cut.at+left(cut.dir)*(side*d);
                if(at.y>=1200.)plant(at,r,true);
            }
        }
        close();
    }
    const auto& trail=timber::road();
    for(int offset=18;offset<trail.length();offset+=16){
        Seeds r{hash32(93721u+offset)};
        auto count=patches.size();
        for(int j=0;j<263;j++){
            double s=offset+(j+r())*(16./263.);
            if(s>=trail.length())break;
            auto cut=trail.at(s);
            for(double side:{-1.,1.}){
                double d=trail.halfWidth(s)+1.21+6.53*sq(r());
                plant(cut.at+left(cut.dir)*(side*d),r,true);
            }
        }
        close();
        if(patches.size()!=count)patches.back().branch=true;
    }
}
Tuft::Tuft(){
    Seeds r{151297};
    auto append=[&](V p,V normal,int tier,double height,RGB tint){
        return mesh.vertex(p,normal,{tint,GrassTip},limits[tier],height);
    };
    for(int tier=0;tier<3;++tier){
        double jitter=2.*pi*r();
        for(int i=0;i<std::array{6,9,16}[tier];++i){
            double angle=jitter+i*2.39996323+.35*r();
            V dir=heading(angle);
            V root=dir*(r()*.172)+left(dir)*(.07*(r()-.5))-Z*.019;
            double size=.59+.51*r();
            double width=(.0090-.0020*tier)*(.57+.59*r());
            auto across=left(dir)*width;
            double height=(.35-.055*tier)*size;
            V mid=root+Z*(height*.58)+dir*(.023+.026*r());
            V arch=left(heading(angle+.73*(r()-.5)))*width*.61;
            V tip=mid+dir*(.05+.096*r())+Z*(height*(.13+.34*r()))+left(dir)*(.078*(r()-.5));
            V base=unit(Z*.25-dir),normal=unit(Z*.71-dir);
            RGB pale=colorMix(0xc0c0be,0xffe6a3,r()*.51);
            auto first=append(root-across,base,tier,0.,0x605e57);
            append(root+across,base,tier,0.,0x727069);
            append(mid-arch,normal,tier,.56,0xadada7);
            append(mid+arch,normal,tier,.56,0xc1bfaf);
            append(tip,unit(Z-dir*.37),tier,1.,pale);
            mesh.quad(first,first+1,first+3,first+2);
            mesh.tri(first+2,first+3,first+4);
        }
        // Sparse dried inflorescences. The taller of the dry stalks
        // persist after the blades below them have disappeared.
        int heads=std::array{0,2,3}[tier];
        for(int j=0;j<heads;j++){
            auto dir=heading(r()*pi*2.);
            V base=dir*(r()*.124)-Z*.016;
            V head=base+Z*(.275+.104*r())+dir*(.032+.06*r());
            V end=head+Z*(.041+.042*r())+dir*.024;
            V n=unit(Z*.48-dir);
            V across=left(dir)*.0028;
            auto at=append(base-across,n,tier,0.,0x686452);
            append(base+across,n,tier,0.,0x888163);
            append(head-across*.6,n,tier,.84,0xccc6a4);
            append(head+across*.6,n,tier,.84,0xe2d6a0);
            mesh.quad(at,at+1,at+3,at+2);
            for(V side:{left(dir),dir}){
                V arm=side*(.0024+.0038*r());
                auto i=append(head,n,tier,.84,0xb7ae89);
                append(mix(head,end,.4)-arm,n,tier,.91,0xf5ddb7);
                append(mix(head,end,.4)+arm,n,tier,.91,0xe3cb86);
                append(end,n,tier,1.,0xffefa8);
                mesh.quad(i,i+1,i+3,i+2);
            }
        }
        if(tier==2){
            // Short outer rosettes sit between the taller stalks.
            for(int j=0;j<20;++j){
                V along=heading(j*2.39996323+.49*r()),across=left(along)*(.0032+.007*r());
                V at=along*(.115+.084*r())-Z*.021;
                V tip=at+along*(.030+.092*r())+Z*(.112+.076*r());
                V mid=mix(at,tip,.45)+Z*.047;
                V n=unit(Z-along*.42);
                auto i=append(at,n,tier,0.,0x424a3d);
                append(mid-across,n,tier,.23,0xa0ad94);
                append(mid+across,n,tier,.23,0x829465);
                append(tip,n,tier,.41,0xb6bba3);
                mesh.quad(i,i+1,i+3,i+2);
            }
            // Small flower heads are only visible close to the camera.
            // Mark the stem, petals and pollen so a whole bloom can be
            // taken out at once in winter or outside a flowering patch.
            auto draw=[&](V p,V n,double t,RGB color,int part){
                auto i=append(p,n,tier,t,color);
                mesh.vertices[i].joints=part;
                return i;
            };
            V base={.065,.048,-.022},top={.135,.041,.271};
            V n=unit({.33,.27,1.});
            auto stem=draw(base-Y*.0023,X,0.,0x869465,1);
            draw(base+Y*.0023,X,0.,0x94a478,1);
            draw(top-Y*.0018,X,.87,0xadb585,1);
            draw(top+Y*.0018,X,.87,0xadb585,1);
            mesh.quad(stem,stem+1,stem+3,stem+2);
            auto center=draw(top+n*.003,n,.87,0xffcb43,3);
            int petals=9;
            for(int j=0;j<petals;j++){
                auto orient=[&](double angle){V a=heading(angle);return unit(a-n*dot(n,a));};
                auto a=orient(2.*pi*j/petals),b=orient(2.*pi*(j+1)/petals);
                V dir=unit(a+b);
                auto i=draw(top+a*.0058,n,.87,0xe79925,3);
                draw(top+b*.0058,n,.87,0xe79925,3);
                mesh.tri(center,i,i+1);
                auto side=cross(n,dir)*.0042;
                V high=top+dir*(.017+.004*r())+n*(.003+.005*r());
                auto root=draw(top+dir*.004,n,.87,0xffe6a3,2);
                draw(high-side,n,.87,0xf5ebd6,2);
                draw(high+side,n,.87,0xfff4e3,2);
                mesh.tri(root,root+1,root+2);
            }
        }
        counts[tier]=uint32_t(mesh.indices.size());
    }
}
// An overhead tile of cut grass. Seed a short, shaded felt below the
// standing plants. RG hold a normal, B the light reaching the blade and
// A the proportion of straw. Each stroke wraps before mip generation.
std::vector<uint8_t> weave(){
    Seeds rng{903772};
    std::vector<uint8_t> pixels(4*size*size);
    for(int i=0;i<size*size;++i){
        pixels[i*4]=uint8_t(107+42*rng());
        pixels[i*4+1]=uint8_t(107+42*rng());
        pixels[i*4+2]=uint8_t(46+59*rng());
        pixels[i*4+3]=uint8_t(98+49*rng());
    }
    auto byte=[](double t){return uint8_t(255*sat(t)+.5);};
    for(int j=0;j<12500;j++){
        V origin{rng()*size,rng()*size};
        double direction=rng()*2*pi;
        double dry=rng();
        for(int k=0;k<3;++k){
            V axis=heading(direction+1.7*(rng()-.5)),side=left(axis);
            V start=origin+side*(4.*rng()-2.);
            double len=6.+rng()*19.,bend=rng()*.91-.455;
            double width=.84+.94*rng();
            double straw=.19+.58*dry+.22*(rng()-.5);
            double shade=.28+.38*rng();
            for(int step=0;step<len;step++){
                double t=step/len;
                V q=start+axis*step+side*(step*t*bend);
                int ix=int(floor(q.x+.5)),iy=int(floor(q.y+.5));
                double r=width*(1.-.81*t);
                for(int y=iy-1;y<=iy+1;++y)for(int x=ix-1;x<=ix+1;++x){
                    auto dst=&pixels[4*((y+size)%size*size+(x+size)%size)];
                    double d=(x-q.x)*side.x+(y-q.y)*side.y;
                    double edge=sat(r+.5-abs(d));
                    if(edge<=0.)continue;
                    double slope=clamp(d/r,-1.,1.);
                    double value=shade+.24*t-.15*abs(slope);
                    dst[0]=byte(mix(dst[0]/255.,.5+.45*slope*side.x,edge));
                    dst[1]=byte(mix(dst[1]/255.,.5+.45*slope*side.y,edge));
                    dst[2]=byte(mix(dst[2]/255.,value,edge));
                    dst[3]=byte(mix(dst[3]/255.,straw,edge));
                }
            }
        }
    }
    return pixels;
}
} // namespace pg::art::meadow
