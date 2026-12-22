#include "lab.hpp"
#include "distribution.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;

namespace {
// Repeat the mass quadrature independently and test the actual interpolator,
// including its participation factors. In particular no mode may contribute
// net linear or angular momentum to the nominal unladen mass distribution.
double orthogonality(){
    V linear[nFlex]{},rotary[nFlex]{};
    double gram[nFlex][nFlex]{},mass=0.,balance=0.;
    for(auto b:layout::hardware)balance+=b.kg*(b.c.x-layout::mid);
    for(auto b:layout::hardware){
        if(b.kg==368.)b.c.x-=balance/b.kg;
        const double z[3]={-sqrt(.15),0,sqrt(.15)},w[3]={5./18,8./18,5./18};
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++){
            double m=b.kg*w[i]*w[j]*w[k];
            V at=b.c+V{z[i]*b.size.x,z[j]*b.size.y,z[k]*b.size.z};
            Shape shape=basis(at);mass+=m;
            for(int r=0;r<nFlex;r++){
                linear[r]+=shape.u[r]*m;rotary[r]+=cross(at,shape.u[r])*m;
                for(int s=0;s<nFlex;s++)gram[r][s]+=dot(shape.u[r],shape.u[s])*m;
            }
        }
    }
    double err=0;
    for(int r=0;r<nFlex;r++){
        err=max({err,norm(linear[r])/mass,norm(rotary[r])/mass});
        if(gram[r][r]<mass*.02)return 1.;
        for(int s=0;s<r;s++)err=max(err,abs(gram[r][s])/sqrt(gram[r][r]*gram[s][s]));
    }
    return err;
}
double work(){
    // Contact forces enter in world-independent car coordinates at two
    // dissimilar stations. Compute input work from their actual travel.
    Shape p=basis({1.61,.91,.263}),q=basis({2.713,-.584,.338});
    Flexure f{};
    double input=0,dissipation=0,worst=0.;
    for(int i=0;i<1200;i++){
        V a=i<240?V{30470.,-355530.,22017.}:V{};
        V b=i>=50&&i<400?V{-233264.,13521.,-31310.}:V{};
        Coordinates load{};
        p.add(load,a);q.add(load,b);
        auto before=f.x;
        double elastic=0,motion=0,previous=dissipation;
        f.step(load,1628.,.0000625*(1+i%3),elastic,motion,dissipation);
        input+=dot(p.sum(f.x)-p.sum(before),a)+dot(q.sum(f.x)-q.sum(before),b);
        if(!f.valid()||elastic<0||motion<0||dissipation<previous)return 1.e12;
        worst=max(worst,abs(input-elastic-motion-dissipation));
    }
    return worst;
}
double length(const ImpactFrame& f){
    const auto& d=frameDef();
    double front=0.,rear=1.;
    for(int i=0;i<d.outer;i++){
        auto p=d.patch[i].at;
        if(abs(p.y)>.05)continue;
        V end=p+travel(f,i);
        front=max(front,end.x);rear=min(rear,end.x);
    }
    return front-rear;
}
struct Record {
    Study test;
    int number;
    double mass,cg,kmh,g,force,limitG,limitF;
};
constexpr Record cases[]={
    {Study::Pole,15629,1865,1.310,32.33,42.11,511.37,23.,15.},
    {Study::Wall,15620,2035,1.407,55.77,26.07,685.05,17.,14.},
    {Study::Mobile,15628,1941,1.289,61.25,19.48,252.60,36.,26.}
};
}

int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/reference";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# 2026 instrument comparisons\n\n"
       <<"These three US tests informed the tuning. This report checks reproducibility and guards against large regressions. Independent predictive accuracy has yet to be established. "
       <<"The [reference notes](references.md) give the sources, sensor choices and uncertainties. The European launches and ordinary driving share the same structure.\n\n";
    bool pass=true;
    auto check=[&](bool ok,const char* description){
        pass&=ok;
        out<<(ok?"- PASS  ":"- **FAIL**  ")<<description<<"\n";
        if(!ok)std::cerr<<description<<'\n';
    };
    double gram=orthogonality(),residual=work();
    out<<"Mass projection error "<<gram<<". The largest isolated elastic work imbalance was "<<residual<<" J.\n\n";
    check(gram<1.e-10,"The flexible fields are independent of rigid motion and mutually orthogonal in the nominal mass model.");
    check(residual<1.e-7,"Point loads, modal travel, dissipation and stored energy agree to better than 0.1 µJ.");
    WallGrid split{};
    split.add(0.,WallGrid::base+3*WallGrid::pitch,400.,.028);
    split.add(-1.,WallGrid::base,400.,.045);
    split.add(-1.5,.51,90.,.021);
    check(abs(split.cell[0]-100.)<1.e-9&&abs(split.outside-390.)<1.e-9&&
          abs(split.cell[2*16+7]-100.)<1.e-9&&abs(split.cell[3*16+8]-100.)<1.e-9&&
          abs(split.sum()+split.outside-890.)<1.e-9,
          "A contact shared by four cells and two strikes at the edge conserve the delivered impulse.");
    PoleGrid rod{};
    V where={-.127,.003,PoleGrid::edge[1]},hit={-137.,61.,25.};
    rod.add(where,hit,137.,.05);
    V torque{};double surface=0;
    for(int k=0;k<PoleGrid::cells;++k)torque+=cross(Z*PoleGrid::z[k],rod.pickup[k]);
    for(auto impulse:rod.print)surface+=impulse;
    check(rod.valid()&&norm(rod.sum()-hit)<1.e-10&&norm((torque-cross(where,hit)).flat())<1.e-9&&
          abs(surface-137.)<.0001&&rod.outside==0.&&norm(rod.pickup[0]+rod.pickup[1]-.5*hit)<1.e-9,
          "A post strike across a joint conserves force, bending moments and normal contact impulse.");
    out<<"\nEach pair gives game / test. Times in ms start at contact. Units are g for acceleration, kN for force, m/s for integrated acceleration and kN s for impulse. "
       <<"The peak and RMS use identical smoothing. Integrals use the unsmoothed 2 ms bins. The signed peak is the sample of largest magnitude. "
       <<"Relative RMS error is the RMS of the difference divided by the RMS of the recorded signal from 0 to 200 ms. No peak alignment or scaling is used.\n";
    out<<std::fixed;
    for(auto t:cases){
        auto launch=Launch::measured(t.test);
        ImpactClip clip;
        if(!clip.preset(launch)||!clip.signals)return 2;
        auto& i=clip.signals;
        auto& start=clip.frames.front();
        auto& end=clip.frames.back();
        auto& f=end.shell.impactFrame;
        double closing=norm(start.v-start.trolley.v)*3.6;
        out<<std::setprecision(3)<<"\n## "<<launch.number()<<" · "<<launch.title()<<"\n\n"
           <<std::setprecision(0)<<i.mass<<" kg, CG "<<1000*i.cg<<" mm forward of rear axle. Closing speed "
           <<std::setprecision(2)<<closing<<" km/h. First contact after "<<clip.zero*1000<<" ms.\n\n"
           <<"|Channel|Peak|At ms|Integral|RMS error|Relative RMS|\n|---|---:|---:|---:|---:|---:|\n";
        double error[channelLimit]{};
        bool stations=i.count==(t.test==Study::Wall?4:t.test==Study::Pole?12:10);
        for(int j=0;j<i.count;j++){
            auto& m=i.model.stats[j];auto& r=i.record.stats[j];
            error[j]=100*i.difference(j)/r.rms;
            out<<'|'<<i.channel(j);
            if(auto tap=i.station(j)){
                out<<" #"<<tap->number;
                stations&=tap->number>0&&std::isfinite(error[j])&&r.rms>.03&&norm(tap->position(f))<5.;
                if(tap->point>=0)stations&=norm(tap->position(f)-tap->at-travel(f,tap->point))<.000001;
            }
            out<<'|'<<std::setprecision(2)<<m.peak<<" / "<<r.peak<<'|'<<std::setprecision(0)<<m.at<<" / "<<r.at
               <<'|'<<std::setprecision(2)<<m.area<<" / "<<r.area<<'|'<<i.difference(j)<<'|'<<error[j]<<"%|\n";
        }
        out<<'\n';
        check(stations,"Local channels use their stated mounting areas and report finite accelerations.");
        bool unit=true;
        const auto& def=frameDef();
        for(int j=def.outer;j<int(def.patch.size());j++)if(def.patch[j].zone==Zone::FrontDrive){
            unit&=(f.shed[j]==ImpactFrame::absent)==(t.test!=Study::Wall);
            if(t.test!=Study::Wall)unit&=f.point[j].work==0.&&f.bearing[j].impulse==0.&&f.point[j].impulse==0.;
        }
        check(unit,"In RWD configurations the absent front casing transmits no load. The AWD comparison retains the front drive unit.");
        check(launch.number()==t.number&&i.study==t.test&&abs(i.mass-t.mass)<1.e-5&&
              abs(i.cg-t.cg)<1.e-5&&abs(closing-t.kmh)<1.e-4&&clip.zero==f.contactTime&&validFrame(f,true),
              "Test ID, loaded mass, longitudinal CG, speed and simulation contact origin agree with the specified setup.");
        check(abs(i.record.stats[0].peak-t.g)<.015&&abs(i.record.stats[1].peak-t.force)<.015,
              "Embedded reference channels have the expected magnitude and sign.");
        check(error[0]<t.limitG&&error[1]<t.limitF&&std::isfinite(error[2]),
              "Primary acceleration and force remain inside development regression limits.");
        check(abs(i.model.stats[1].area/i.record.stats[1].area-1.)<.16,
              "Projected impact impulse is within 16% of the recorded integral.");
        out<<'\n';
        if(t.test==Study::Wall){
            auto& w=i.wall;
            if(!w)return 3;
            int usable=0;
            for(int j=0;j<WallGrid::size;j++)usable+=w.usable(j);
            check(usable==163&&!w.usable(12)&&!w.usable(33)&&!w.usable(63)&&!w.usable(144)&&
                  !w.usable(145)&&!w.usable(168)&&!w.usable(175)&&w.usable(0)&&w.usable(167)&&
                  WallGrid::name(52)=='H'&&WallGrid::number(52)==5,
                  "The 176 transducer addresses retain the recorded availability mask.");
            double simError=0.,sensorError=0.;
            for(int bin=0;bin<Pulse::bins;++bin){
                auto& v=w.raw[bin];
                simError=max(simError,abs(v.model.sum()+v.model.outside-i.model.binsRaw[bin].kN));
                sensorError=max(sensorError,abs(v.record.sum()-i.record.binsRaw[bin].kN));
                auto smooth=w.sample(Pulse::ms(bin),false);
                sensorError=max(sensorError,abs(smooth.record.sum()-i.record.filtered[bin].kN));
            }
            auto finish=w.sample(200.,true);
            check(sensorError<.00087&&simError<.0001&&abs(finish.record.sum()*.001-i.record.stats[1].area)<.00015&&
                  abs((finish.model.sum()+finish.model.outside)*.001-i.model.stats[1].area)<.00015&&
                  w.sample(-9.,true).model.sum()==0.&&w.sample(400.,true).model==finish.model,
                  "Both wall grids recover the independent summed channel and the 0–200 ms integral.");
            out<<"\nImpulse by horizontal band in kN s. Heights use the assumed 125 mm grid. Negatives include transducer oscillation.\n\n"
               <<"|Row|Centre mm|Model|Recorded|Channels|\n|---|---:|---:|---:|---:|\n";
            double rowError=0,columnError=0;
            for(int j=0;j<WallGrid::rows;j++){
                double m=0,r=0;int count=0;
                for(int c=0;c<WallGrid::cols;c++){
                    int k=WallGrid::cols*j+c;
                    m+=finish.model.cell[k]*.001;r+=finish.record.cell[k]*.001;
                    count+=w.usable(k);
                }
                out<<'|'<<WallGrid::name(j*WallGrid::cols)<<'|'<<std::setprecision(1)<<WallGrid::z(j)*1000.
                   <<'|'<<std::setprecision(3)<<m<<'|'<<r<<'|'<<count<<" / 16|\n";
                rowError+=abs(m-r);
            }
            for(int c=0;c<WallGrid::cols/2;c++){
                double v=0;
                for(int j=0;j<WallGrid::rows;j++)for(int col:{c,WallGrid::cols-1-c}){
                    int k=WallGrid::cols*j+col;
                    v+=.001*(finish.model.cell[k]-finish.record.cell[k]);
                }
                columnError+=abs(v);
            }
            out<<"\nSum of absolute discrepancies across rows "<<rowError<<" kN s, across symmetric pairs of columns "
               <<columnError<<" kN s. Use of paired columns avoids assuming lateral handedness of the fixture.\n\n";
            check(rowError<14.&&columnError<11.&&abs(i.model.stats[1].at-i.record.stats[1].at)<=4.,
                  "The force maximum and vertical and lateral impulse distributions meet the regression limits.");
            check(i.model.stats[2].peak<0.&&error[2]<86.&&abs(i.model.stats[2].at-i.record.stats[2].at)<=6.,
                  "The first large rear vertical peak has the measured sign and timing. Its magnitude remains uncertain.");
            double loss=1000*(length(start.shell.impactFrame)-length(f));
            out<<"Model reduction in projected overall length at the centreline is "<<loss<<" mm. The measured before/after length change is 542 mm. "
               <<"The model uses the leading and trailing skin patches originally within 50 mm of the centreline. The separate maximum reported residual crush is 416 mm. "
               <<"The recorded force sums the 163 available channels. The simulation includes all 176 cells and any load outside the grid.\n\n";
            check(abs(i.model.stats[0].at-i.record.stats[0].at)<=4&&abs(loss-542)<40.,
                  "Frontal acceleration peak timing and projected centreline length loss remain in range.");
        }else if(t.test==Study::Mobile){
            auto& c=start.trolley;
            check(c.crab()&&c.mass()==1367&&c.inertia()==2572&&abs(angle(c.v)-c.yaw+27.*deg)<.00001&&end.trolley.maxSet>.15,
                  "US cart is configured independently of the European moving barriers and the face crushes.");
            out<<"\nThe cart signal estimates reaction from cart mass and longitudinal acceleration. It includes the response of the trolley itself. "
               <<"The measured CG accelerometer integral differs appreciably from the integral at the rear sills. Neither is used as an imposed change of speed.\n";
        }else{
            check(error[3]<58.&&error[4]<41.&&abs(i.model.stats[3].at-i.record.stats[3].at)<=4.&&
                  abs(i.model.stats[4].at-i.record.stats[4].at)<=4.&&error[7]<29.,
                  "Low and middle B-pillar peaks are within 4 ms of their recorded times. Both local traces and the opposite sill remain within regression limits.");
            check(abs(i.model.stats[0].at-i.record.stats[0].at)<=4.&&
                  abs(i.model.stats[1].peak/i.record.stats[1].peak-1.)<.16&&
                  abs(i.model.stats[1].mid-i.record.stats[1].mid)<5.,
                  "Timing of the first CG peak, lateral pole force and centre of the positive force pulse remain in range.");
            auto& p=i.pole;
            if(!p||!p.measured){check(false,"Expected an instrumented pole.");continue;}
            double error=0.;
            for(int bin=0;bin<Pulse::bins;++bin){
                double m=0.,r=0.;
                for(int k=0;k<PoleGrid::cells;k++){
                    m+=p.raw[bin].model[k];r+=p.raw[bin].record[k];
                }
                error=max({error,abs(i.model.binsRaw[bin].kN-m),abs(i.record.binsRaw[bin].kN-r)});
            }
            auto full=p.sample(200.,true);
            double bottom=(full.model[0]+full.model[1])*.001;
            double middle=(full.model[2]+full.model[3])*.001;
            check(abs(bottom-.001*(full.record[0]+full.record[1]))<1.6&&middle>0.&&middle<2.1,
                  "The lowest pair carries most of the impulse. The model still overestimates the middle section.");
            auto& rod=end.shell.pole;
            double surface=rod.outside;
            for(auto v:rod.print)surface+=v;
            check(error<.00006&&norm(rod.sum()-end.shell.fixtureImpulse())<.001&&
                  abs(surface-rod.normal)<.00001*rod.normal&&rod.normal>12000.,
                  "All eight reactions reproduce the two independent summed channels. The print recovers the normal impulse.");
            out<<"\nEstimated pole support loads. Cells are paired on four faces. The print uses unsigned normal force.\n\n"
               <<"|Support|Height mm|Model kN s|Recorded kN s|\n|---|---:|---:|---:|\n";
            for(int k=0;k<PoleGrid::cells;k++)
                out<<'|'<<k+1<<'|'<<int(std::round(PoleGrid::z[k]*1000.))<<'|'<<std::setprecision(3)
                   <<.001*full.model[k]<<'|'<<.001*full.record[k]<<"|\n";
        }
    }
    out<<"\nThe two secondary longitudinal acceleration channels and the wall vertical channel remain visible even where the fits are poor. "
       <<"The regression thresholds are internal development checks.\n";
    return (out&&pass)?0:1;
}
