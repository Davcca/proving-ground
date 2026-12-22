#include "pilot.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace {
using W=WallGrid;
constexpr int firstRow=W::size,firstCol=firstRow+W::rows;
constexpr RGB soft=0x9eafb8;
RGB heat(double ratio){
    // One absolute scale for both panels. Negative returns have their
    // own cool hue. The chart and inspector retain signed values.
    auto colour=[](RGB a,RGB b,double f){
        RGB c=0;
        for(int shift=0;shift<24;shift+=8)c|=RGB(std::round(mix((a>>shift)&255,(b>>shift)&255,sat(f))))<<shift;
        return c;
    };
    if(ratio<0.)return colour(0x212e36,0x68a1eb,-ratio*6.);
    constexpr RGB stops[]={0x212e36,0x25566c,0x33979e,0xff983d,0xffde65,0xfff5cc};
    double x=5.*sqrt(sat(ratio));int i=min(4,int(x));
    return colour(stops[i],stops[i+1],x-i);
}
string caption(int id){
    if(id<0)return "Wall";
    if(id<firstRow)return fmt("Cell %c-%02d",W::name(id),W::number(id));
    if(id<firstCol)return fmt("Row %c",'K'-(id-firstRow));
    return fmt("Column %02d",id-firstCol+1);
}
}
bool LabDisplay::InstrumentMap::includes(int j)const{
    if(selection<0)return true;
    if(selection<firstRow)return j==selection;
    if(selection<firstCol)return j/W::cols==selection-firstRow;
    return j%W::cols==selection-firstCol;
}
void LabDisplay::InstrumentMap::pick(const WallHistory& source,int id){
    pole=false;
    selection=id;matched=count=0;
    title=caption(id);
    curve.study=Study::Wall;
    curve.model={};curve.record={};
    if(!source)return;
    for(int j=0;j<W::size;j++)if(includes(j)){
        count++;matched+=source.usable(j);
        for(int i=0;i<Pulse::bins;i++){
            curve.model.binsRaw[i].kN+=source.raw[i].model.cell[j];
            curve.record.binsRaw[i].kN+=source.raw[i].record.cell[j];
        }
    }
    curve.model.finish();curve.record.finish();
}
void Pilot::drawWall(){
    const auto& lab=*game.lab;
    const auto& data=lab.clip.signals.wall;
    auto& map=bench.map;
    double ms=map.sampleTime(lab.current().ms);
    bool integral=map.cumulative;
    WallPair pair=data.sample(ms,integral);
    double limit=integral?3100.:66.;
    auto label=[&](double v){return integral?fmt("%.0f N·s",v):fmt("%.1f kN",v);};
    auto mutedLabel=[](string name,double x,double y,RGB tint=soft,double align=0.){
        text(name,x,y,13.2,tint,Bold,align,1.34);
    };
    double L=352.,R=width-39.,bottom=height-206;
    auto& a=map.curve.model.stats[1];auto& b=map.curve.record.stats[1];
    // Selection inspector and coverage. Missing channels stay empty on
    // the recorded side. All simulated cells are included on the left.
    double y=384;
    text(map.title,38,y,23,white,Bold);
    text(fmt("%d / %d recorded",map.matched,map.count),307,y,15.,map.count==map.matched?soft:0xffb779,Medium,1.);
    y+=39;
    mutedLabel("0 – 200 ms",38,y);
    mutedLabel("MODEL",205,y,accent,1.);
    mutedLabel("NHTSA",307,y,ice,1.);
    auto metric=[&](string name,const char* pattern,double game,double test){
        y+=33.;
        text(name,38,y,15.7,muted,Medium);
        text(fmt(pattern,game),205,y,16.,white,Digits,1);
        text(map.matched?fmt(pattern,test):"—",307,y,16.,white,Digits,1);
    };
    metric("Peak kN","%.1f",a.peak,b.peak);
    metric("Time ms","%.0f",a.at,b.at);
    metric("kN·s","%.3f",a.area,b.area);
    rect(38,y+24,269,1,white,.21);
    y+=55;
    text("RMS error",38,y,15.7,muted,Medium);
    text(map.matched?fmt("%.2f kN",map.curve.difference(1)):"—",307,y,16.3,0xffac57,Digits,1);
    if(map.selection>=0&&map.selection<firstRow){
        int j=map.selection;
        text(fmt("Channel  %d",107+j),38,y+36,16.,white,Medium);
        text(fmt("Height  ≈ %.0f mm",W::z(j/W::cols)*1000),38,y+66,15.5,muted);
    }else{
        text("Assumed grid spacing   125 mm",38,y+36,15.3,muted);
        text("Model includes all cells",38,y+65,15.3,muted);
    }
    text(integral?"Wall impulse":"Wall force",L,119,27.,white,Bold,0,-.52);
    text(integral?"From contact to "+fmt("%.0f ms",clamp(ms,0.,200.)):"Same 3 ms filter on both traces",
        L+196,120,16.,soft,Medium,0,0,1,R-L-530);
    double side=(R-L-66)*.5;
    double size=std::floor(min((side-32.)/W::cols,(bottom-315.)/W::rows)*2.)*.5;
    double top=226.+max(0.,(bottom-315.-size*W::rows)*.41);
    double start=L+(side-size*W::cols+28.)*.5;
    int hovered=-1;
    auto origin=[&](int source){return start+(side+66.)*source;};
    auto hitId=[&](double x,double y,double w,double h,int id){
        hit(x,y,w,h,Click::Cell,id);
        if(pointerX>=x&&pointerX<x+w&&pointerY>=y&&pointerY<y+h)hovered=id;
    };
    for(int n:{0,1}){
        double x=origin(n);
        for(int i=0;i<W::cols;++i)hitId(x+size*i,top-29,size,29,firstCol+i);
        for(int j=0;j<W::rows;++j){
            double h=top+size*(W::rows-j-1);
            hitId(x-31,h,31,size,firstRow+j);
            for(int i=0;i<W::cols;++i)hitId(x+size*i,h,size,size,j*W::cols+i);
        }
    }
    auto highlight=[&](int i){
        return i==hovered?white:i==map.selection?accent:soft;
    };
    for(int n:{0,1}){
        auto& table=n?pair.record:pair.model;
        RGB tint=n?ice:accent;
        double x=origin(n),end=x+W::cols*size;
        mutedLabel(n?"NHTSA    /    15620":"MODEL",x,top-56,tint);
        double total=0.,weight=0.,height=0.;
        for(int i=0;i<W::cols;++i)
            text(fmt("%02d",i+1),x+(i+.5)*size,top-16,13.1,highlight(firstCol+i),Mono,.5);
        for(int j=0;j<W::rows;++j){
            double h=top+size*(W::rows-j-1);
            text(fmt("%c",'K'-j),x-17,h+size*.5,14.,highlight(firstRow+j),Mono,.5);
            for(int i=0;i<W::cols;++i){
                int cell=j*W::cols+i;
                double v=table.cell[cell],u=x+size*i;
                if(map.includes(cell))total+=v;
                weight+=max(0.,v);
                height+=max(0.,v)*W::z(j);
                if(n&&!data.usable(cell)){
                    rect(u+1,h+1,size-2,size-2,0x394147,.8,2);
                    stroke({{u+4,h+size-4},{u+size-4,h+4}},0x89969a,1.3);
                }else rect(u+1,h+1,size-2,size-2,heat(v/limit),1.,2.);
                if(hovered==cell||hovered==firstRow+j||hovered==firstCol+i)
                    border(u+.4,h+.4,size-.8,size-.8,white,.9,2,1.5);
            }
        }
        if(map.selection>=0){
            int k=map.selection;
            bool r=k>=firstRow&&k<firstCol,c=k>=firstCol;
            int col=c?k-firstCol:r?0:k%W::cols,row=r?k-firstRow:c?W::rows-1:k/W::cols;
            border(x+size*col-.5,top+size*(W::rows-1-row)-.5,
                   size*(r?W::cols:1)+1.,size*(c?W::rows:1)+1.,white,1.,2,2.);
        }
        text(n&&!map.matched?"—":label(total),end,top-56,20.5,white,Digits,1.);
        if(map.selection>=0)text(map.title,end-143,top-56,15.,muted,Medium,1);
        if(weight>(integral?140.:18.)){
            double z=height/weight;
            double pos=top+size*(W::rows-(z-W::base)/W::pitch);
            polygon({{end+1,pos},{end+11,pos+6},{end+11,pos-6}},tint);
            text(fmt("≈ %.0f mm",1000*z),end,top+size*W::rows+25,14.4,tint,Digits,1.);
        }
        text("Centre of positive load",x,top+size*W::rows+25,14.1,muted,Medium);
    }
    double cy=bottom-32;
    if(hovered>=0){
        text(caption(hovered),L,cy,17.,white,Bold);
        double m=0,r=0;int matched=0;
        for(int i=0;i<W::size;++i)if(hovered==i||hovered==firstCol+i%W::cols||hovered==firstRow+i/W::cols){
            m+=pair.model.cell[i];r+=pair.record.cell[i];matched+=data.usable(i);
        }
        text(label(m),L+132,cy,16.3,accent,Digits);
        text(matched?label(r):"No record",L+266,cy,16.3,ice,Digits);
    }else text("Click a cell, row or column to compare its force",L,cy,16.,muted,Medium);
    double xs=R-387;
    rect(xs,cy-7,14,14,0x394147,1,2);
    stroke({{xs+2,cy+5},{xs+12,cy-5}},soft,1.35);
    text("Unavailable",xs+24,cy,14.3,soft,Medium);
    text("0",xs+152,cy,13.5,soft,Digits,1.);
    for(int i=0;i<60;++i)rect(xs+162+i*2.,cy-5,2.1,11,heat(i/59.));
    text(label(limit),R,cy,14.4,white,Digits,1);
}
}

namespace pg::art {
using namespace ui;
namespace {
using P=PoleGrid;
constexpr int onPrint=P::cells+P::faces;
bool selectedPin(int id,int k){
    return id<0||id==k||id==P::cells+k/2;
}
string poleName(int id){
    if(id<0)return "Whole post";
    if(id<P::cells)return fmt("Support %d",1+id);
    if(id<onPrint)return fmt("Face %d",id-P::cells+1);
    return fmt("Print   /   %.0f mm",((id-onPrint)/P::columns+.5)*P::height*1000.);
}
}
void LabDisplay::InstrumentMap::pick(const PoleHistory& source,int id){
    if(id>=onPrint+P::size)return;
    pole=true;selection=id;matched=count=0;
    title=poleName(id);
    curve.study=source.measured?Study::Pole:Study::None;
    curve.model={};curve.record={};
    if(!source)return;
    if(id>=onPrint){
        for(int i=0;i<Pulse::bins;i++)curve.model.binsRaw[i].kN=source.raw[i].print[id-onPrint];
    }else for(int j=0;j<P::cells;j++)if(selectedPin(id,j)){
        count++;matched+=source.measured;
        for(int i=0;i<Pulse::bins;i++){
            curve.model.binsRaw[i].kN+=source.raw[i].model[j];
            curve.record.binsRaw[i].kN+=source.raw[i].record[j];
        }
    }
    curve.model.finish();curve.record.finish();
}
void Pilot::drawPole(){
    const auto& lab=*game.lab;
    auto& data=lab.clip.signals.pole;
    auto& map=bench.map;
    double ms=map.sampleTime(lab.current().ms);
    bool integral=map.cumulative;
    auto s=data.sample(ms,integral);
    double L=352.,R=width-39.,bottom=height-206;
    auto tag=[](string name,double x,double y,RGB tint=soft,double align=0.){
        text(name,x,y,13.3,tint,Bold,align,1.26);
    };
    auto& a=map.curve.model.stats[1];auto& b=map.curve.record.stats[1];
    double y=384.;
    text(map.title,38,y,23,white,Bold);
    if(map.matched==1)text(fmt("#%d",35+map.selection),307,y,15.,soft,Medium,1.);
    y+=39;
    tag("0 – 200 ms",38,y);tag("MODEL",205,y,accent,1.);
    if(map.matched)tag("NHTSA",307,y,ice,1.);
    auto metric=[&](string name,const char* pattern,double game,double test){
        y+=33.;
        text(name,38,y,15.7,muted,Medium);
        text(fmt(pattern,game),map.matched?205:307,y,16.,white,Digits,1);
        if(map.matched)text(fmt(pattern,test),307,y,16.,white,Digits,1);
    };
    metric("Peak kN","%.2f",a.peak,b.peak);
    metric("Time ms","%.0f",a.at,b.at);
    metric("kN·s","%.3f",a.area,b.area);
    rect(38,y+24,269,1,white,.21);
    y+=55;
    int chosen=map.selection;
    if(map.matched){
        text("RMS error",38,y,15.7,muted,Medium);
        text(fmt("%.2f kN",map.curve.difference(1)),307,y,16.3,0xffac57,Digits,1);
        text("Estimated fixture geometry",38,y+34,15.,soft,Medium);
    }else if(chosen>=onPrint){
        text("World angle",38,y,15.7,muted,Medium);
        text(fmt("%.1f°",P::azimuth((chosen-onPrint)%P::columns)/deg),307,y,16.3,white,Digits,1);
        text("Surface normal force",38,y+34,15.,soft,Medium);
    }else{
        text("Projection axis",38,y,15.7,muted,Medium);
        text(fmt("%.1f°",std::atan2(data.axis.y,data.axis.x)/deg),307,y,16.,white,Digits,1);
        text("Along the net impact impulse",38,y+34,15.,soft,Medium);
    }
    text("Pole print",L,119,27.,white,Bold,0,-.52);
    text(integral?fmt("Accumulated to %.0f ms",clamp(ms,0.,200.)):"Normal load on the post",
        L+151,120,16.,soft,Medium,0,0,1,R-L-635);
    double top=213.,base=bottom-65.;
    double iw=clamp(.268*(R-L),235.,362.),x=L+72.;
    double gap=iw/P::columns,dy=(base-top)/P::rows;
    double theta=std::atan2(data.axis.y,data.axis.x);
    int seam=(int(std::round(theta/(2.*pi)*P::columns))+P::columns*3/2)%P::columns;
    auto rowY=[&](double z){return base-z*dy/P::height;};
    tag("CONTACT    /    25 mm",x,top-34);
    auto label=[&](double v){return integral?fmt("%.2f kN·s",v*.001):fmt("%.1f kN",v);};
    double scale=integral?105.:3.5;
    rect(x,top,iw,base-top,0x1e2c36,1.,2.);
    int hovered=-1;
    auto activate=[&](double u,double v,double w,double h,int id){
        hit(u,v,w,h,Click::Cell,id);
        if(pointerX>=u&&pointerX<u+w&&pointerY>=v&&pointerY<v+h)hovered=id;
    };
    // Place the main contact in the middle so the unwrapped seam is on
    // the back of the cylinder even in an off-axis or reversing strike.
    for(int k=0;k<P::rows;k++){
        double v=base-(k+1)*dy;
        for(int j=0;j<P::columns;j++){
            int index=k*P::columns+(j+seam)%P::columns;
            double u=x+j*gap,val=s.print[index];
            if(val>.0001)rect(u,v,gap+.35,dy+.45,heat(val/scale));
            if(data.impulse[Pulse::end].print[index]>0.0001f)activate(u,v,gap,dy,onPrint+index);
        }
    }
    for(int k=0;k<=8;k++){
        double v=rowY(.25*k);
        rect(x-7,v,iw+7,1.,white,k%2?.052:.16);
        if(k%2==0)text(fmt("%d",k*250),x-14,v,14.,soft,Digits,1.);
    }
    for(int k=0;k<=4;k++)rect(x+iw*.25*k-.5,top,1.,base-top,white,k==2?.18:.08);
    for(int k=1;k<P::faces;k++)rect(x,rowY(P::edge[k])-.7,iw,1.4,white,.56);
    text("mm",x-14,top,13.5,soft,Medium,1);
    for(int k:{chosen,hovered})if(k>=onPrint){
        int i=k-onPrint,r=i/P::columns,c=(i%P::columns+P::columns-seam)%P::columns;
        border(x+c*gap-2,base-(r+1)*dy-2,gap+4,dy+4,k==chosen?accent:white,1.,1,1.9);
    }
    text("0",x,base+29,14.,soft,Digits);
    double legendWidth=iw-121;
    for(int i=0;i<80;i++)rect(x+22+i*legendWidth/80.,base+24,legendWidth/80.+.4,10,heat(i/79.));
    text(integral?fmt("%.0f N·s",scale):label(scale),x+iw,base+29,14.,white,Digits,1.);
    // The four steel faces have two pin measurements each. Show their
    // actual elevation and signed values on a shared scale.
    double rail=x+iw+45.,idX=rail+85.,lo=idX+141.,right=R-6.;
    double recordCol=right,modelCol=data.measured?right-113:right;
    double end=modelCol-106.,maxPin=integral?12500.:320.;
    for(int k=0;k<P::cells;k++)maxPin=max(maxPin,max(abs(s.model[k]),abs(s.record[k])));
    tag("FACE",rail+25.,top-34,soft,.5);
    tag("SUPPORT",idX,top-34);
    tag(integral?"IMPULSE":"FORCE",lo-1,top-34);
    tag("MODEL",modelCol,top-34,accent,1.);
    if(data.measured)tag("NHTSA",recordCol,top-34,ice,1.);
    for(int f=0;f<P::faces;f++){
        double a=rowY(P::edge[f+1]),b=rowY(P::edge[f]);
        activate(rail,a,57,b-a,P::cells+f);
        bool sel=chosen==P::cells+f,focus=hovered==P::cells+f;
        rect(rail,a+1,51.,b-a-2,sel?accent:white,sel?1.:focus?.27:.119,4);
        if(sel)border(x-2,a,iw+4,b-a,accent,1.,2.,2.);
        text(fmt("%d",f+1),rail+25.5,(a+b)*.5,19.,white,Digits,.5);
    }
    for(int k=P::cells-1;k>=0;k--){
        double v=rowY(P::z[k]);
        activate(idX-27,v-16.,R-idX+27,32,k);
        bool sel=chosen==k||(chosen>=P::cells&&chosen<onPrint&&selectedPin(chosen,k));
        if(hovered==k||sel)rect(idX-23,v-17,R-idX+28,34,sel?accent:white,sel?.165:.095,4.);
        circle(idX-9,v,4.,sel?accent:soft);
        text(fmt("%d",k+1),idX+4,v,17.,sel?accent:white,Digits);
        text(fmt("%.0f mm",P::z[k]*1000),idX+104,v,14.,soft,Digits,1.);
        for(int which=0;which<1+data.measured;which++){
            double val=which?s.record[k]:s.model[k];
            RGB col=which?ice:accent;
            double offset=data.measured?(which?2.:-8.):-3.;
            double zero=lo+14;
            rect(lo,v+offset,end-lo,6,white,.07,2.);
            double len=clamp(val/maxPin*(end-zero),-14.,end-zero);
            if(abs(len)>.02)rect(zero+min(0.,len),v+offset,max(.9,abs(len)),6,col,.99,2.);
            text(label(val),which?recordCol:modelCol,v,15.,col,Digits,1.);
        }
        rect(lo+14,v-10,1,20,white,.35);
    }
    if(hovered<0)text("Select a support, a face or a lit square to see its force over time",rail,base+29,15.7,muted,Medium,0,0,1,R-rail);
    else{
        double v=0.,r=0.;
        if(hovered>=onPrint)v=s.print[hovered-onPrint];
        else for(int i=0;i<P::cells;i++)if(selectedPin(hovered,i)){v+=s.model[i];r+=s.record[i];}
        text(poleName(hovered),rail,base+29,16.,white,Bold);
        text(label(v),modelCol,base+29,16.,accent,Digits,1.);
        if(data.measured&&hovered<onPrint)text(label(r),recordCol,base+29,16.,ice,Digits,1.);
    }
}
}

