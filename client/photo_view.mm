#include "pilot.hpp"
#include "draw.hpp"

namespace pg::art::photo {
using namespace ui;
namespace {
constexpr RGB panel=0x14191c,back=0x0b0f12,edge=0x667176,dim=0x91a1a8;
constexpr const char* tabs[]={"Camera","Lens","Output","Clip","Time"};
constexpr const char* presets[]={"Front quarter","Rear lights","Tracking shot","Front axle","Overhead","Car level","First contact"};
constexpr const char* fields[][8]={
    {"Preset","Subject","Orbit","Elevation","Distance","Pan","Height","Horizon"},
    {"Focal length","Aperture","Focus","Shutter","Motion","Roll","Light","Exposure"},
    {"Aspect","Image size","Samples","Saturation","Bloom","Vignette","Guides"},
    {"Duration","Place frame","Playback","Camera","Movie size","Exposure","Readings","Sound"},
    {"When opened","Liftoff","Midair","Touchdown","Peak tire load","Peak slip","First strike","Peak impact"}
};
constexpr const char* hints[][8]={
    {"Try a close-up or a panning shot.",
     "Follow a tire, hit point or loose panel.",
     "Circle the selected subject.",
     "Lower the lens to see daylight under a tire.",
     "Move closer without changing the lens.",
     "Slide sideways to frame the subject.",
     "Move up or down in the picture.",
     "Match the car’s roll on a bank or loop."},
    {"A long lens makes the background look closer.",
     "A low f-number softens the background.",
     "Move focus in front of or behind the subject.",
     "Slower speeds show more of the recorded motion.",
     "Choose what stays sharp during the exposure.",
     "Rotate the horizon in the frame.",
     "Relight this photo without changing the drive.",
     "Adjust brightness in quarter stops."},
    {"Choose a wide, square or vertical crop.",
     "Save at full size on any display.",
     "More samples smooth motion and defocus.",
     "Turn down to zero for black and white.",
     "Control the glow around highlights.",
     "Gently darken the edges of the image.",
     "Guides stay out of the saved image."},
    {"Maximum clip length at the selected speed.",
     "Center, begin or end on the selected frame.",
     "One tenth speed shows every 2 ms step.",
     "Dolly keeps the chosen angle during a spin.",
     "The crop comes from the Output tab.",
     "4 or 8 passes use the Lens shutter and focus.",
     "Burn the selected readings into the MP4.",
     "Use game audio only. Preview is silent."}
};
void arrowAt(double x,double y,int d,RGB col){
    stroke({{x-2*d,y-4.,0.},{x+2*d,y,0.},{x-2*d,y+4.,0.}},col,1.8);
}
void caption(Pilot& p,std::string shortcut,std::string title,double x,double y,double w,Key k,bool active=false){
    bool over=Rect{x,y-22.,w,44}.contains(p.pointerX,p.pointerY);
    rect(x,y-22,w,44,active?accent:white,active?1.:over?.17:.075,7);
    double keyw=shortcut.size()<=2?32:shortcut.size()>4?67:47;
    rect(x+9,y-14,keyw,28,active?0x321f18:0x0b0e11,active?.83:.79,4);
    text(shortcut,x+9+keyw*.5,y,13,white,Bold,.5,0,1,keyw-5);
    text(title,x+keyw+19,y,16,active?0x180f0b:white,Bold,0,0,1,w-keyw-28);
    p.hit(x,y-22,w,44,Click::KeyAction,int(k));
}
void guides(Rect r,int style){
    if(style==0)return;
    auto line=[](double x,double y,double w,double h){
        rect(x-.5,y-.5,w+1.,h+1.,0x000000,.19);rect(x,y,w,h,white,.66);
    };
    double x=r.x+r.w*.5,y=r.y+r.h*.5;
    if(style==2){
        for(int i:{1,2}){
            line(r.x+r.w*i/3.,r.y,1,r.h);
            line(r.x,r.y+r.h*i/3.,r.w,1);
        }
    }
    for(int dir:{-1,1}){
        line(x-8+dir*16,y,16,1);
        line(x,y-8+dir*16,1,16);
    }
    circle(x,y,1.4,white);
}
}
std::string CameraMode::label(int i)const{return fields[tab][i];}
std::string CameraMode::tip()const{
    if(tab!=int(Tab::Moments))return hints[tab][row];
    if(moments.at[row]<0)return row<=Moments::Landing?"No matching jump in this recording.":"No matching event in this recording.";
    switch(row){
        case Moments::Start:return "Return to the original frame.";
        case Moments::Load:return fmt("Highest tire load   /   %.2f kN",moments.load);
        case Moments::Slide:return fmt("Peak slip under load   /   %.2f m/s",moments.slide);
        case Moments::Hit:return "First body contact over 150 N.";
        case Moments::Peak:return fmt("Peak body contact   /   %.1f kN",moments.impact);
        default:return fmt("All four unloaded   /   %.3f s",moments.flight*spec::tick);
    }
}
std::string CameraMode::value(int i)const{
    const auto& s=setup;
    const auto [w,h]=s.size(edges[s.resolution]);
    switch(Tab(tab)){
        case Tab::Camera:
            switch(i){
                case 0:return presets[group];
                case 1:return s.subjectName();
                case 2:return fmt("%.1f°",s.azimuth);
                case 3:return fmt("%+.1f°",s.elevation);
                case 4:return fmt("%.2f m",s.distance);
                case 5:return fmt("%+.2f m",s.pan);
                case 6:return fmt("%+.2f m",s.height);
                case 7:return s.level?"Level":"With car";
            }break;
        case Tab::Lens:
            switch(i){
                case 0:return fmt("%d mm",s.lens);
                case 1:return s.iris?fmt("f / %g",apertures[s.iris]):"Deep focus";
                case 2:return s.focus?fmt("%.2f m",s.focalPlane()):"Subject";
                case 3:return s.speed?fmt("1/%d s",speeds[s.speed]):"Frozen";
                case 4:return std::array{"Tripod","Follow","Pan"}[s.track];
                case 5:return fmt("%+.0f°",s.roll);
                case 6:return lightNames[s.light];
                case 7:return fmt("%+.2f EV",.25*s.ev);
            }break;
        case Tab::Print:
            switch(i){
                case 0:return fmt("%d : %d",ratios[s.ratio].first,ratios[s.ratio].second);
                case 1:return fmt("%d × %d",w,h);
                case 2:return fmt("%d",passes[s.quality]);
                case 3:return fmt("%d%%",s.chroma*10);
                case 4:return std::array{"Off","Low","Medium","High"}[s.bloom];
                case 5:return std::array{"Off","Low","High"}[s.vignette];
                case 6:return std::array{"Off","Centre","Thirds"}[s.grid];
            }break;
        case Tab::Movie:
            switch(i){
                case 0:return fmt("%d s",clip::lengths[options.length]);
                case 1:return std::array{"Center","Start here","End here"}[options.place];
                case 2:return fmt("%g×",span().speed());
                case 3:return std::array{"Follow","Pan","Tripod","Dolly"}[options.shot];
                case 4:{
                    auto size=s.size(clip::sizes[options.size]);
                    return fmt("%d × %d",size.first,size.second);
                }
                case 5:return std::array{"Sharp","4 passes","8 passes"}[options.quality];
                case 6:return std::array{"Clean","Speed","Wheel loads","Controls","Grip used"}[options.display];
                case 7:return std::array{"Exterior","Cabin","Silent"}[options.sound];
            }break;
        case Tab::Moments:
            return moments.at[i]<0?"—":fmt("%.3f s",moments.at[i]*spec::tick);
        default:break;
    }
    return {};
}
void CameraMode::draw(Pilot& p){
    double W=p.width,H=p.height;
    bool pad=p.padHints();
    auto& s=setup;
    arrange(W,H);
    if(!clean){
        rect(0,0,354,H,panel);
        rect(353,0,1,H,white,.075);
        rect(0,0,5,94,accent);
        text("PHOTO MODE",26,36,13,ice,Bold,0,1.8);
        bool timeline=tab==int(Tab::Moments);
        bool movie=clipPage(),rolling=film&&film->preview();
        text(movie?"Replay clip":timeline?"Find a moment":"Composition",25,70,30,white,Bold,0,-.8);
        text(pad?"LB   RB":"[    ]",326,37,14,muted,Mono,1);
        for(int i=0;i<int(Tab::Count);i++){
            double x=17.+64.6*i;
            bool select=i==tab;
            rect(x,106,61,41,select?white:night,select?.13:.78,6);
            text(tabs[i],x+30.5,126.,14,select?white:muted,Bold,.5);
            if(select)rect(x+8,145,45,2,accent);
            p.hit(x,106,61,41,Click::Tab,i);
        }
        for(int i=0;i<rows[tab];i++){
            double y=183+i*53.;
            bool focus=i==row,hovered=Rect{16,y-24,322,48}.contains(p.pointerX,p.pointerY);
            if(focus||hovered)rect(16,y-24,322,48,white,focus?.105:.043,7);
            else rect(25,y+26,302,1,white,.063);
            if(focus)rect(16,y-13,3,26,accent);
            if(timeline){
                bool ok=moments.at[i]>=0;
                text(label(i),29,y,16,ok?white:dim,Medium);
                text(value(i),286,y,16,ok?ice:dim,Mono,1);
                if(ok)arrowAt(317,y,1,focus?ice:edge);
                p.hit(16,y-24,322,48,Click::Row,i);
                continue;
            }
            text(label(i),29,y,16,focus?white:muted,Medium,0,0,1,112.);
            text(value(i),233,y,16,focus?ice:white,Bold,.5,0,1,139.);
            arrowAt(152,y,-1,focus?ice:edge);arrowAt(317,y,1,focus?ice:edge);
            p.hit(16,y-24,322,48,Click::Row,i);
            p.hit(132,y-24,44,48,Click::Minus,i);
            p.hit(293,y-24,45,48,Click::Plus,i);
        }
        text(tip(),27,612,15,ice,Medium,0,0,1,301.);
        rect(26,642,300,1,white,.13);
        const char* controls[4][3]={{"RS","Drag","Orbit"},{"LS","Right drag","Pan"},
                                    {"LT / RT","Scroll","Distance"},{"L3 / R3",",  /  .","Step 2 ms"}};
        for(int i=0;i<4;i++){
            text(controls[i][pad?0:1],28,671+i*31,15,white,Bold);
            text(controls[i][2],324,671+i*31,15,muted,Medium,1);
        }
        caption(p,pad?"Y":"R","Reset",22,H-94,138,Key::Reset);
        caption(p,pad?"OPT":"E","Folder",169,H-94,162,Key::Export);
        const char* backText=source==Screen::Replay?"Return to replay":source==Screen::Result?"Return to result":source==Screen::Pause?"Return to pause":"Return to drive";
        caption(p,pad?"B":"ESC",backText,22,H-41,309,Key::Back);
        const double left=386.;
        auto [w,h]=s.size(movie?clip::sizes[options.size]:edges[s.resolution]);
        text(s.subjectName(),left,40,23,white,Bold,0,-.3,1,W-861.);
        auto aperture=s.iris?fmt("f/%g",apertures[s.iris]):"Deep";
        auto speed=s.speed?fmt("1/%d s",speeds[s.speed]):"Frozen";
        auto plan=span();
        text(movie?fmt("%d mm   /   %d fps   /   %.2f s   /   %g× speed",s.lens,clip::fps,plan.seconds(),plan.speed()):
             fmt("%d mm    /    %s    /    %s    /    %+.2f EV",s.lens,aperture.c_str(),speed.c_str(),.25*s.ev),
             left,70,15,muted,Mono,0,0,1,W-863.);
        caption(p,pad?"X":"U",movie?(rolling?"Stop":"Preview"):"Hide panel",W-421,55,167,Key::Overlay);
        if(rolling)text(fmt("Preview    %.2f s",film->frame/double(clip::fps)),W-41,55,17,ice,Medium,1);
        else caption(p,pad?"A":"RETURN",movie?"Save MP4":"Save photo",W-244,55,206,Key::Accept,true);
        border(image.x-1.,image.y-1.,image.w+2.,image.h+2.,white,.19,1.);
        if(!printing&&!rolling)guides(image,s.grid);
        if(movie&&!printing&&options.display)stripDisplay(film?film->data:ClipReadings(stage->car),image);
        double t=length()?double(tick)/length():0.;
        double r=rail.x,y=rail.y+rail.h*.5;
        text(movie?fmt("%d × %d   /   MP4   /   %d frames",w,h,plan.frames):
             fmt("%d × %d    /    %d samples",w,h,passes[s.quality]),left,H-114,14,dim,Mono);
        text(movie?fmt("Source   %.3f – %.3f s",plan.first*spec::tick,plan.last()*spec::tick):
             timeline?"←  →    Jump to moment":steady&&step<samples()?"Refining preview":length()?"Recorded drive":"Still frame",
             W-38,H-114,15,dim,Medium,1);
        rect(r,y-2,rail.w,4,white,.24,2);
        if(length()){
            if(movie){
                double a=r+plan.first*rail.w/length(),b=r+plan.last()*rail.w/length();
                rect(a,y-3,max(1.,b-a),6,ice,.84,3);
                for(double stop:{a,b})rect(stop-1.6,y-9,3.2,18,ice,1,1);
            }else rect(r,y-2,t*rail.w,4,accent,1,2);
            if(timeline){
                for(int i=1;i<Moments::Count;i++){
                    int k=moments.at[i];if(k<0)continue;
                    bool here=i==row;
                    rect(r+k*rail.w/length()-1,y-(here?10:5),2,here?20:10,here?white:ice);
                }
            }
            rect(r+original*rail.w/length()-1.5,y-7,3,14,ice);
            circle(r+t*rail.w,y,7.8,white);
            p.hit(r-8,rail.y,rail.w+16,rail.h,Click::Seek);
        }
        text(fmt("%07.3f  /  %07.3f s",tick*spec::tick,length()*spec::tick),r,H-38,17,white,Mono);
        text(length()?(pad?"L3 / R3    Step through time":"Drag to seek     ·     – / +   50 ms     ·     , / .   2 ms"):
            "Record a drive to step through time",W-38,H-38,15,muted,Medium,1);
    }
    if(printing){
        rect(0,0,W,H,0x080a0b,.43);
        double x=.5*W-212,y=.5*H-73;
        rect(x,y,424,146,panel,.98,14);
        border(x,y,424,146,white,.16,14);
        int n=film?film->plan.frames:samples();
        int done=film?film->writer->written.load():std::min(step,n);
        text(film?(done==n?"Finalizing MP4":"Rendering clip"):writing?"Writing PNG":"Exposing photo",x+23,y+32,21,white,Bold);
        text(fmt("%d / %d",done,n),x+398,y+32,16,ice,Mono,1);
        rect(x+24,y+61,376,4,slate);
        rect(x+24,y+61,376*sat(double(done)/n),4,ice);
        if(film&&film->writer->stopping())text("Stopping export",x+23,y+107,16,muted,Medium);
        else if(writing)text("Finishing the image",x+23,y+107,16,muted,Medium);
        else caption(p,pad?"B":"ESC","Cancel",x+23,y+105,153,Key::Back);
    }else if(!status.empty()&&expires>p.time){
        double x=image.x+image.w*.5,y=image.y+(clipPage()&&options.display?39.:image.h-39.);
        double width=min(412.,image.w-16.);
        rect(x-width*.5,y-21,width,42,back,.91,9);
        text(status,x,y,17,white,Medium,.5,0,1,width-21.);
    }
}
} // namespace pg::art::photo
