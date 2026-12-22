#include "bindings.hpp"
#include "devices.hpp"
#include "pilot.hpp"
#include "draw.hpp"
#include <algorithm>
#include <array>
#include <fstream>
#include <numeric>
namespace pg::art::controls {
using namespace ui;
namespace {
using B=PadKey;
using K=Key;
struct Button { B standard;const char* cap;const char* action; };
struct Letter { int code;K action;const char* cap;const char* description; };
constexpr Button buttons[]={
    {B::B,"B","Parking brake"},{B::X,"X","Drive / reverse"},{B::Y,"Y","Restart"},
    {B::LB,"LB","Look back"},{B::RB,"RB","Next camera"},
    {B::Up,"↑","Telemetry"},{B::Down,"↓","Inspect car"},{B::Left,"←","Test areas"},{B::Right,"→","Challenges"},
    {B::L3,"L3","Haptic monitor"},{B::R3,"R3","Hide HUD / compare feel"}
};
constexpr Letter letters[]={
    {13,K::W,"W","Accelerate"},{1,K::S,"S","Brake"},{0,K::A,"A","Steer left"},{2,K::D,"D","Steer right"},
    {11,K::Park,"B","Parking brake"},{5,K::Reverse,"G","Drive / reverse"},{45,K::Neutral,"N","Neutral"},
    {6,K::Rear,"Z","Look back"},{8,K::Camera,"C","Next camera"},{15,K::Reset,"R","Restart"},
    {51,K::Rewind,"Del","Retry point"},
    {46,K::Map,"M","Test areas"},{38,K::Events,"J","Challenges"},{31,K::Options,"O","Setup"},
    {4,K::Help,"H","Controls"},{17,K::Tow,"T","Tow to pits"},{3,K::Service,"F","Repair"},
    {34,K::Inspect,"I","Inspect car"},{9,K::Telemetry,"V","Telemetry"},{29,K::Zero,"0","Haptic monitor"},
    {32,K::Overlay,"U","Show / hide HUD"},{7,K::Mute,"X","Mute / unmute"},
    {35,K::Replay,"P","Watch the drive"},{40,K::Save,"K","Quick save"},{37,K::Load,"L","Quick load"},
    {97,K::Library,"F6","Saved drives"},{14,K::Export,"E","Export telemetry"},{16,K::Ghost,"Y","Toggle ghost"},
    {12,K::Reveal,"Q","Impact review / reveal"},{98,K::Photo,"F7","Photo mode"},{100,K::Shot,"F8","Screenshot"},
    {43,K::FrameBack,",","Left indicator"},{47,K::FrameNext,".","Right indicator"},
    {41,K::Hazards,";","Hazard lights"},{39,K::Lamps,"'","Headlights"},
    {22,K::Six,"6","Left front door"},{26,K::Seven,"7","Right front door"},
    {28,K::Eight,"8","Left rear door"},{25,K::Nine,"9","Right rear door"},
    {27,K::Slower,"−","Hood"},{24,K::Faster,"=","Trunk"},
    {18,K::One,"1","Chase camera"},{19,K::Two,"2","Cockpit camera"},{20,K::Three,"3","Hood camera"},
    {21,K::Four,"4","Orbit camera"},{23,K::Five,"5","Wheel camera"}
};
static_assert(std::size(buttons)==padCount&&std::size(letters)==keyboardCount);
constexpr auto names=std::array{"Controller","Driving","Session","Replay & tools","Lights & panels","Cameras"};
constexpr int tabs=int(names.size());
constexpr int start[]={0,0,11,22,31,41,46};
constexpr int rows(int tab){return tab?start[tab+1]-start[tab]:padCount;}
constexpr int wrap(int k,int n){return (k+n)%n;}
int findKey(unsigned short code){
    for(int k=0;k<keyboardCount;k++)if(code==letters[k].code)return k;
    return -1;
}
template<size_t N>bool permutation(const std::array<int,N>& order){
    std::array<bool,N> taken{};
    for(auto i:order){
        if(i<0||i>=int(N)||taken[i])return false;
        taken[i]=true;
    }
    return true;
}
constexpr auto profile="controls-v1.txt";
}
Layout::Layout(){
    std::iota(pad.begin(),pad.end(),0);
    std::iota(keyboard.begin(),keyboard.end(),0);
}
bool Layout::valid()const{return permutation(pad)&&permutation(keyboard);}
int Layout::padRow(PadKey b)const{
    for(int i=0;i<padCount;i++)if(buttons[i].standard==b)return i;
    return -1;
}
int Layout::keyboardRow(Key k)const{
    for(int i=0;i<keyboardCount;i++)if(letters[i].action==k)return i;
    return -1;
}
PadKey Layout::assigned(PadKey b)const{
    int i=padRow(b);return i<0?b:buttons[pad[i]].standard;
}
const char* Layout::title(PadKey b)const{
    int i=padRow(b);return i<0?"":buttons[pad[i]].cap;
}
const char* Layout::title(Key k)const{
    int i=keyboardRow(k);return i<0?"":letters[keyboard[i]].cap;
}
Key Layout::drivingKey(unsigned short code)const{
    int at=findKey(code);
    if(at>=0)for(int j=0;j<keyboardCount;j++)if(keyboard[j]==at)return letters[j].action;
    return mapKey(code);
}
bool Layout::load(const std::filesystem::path& dir){
    if(dir.empty())return false;
    std::ifstream src(dir/profile);
    Layout test;
    std::string tag;
    if(!(src>>tag)||tag!="pg-controls-1")return false;
    for(auto& k:test.pad)if(!(src>>k))return false;
    for(auto& k:test.keyboard)if(!(src>>k))return false;
    if(src>>tag||!test.valid())return false;
    *this=test;return true;
}
bool Layout::store(const std::filesystem::path& dir)const{
    namespace path=std::filesystem;
    if(dir.empty()||!valid())return false;
    std::error_code ec;
    auto tmp=dir/"controls-v1.tmp";
    if(path::is_symlink(tmp,ec))return false;
    std::ofstream out(tmp,std::ios::trunc);
    out<<"pg-controls-1\n";
    for(auto& a:pad)out<<a<<' ';
    out<<'\n';
    for(auto& a:keyboard)out<<a<<' ';
    out<<'\n';out.close();
    if(!out)return false;
    path::rename(tmp,dir/profile,ec);
    return !ec;
}
void Bindings::show(Pilot& p){
    if(p.calibrating){p.notify("Finish calibration first");return;}
    edit=current;history=waiting=false;open=true;
    switchTab(p,p.padHints()?0:1);p.noticeLeft=0;
}
void Bindings::switchTab(Pilot& p,int i){
    if(waiting)return;
    tab=wrap(i,tabs);row=0;
    status.clear();swapped=-1;
    p.hits.clear();
}
void Bindings::select(Pilot& p,int i){
    if(waiting||i<0||i>=rows(tab))return;
    row=i;waiting=true;status.clear();swapped=-1;
    p.hits.clear();
}
void Bindings::change(Pilot& p,Key action){
    if(action==K::Back){
        if(waiting){waiting=false;status.clear();return;}
        if(edit!=current&&!edit.store(p.game.data)){
            status="Could not save. Undo changes to exit.";
            return;
        }
        bool changed=edit!=current;
        current=edit;open=false;p.hits.clear();
        p.notify(changed?"Driving controls saved":"",changed?1.8:0.);
        return;
    }
    if(waiting)return;
    if(action==K::Left||action==K::PaintMinus)switchTab(p,tab-1);
    if(action==K::Right||action==K::PaintPlus||action==K::Strip)switchTab(p,tab+1);
    if(action==K::Up||action==K::Down){
        row=wrap(row+(action==K::Up?-1:1),rows(tab));
        status.clear();swapped=-1;
    }
    if(action==K::Accept)select(p,row);
    if(action==K::Reset){
        auto prev=edit;
        Layout stock;
        if(padPage())edit.pad=stock.pad;
        else edit.keyboard=stock.keyboard;
        if(prev!=edit){history=true;undo=prev;}
        status=padPage()?"Controller defaults restored":"Keyboard defaults restored";
    }
    if(action==K::Space&&history){
        std::swap(undo,edit);
        status=edit==current?"Saved layout restored":"Last change reversed";
    }
    if(action==K::UndoLane){
        edit=current;status="Unsaved changes cleared";history=false;
    }
}
void Bindings::button(Pilot& p,PadKey b){
    if(b==B::Menu||(!waiting&&b==B::B)){change(p,K::Back);return;}
    if(waiting){
        if(!padPage()){if(b==B::B)change(p,K::Back);else status="Press a key on the keyboard";return;}
        int slot=edit.padRow(b);
        if(slot<0){status="A and the triggers have fixed roles";return;}
        learn(p,slot);
        return;
    }
    switch(b){
        case B::Up:change(p,K::Up);break;
        case B::Down:change(p,K::Down);break;
        case B::Left:case B::LB:change(p,K::Left);break;
        case B::Right:case B::RB:change(p,K::Right);break;
        case B::A:change(p,K::Accept);break;
        case B::Y:change(p,K::Reset);break;
        case B::X:change(p,K::Space);break;
        case B::Options:change(p,K::UndoLane);break;
        default:break;
    }
}
void Bindings::learn(Pilot& p,int source){
    if(!waiting||source<0||source>=(padPage()?padCount:keyboardCount))return;
    int i=start[tab]+row;
    auto exchange=[&](auto& order){
        auto found=std::find(order.begin(),order.end(),source);
        if(found==order.end())return;
        if(*found==order[i]){status="Already assigned";return;}
        undo=edit;history=true;
        swapped=int(found-order.begin());
        std::swap(*found,order[i]);
        auto name=padPage()?buttons[swapped].action:letters[swapped].description;
        status="Swapped with "+std::string(name);
    };
    if(padPage())exchange(edit.pad);
    else exchange(edit.keyboard);
    waiting=false;p.hits.clear();
}
void Bindings::physical(Pilot& p,unsigned short code,bool down,bool repeat){
    if(code>=held.size())return;
    // A release goes to the same action that received the press, even
    // when the press opened a different screen or the map has changed.
    if(!down){
        auto k=held[code];
        held[code]=K::None;
        if(k!=K::None&&std::find(held.begin(),held.end(),k)==held.end())p.key(k,false);
        return;
    }
    if(open&&waiting){
        if(repeat)return;
        if(mapKey(code)==K::Back){change(p,K::Back);return;}
        if(padPage()){status="Press a controller button";return;}
        int slot=findKey(code);
        if(slot<0){status="Choose a key listed on a keyboard page";return;}
        learn(p,slot);return;
    }
    if(repeat&&held[code]==K::None)return;
    if(!repeat){
        const bool driving=p.screen==Screen::Drive;
        auto k=driving?current.drivingKey(code):mapKey(code);
        // Backslash saves a practice drive in Pause. Decide the action
        // on the down edge so a menu transition cannot redirect key-up.
        held[code]=driving&&k==K::KeepDrive?K::Beam:k;
    }
    auto k=held[code];
    if(k!=K::None)p.key(k,true,repeat);
}
void Bindings::draw(Pilot& p){
    const double w=p.width,h=p.height,y=h*.5-229;
    constexpr RGB base=0x0b1217,subtitle=0xa7bbc5;
    const bool hint=p.padHints();
    {
        ui::Background shadeLayer;
        rect(0,0,w,h,base,.93);
        gradient(0,0,w,.7*h,0x263947,base,.67,0,true);
    }
    text("SETUP    /    INPUT",61,y-173,15,ice,Bold,0,1.4);
    text("Driving controls",60,y-126,43,white,Bold,0,-1.2);
    text(edit==current?"Current layout":"Changes save when you go back",w-62,y-125,17,subtitle,Medium,1);
    auto button=[&](double pos,double top,double width,std::string label,K k,bool focus=false){
        rect(pos,top-23,width,46,focus?ice:white,focus?1.:.09,7);
        text(label,pos+width*.5,top,16,focus?base:white,Bold,.5,0,1.,width-16);
        p.hit(pos,top-23,width,46,Click::KeyAction,int(k));
    };
    double tw=(w-120)/tabs;
    for(int i=0;i<tabs;i++){
        double x=60+i*tw;
        if(tab==i){rect(x,y-70,tw-6,47,white,.075,6);rect(x,y-25,tw-6,3,ice);}
        text(names[i],x+tw*.5-3,y-47,17,i==tab?white:subtitle,Bold,.5);
        if(!waiting)p.hit(x,y-71,tw-6,50,Click::BindTab,i);
    }
    const double width=min(710.,w*.47);
    for(int i=0;i<rows(tab);i++){
        const int j=start[tab]+i;
        double top=y+i*44.;
        const bool hot=row==i,listen=hot&&waiting;
        auto fill=hot?listen?ice:white:base;
        auto fg=hot?base:white;
        int target=padPage()?edit.pad[j]:edit.keyboard[j];
        rect(60,top,width,40,fill,hot?1.:.41,6);
        if(target!=j)rect(63,top+8,3,24,hot?base:ice,.88,2);
        text(padPage()?buttons[j].action:letters[j].description,79,top+20,18,fg,hot?Bold:Medium);
        text(listen?"Waiting…":padPage()?buttons[target].cap:letters[target].cap,
             width+34,top+20,18,hot?base:target==j?muted:ice,Bold,1);
        if(!waiting)p.hit(60,top,width,40,Click::Bind,i);
    }
    const double x=width+112,right=w-x-60;
    const int pick=start[tab]+row;
    const bool controller=padPage();
    text(controller?"CONTROLLER":"KEYBOARD",x,y+27,15,ice,Bold,0,1.4);
    text(controller?buttons[pick].action:letters[pick].description,x,y+76,32,white,Bold,0,-.8,1,right);
    std::string heldKey=controller?buttons[edit.pad[pick]].cap:letters[edit.keyboard[pick]].cap;
    text(waiting?(controller?"Press a button":"Press a key"):heldKey,x,y+146,47,ice,Bold,0,0,1,right);
    auto line=[&](const char* title,double d){text(title,x,y+d,17,subtitle,Medium,0,0,1,right);};
    line("Each change swaps two assignments.",219);
    line(controller?"A still opens the car controls.":"Choose a key from any keyboard page.",248);
    line(controller?"Sticks, pedals and menus stay the same.":"Arrows, Space and menus stay the same.",277);
    text(status,x,y+327,17,white,Medium,0,0,1,right);
    if(!waiting){
        button(x,y+389,right,hint?"A    Change assignment":"Return    Change assignment",K::Accept,true);
        button(x,y+447,right,hint?"Options    Discard edits":"Discard edits",K::UndoLane);
    }
    double f=h-65;
    rect(60,f-56,w-120,1,white,.14);
    if(!waiting){
        button(60,f,166,hint?"LB    Previous":"←    Previous",K::PaintMinus);
        button(238,f,144,hint?"RB    Next":"→    Next",K::PaintPlus);
        button(411,f,194,hint?"X    Undo / redo":"Space    Undo / redo",K::Space);
        button(617,f,240,std::string(hint?"Y    ":"R    ")+(controller?"Reset controller":"Reset keyboard"),K::Reset);
    }
    button(w-299,f,239,waiting?(hint?"Menu    Cancel":"Esc    Cancel"):
        (hint?"B    Save and return":"Esc    Save and return"),K::Back);
}
} // namespace pg::art::controls
