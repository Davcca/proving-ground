#pragma once
#include "gamepad.hpp"
#include <array>
#include <filesystem>
#include <string>
namespace pg::art {
class Pilot;
enum class Key;
namespace controls {
constexpr int padCount=11,keyboardCount=46;
struct Layout {
    std::array<int,padCount> pad;
    std::array<int,keyboardCount> keyboard;
    Layout();
    bool operator==(const Layout&)const=default;
    bool valid()const;
    int padRow(PadKey)const;
    int keyboardRow(Key)const;
    PadKey assigned(PadKey virtualButton)const;
    const char* title(PadKey virtualButton)const;
    const char* title(Key action)const;
    // The menu still uses the platform defaults, including Esc and B.
    Key drivingKey(unsigned short keyCode)const;
    bool load(const std::filesystem::path&);
    bool store(const std::filesystem::path&)const;
};
struct Bindings {
    Layout current,edit;
    std::array<Key,128> held{};
    int tab=0,row=0,swapped=-1;
    bool open=false,waiting=false,history=false;
    Layout undo;
    std::string status;
    bool padPage()const{return tab==0;}
    void show(Pilot&);
    void change(Pilot&,Key);
    void button(Pilot&,PadKey);
    void physical(Pilot&,unsigned short code,bool down,bool repeat);
    void draw(Pilot&);
    void learn(Pilot&,int source);
    void select(Pilot&,int index);
    void switchTab(Pilot&,int i);
};
} // namespace controls
} // namespace pg::art
