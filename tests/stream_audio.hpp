#pragma once
#include "sound.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace pg::audio::check {
namespace fs=std::filesystem;
inline void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Stats {
    double peak=0.,power=0.,pan=0.,edge=0.,left=0.,right=0.,dc=0.;
    size_t n=0;
    void add(double l,double r){
        require(std::isfinite(l)&&std::isfinite(r)&&abs(l)<1&&abs(r)<1,"Invalid audio sample");
        peak=max({peak,abs(l),abs(r)});
        pan+=sq(l-r);power+=sq(l)+sq(r);
        edge+=sq(l-left)+sq(r-right);dc+=l+r;
        left=l;right=r;n+=2;
    }
    double rms()const{return std::sqrt(power/n);}
    double db()const{return 20.*std::log10(max(rms(),1.e-9));}
    double treble()const{return std::sqrt(edge/max(power,1.e-16));}
};
inline void wave(const fs::path& path,const std::vector<int16_t>& data){
    std::ofstream out(path,std::ios::binary);
    auto u32=[&](uint32_t x){out.write(reinterpret_cast<const char*>(&x),4);};
    auto u16=[&](uint16_t x){out.write(reinterpret_cast<const char*>(&x),2);};
    uint32_t size=uint32_t(data.size()*2);
    out.write("RIFF",4);u32(size+36);out.write("WAVEfmt ",8);u32(16);
    u16(1);u16(2);u32(48000);u32(192000);u16(4);u16(16);out.write("data",4);u32(size);
    out.write(reinterpret_cast<const char*>(data.data()),size);
    require(bool(out),"No audio file");
}
using Track=std::vector<Mix>;
inline Stats play(const Track& track,Mixer m,int hz=48000,std::vector<int16_t>* tape=nullptr){
    Synth player;
    Stats s;
    std::array<float,1920> l,r;
    int sample=0;
    for(size_t i=0;i<track.size();i++){
        player.publish(track[i],m,true);
        int target=int((i+1)*hz/100);
        int n=target-sample;
        require(n>0&&n<=int(l.size()),"Buffer size");sample=target;
        player.render(l.data(),r.data(),n,hz);
        auto peaks=player.peaks();
        float left=0,right=0;
        for(int j=0;j<n;++j){
            s.add(l[j],r[j]);
            left=max(left,std::abs(l[j]));right=max(right,std::abs(r[j]));
            if(tape){tape->push_back(int16_t(l[j]*32767));tape->push_back(int16_t(r[j]*32767));}
        }
        require(peaks[0]==left&&peaks[1]==right&&player.peaks()==std::array<float,2>{},
                "Meter must use callback samples and clear on read");
    }
    require(abs(s.dc/double(s.n))<.003,"DC offset");
    return s;
}
}
