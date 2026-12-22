#pragma once
#include "ascent.hpp"
#include "experiment.hpp"
#include <optional>

namespace pg::alpine {
// A picture of a timed run. It owns no simulation state and is never a
// participant in contacts, timing, assists, sound or controller feedback.
struct Picture {
    PoseSample car;
    double power=0.,brake=0.;
    bool lamps=false;
};
struct Line {
    static constexpr int ticks=10;
    static constexpr double step=ticks*spec::tick;
    static constexpr size_t limit=size_t(timeout/step)+2;
    struct Frame {
        int32_t mm[3];
        int16_t nose[3],side[3],speed;
        int16_t travel[4],angle[4],camber[4],phase[4];
        int8_t extra[4];
        uint8_t power,brake;
        Picture picture()const;
        bool valid()const;
    };
    static_assert(sizeof(Frame)==64);
    std::vector<Frame> frames;
    double duration=0.;
    bool empty()const{return frames.empty();}
    void add(const Picture& pose,const std::array<double,4>& turns);
    Picture at(double seconds)const;
    bool valid(const PB&,bool trail,bool down)const;
    bool save(const std::filesystem::path&,const PB&,bool trail,int id)const;
    bool load(const std::filesystem::path&,const PB&,bool trail,int id);
    static std::filesystem::path file(const std::filesystem::path&,bool trail,int id);
};
struct Race {
    Line recording,personal;
    bool available=false,stored=false;
    // The car is clock matched. The training strip and map stay with
    // the driver's position even after the recorded car pulls away.
    double samePoint(const Trip& trip)const{return clamp(trip.seconds-trip.delta,0.,personal.duration);}
    // Update the existing independent road clock before reading it.
    void update(const Car&,Trip&,Log&,bool trail,const std::filesystem::path& dir);
    std::optional<Picture> view(const Trip&)const;
private:
    uint64_t loaded=0;
    Picture past{};
    std::array<double,4> rotation{};
    void begin(const Picture&,const Trip&,const PB&,const std::filesystem::path&);
    void capture(const Picture&,double since,const Trip&);
};
} // namespace pg::alpine
