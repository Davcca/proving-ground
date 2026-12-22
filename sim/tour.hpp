#pragma once
#include "rival.hpp"
#include <memory>

namespace pg::rally {
constexpr int courses=4,conditions=int(Weather::Count),count=courses*conditions;
constexpr int wins=3;
constexpr const char* names[]={"Forest ascent","Summit descent","Timber Run","Timber return"};
constexpr const char* code[]={"N1","N2","T1","T2"};
constexpr const char* fileName="MountainTour.pgc";
struct Race {
    int id=0;
    int row()const{return id/conditions;}
    Weather sky()const{return Weather(id%conditions);}
    bool down()const{return row()%2;}
    bool trail()const{return row()>=2;}
    int index()const{return alpine::board(sky(),down());}
    Location start()const{return trail()?(down()?Location::TimberBack:Location::Timber):
                                         (down()?Location::Summit:Location::NorthPass);}
    Setup setup()const;
};
struct Pace {
    Race race;
    alpine::PB target;
    alpine::Line line;
};
struct Catalogue {
    struct Record {
        alpine::PB pb;
        uint64_t position=0,seal=0;
        uint32_t count=0,bytes=0;
    };
    std::array<Record,count> entries{};
    std::filesystem::path path;
    bool open(const std::filesystem::path& file);
    std::shared_ptr<const Pace> read(int id)const;
    static bool pack(const std::filesystem::path& inputs,const std::filesystem::path& out);
};
enum Award:uint8_t {Finish=1,Time=2,Energy=4};
double deadline(const alpine::PB&);
int medals(unsigned awards);
struct Result {
    double furthest=0.,fast=0.,eco=0.,charge=0.;
    unsigned finishes=0;
    bool operator==(const Result&)const=default;
    unsigned earned(const alpine::PB&)const;
    void read(std::istream&);
    void write(std::ostream&)const;
    bool valid(int id)const;
};
struct Standings {
    std::array<Result,count> best{};
    bool load(const std::filesystem::path&);
    bool save(const std::filesystem::path&)const;
    int total(const Catalogue&)const;
};
struct Attempt {
    std::shared_ptr<const Pace> car;
    int practice=-1;
    unsigned won=0,firsts=0;
    bool started=false,ended=false,stored=true;
    double delta=0.,energy=0.;
    bool matches(const alpine::Trip&)const;
    bool update(const alpine::Trip&,Standings&);
};
} // namespace pg::rally
