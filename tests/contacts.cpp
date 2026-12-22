// Compare the optional material pass with the ordinary serial solve after
// every fixed step, including when a patch fractures in the member pass.
#include "contactworker.hpp"
#include "launch.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace pg;
using Worker=detail::ContactWorker;

// An immediate join can withdraw an unclaimed job. A claimed job can
// complete only on the worker. Use stack arguments and change values on
// every iteration to catch late reads, double execution and missing work.
static void delivery(){
    Worker service;
    unsigned submitted=0,done=0,local=0;
    for(unsigned i=1;i<=20000;++i){
        unsigned signature=0,seen=0;
        auto work=[&]{ signature=i*4139; ++seen; };
        bool dispatch=service.post(work);
        if(dispatch){
            ++submitted;
            if(i%11==0)std::this_thread::yield();
            if(i%241==0)std::this_thread::sleep_for(std::chrono::microseconds(80));
        }
        if(!dispatch||!service.finish()){work();++local;}else ++done;
        if(signature!=i*4139||seen!=1)
            throw std::runtime_error("contact job delivered incorrectly");
    }
    if(!submitted||done+local!=20000)throw std::runtime_error("contact worker missing");
    std::cout<<submitted<<" dispatches, "<<done<<" completed remotely, "<<local<<" inline\n";
}

int main(int argc,char** argv)try{
    delivery();
    if(argc!=2)return 2;
    std::filesystem::path out=argv[1];
    std::filesystem::create_directories(out);
    std::ofstream report(out/"report.md");
    report<<"# Material scheduling\n\n"
        <<"A second car uses a single thread for all material calculations. The other car may send "
        <<"independent material trials to a helper during the link solve. Every 2 ms the test "
        <<"compares the two complete physics states and mass masks. It checks the hashes again at 0.5 s.\n\n"
        <<"| Launch | Speed in km/h | Aim in m | Substeps | Scheduled | Completed on helper | Final hash |\n"
        <<"|---|---:|---:|---:|---:|---:|---|\n";
    constexpr Launch cases[]{
        {ImpactCase::Wall,63.}, {ImpactCase::Corner,72.,.2},
        {ImpactCase::HeadOn,65.,-.1}, {ImpactCase::Rear,68.},
        {ImpactCase::Side,49.}, {ImpactCase::Passenger,46.,.3},
        {ImpactCase::MPDB,50.}, {ImpactCase::AE,60.},
        Launch::measured(Study::DriverOffset),Launch::measured(Study::PassengerOffset),
        Launch::catchDoor(Panel::LeftFront,39.),
        {ImpactCase::HeadOn,50.,.415,Study::None,Panel::Hood,Panel::Hood}
    };
    int total=0,used=0;
    for(auto scene:cases){
        auto parallel=std::make_unique<Car>();
        scene.position(*parallel);
        auto reference=std::make_unique<Car>(*parallel);
        auto initial=Worker::submissions,reclaimed=Worker::reclaims;
        int substeps=0;
        for(int i=1;i<=250;++i){
            Worker::inlineOnly=false;
            parallel->step(Launch::neutral,spec::tick);
            auto count=Worker::submissions;
            Worker::inlineOnly=true;
            reference->step(Launch::neutral,spec::tick);
            if(Worker::submissions!=count||!(parallel->state==reference->state)||
               parallel->massMask!=reference->massMask||!parallel->healthy())
                throw std::runtime_error(std::string(scene.title())+" mismatch at step "+std::to_string(i));
            substeps+=parallel->state.substeps;
            ++total;
        }
        auto digest=parallel->hash();
        if(digest!=reference->hash())throw std::runtime_error("final hash mismatch");
        auto jobs=Worker::submissions-initial;
        used+=jobs!=0;
        report<<"| "<<scene.title();
        if(scene.ajar!=Panel::Shell)report<<(scene.ajar==Panel::Hood?" with hood raised":" with door open");
        report<<" | "<<scene.kmh<<" | "<<scene.offset<<" | "<<substeps<<" | "<<jobs<<" | "<<jobs-(Worker::reclaims-reclaimed)<<" | "<<std::hex<<digest<<std::dec<<" |\n";
    }
    Worker::inlineOnly=false;
    report<<"\n"<<total<<" matching fixed steps. "<<used<<" of "<<std::size(cases)<<" runs dispatched work. "
          <<"The [rollover check](rollover.md) exercises the separate floor-contact case.\n";
    if(!report||used<3)throw std::runtime_error("insufficient coverage or report write failed");
    std::cout<<total<<" matching steps across "<<std::size(cases)<<" launches\n";
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
