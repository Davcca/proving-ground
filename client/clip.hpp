#pragma once
#include "renderer.hpp"
#include <condition_variable>
#include <deque>
#include <mutex>
#include <memory>

namespace pg::art::clip {
// Each output frame starts at a whole simulation tick. The chosen moment
// is always one of the exported frames, even on a short recording.
constexpr int fps=50,rate=48000,samples=rate/fps;
static_assert(rate%fps==0&&spec::tick*fps==.1);
constexpr int lengths[]={2,4,6,10,15,30};
constexpr int strides[]={1,2,5,10};
constexpr int sizes[]={960,1440,1920};
constexpr int passes[]={1,4,8};
struct Plan {
    int first=0,frames=0,step=0;
    int tick(int i)const{return first+i*step;}
    int last()const{return tick(max(0,frames-1));}
    double speed()const{return step*fps*spec::tick;}
    double seconds()const{return frames/double(fps);}
};
struct Options {
    int length=1,place=0,speed=3,shot=0,size=2,quality=0,display=0,sound=0;
    Plan plan(int selected,int limit)const;
    void change(int row,int direction);
};
using Samples=std::array<float,2*samples>;
using Soundtrack=std::function<void(Samples&,int)>;
struct Packet {
    Bitmap image;
    explicit Packet(Bitmap pixels):image(std::move(pixels)){}
};
// The render loop never waits for codec back pressure. There are at most
// three queued pictures, one with the encoder and one on the render thread.
class Writer {
public:
    enum Status {Open,Complete,Stopped,Failed};
    static std::shared_ptr<Writer> start(fs::path folder,int width,int height,int count,Soundtrack audio);
    std::atomic<int> state=Open,written=0;
    fs::path file;
    std::string message;
    bool push(std::unique_ptr<Packet>&);
    void cancel();
    void wait(){state.wait(Open,std::memory_order_acquire);}
    bool stopping()const{return stop.load();}
private:
    std::atomic<bool> stop=false;
    std::mutex guard;
    std::condition_variable changed;
    std::deque<std::unique_ptr<Packet>> queue;
    std::unique_ptr<Packet> pop();
    void run(fs::path,int width,int height,int count,const Soundtrack& audio);
};
} // namespace pg::art::clip
