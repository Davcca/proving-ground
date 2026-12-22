#pragma once
#include "renderer.hpp"
#include <fstream>
#include <iomanip>
#include <vector>

namespace pg::timing {
// The previous stats.gpu was the last completed submission. It could be
// several frames old, count the same frame twice or miss an expensive one.
// Pair each measured view with its own command buffer without stalling.
struct Execution {
    double late=0,dynamics=0,hud=0,submit=0;
};
struct FrameSample {
    std::shared_ptr<art::FrameClock> ticket;
    int scene=0,view=0;
    double submit=0,physics=0,hud=0,debt=0;
    size_t triangles=0,draws=0;
    int msaa=0,width=0,height=0;
    Execution cpu;
};
struct WorkLog {
    std::vector<FrameSample> frames;
    WorkLog(size_t count){frames.reserve(count);}
    void add(auto ticket,int scene,int view,double total,double dynamics,double overlay,double debt,const art::Stats& stats,Execution cpu){
        frames.push_back({std::move(ticket),scene,view,total,dynamics,overlay,debt,
                          stats.triangles,stats.draws,stats.msaa,stats.width,stats.height,cpu});
    }
    void write(std::ostream& report,const fs::path& dir,auto course,auto& all,auto& first,auto& last,int seconds){
        std::ofstream out(dir/"frames.csv");
        out<<"frame,scene,view,submit_ms,physics_ms,hud_ms,debt_ms,gpu_ms,finish_ms,triangles,draws,msaa,width,height,start_late_ms,physics_cpu_ms,hud_cpu_ms,encode_cpu_ms,thread_cpu_ms,other_ms\n"
           <<std::fixed<<std::setprecision(5);
        // Keep sort, aggregation and I/O outside the timed interval.
        using Series=decltype(all.gpu);
        struct Slice {
            Series gpu,finish,submit,physics,hud;
            int misses=0;
            double debt=0;
        };
        std::vector<Slice> slices(course.size());
        Series finish,dynamics,late,busy,other;
        size_t worst=0;
        double previous=0;
        size_t window=std::min(frames.size(),size_t(seconds)*60);
        for(size_t i=0;i<frames.size();i++){
            auto& f=frames[i];auto& r=*f.ticket;
            if(!r.ready.load(std::memory_order_acquire)||!r.valid)
                throw std::runtime_error("Missing or invalid GPU time for frame "+std::to_string(i));
            double gpu=(r.end-r.start)*1000.;
            auto& s=slices.at(f.scene);
            double interval=previous?(r.end-previous)*1000.:0.;
            if(interval<0.)throw std::runtime_error("GPU completion clock ran backwards");
            if(previous){finish.push(interval);s.finish.push(interval);}
            previous=r.end;
            all.gpu.push(gpu);
            if(i<window)first.gpu.push(gpu);
            if(i>=frames.size()-window)last.gpu.push(gpu);
            s.gpu.push(gpu);s.submit.push(f.submit);s.physics.push(f.physics);s.hud.push(f.hud);
            s.debt=std::max(s.debt,f.debt);
            if(f.submit>1000./60.)s.misses++;
            const auto& c=f.cpu;
            double active=c.dynamics+c.hud+c.submit,rest=std::max(0.,f.submit-active);
            late.push(c.late);dynamics.push(c.dynamics);busy.push(active);other.push(rest);
            if(f.debt>frames[worst].debt)worst=i;
            out<<i<<','<<course[f.scene].label()<<','<<f.view<<','<<f.submit<<','<<f.physics<<','<<f.hud<<','
               <<f.debt<<','<<gpu<<','<<interval<<','<<f.triangles<<','<<f.draws<<','<<f.msaa<<','<<f.width<<','<<f.height<<','
               <<c.late<<','<<c.dynamics<<','<<c.hud<<','<<c.submit<<','<<active<<','<<rest<<'\n';
        }
        if(!out)throw std::runtime_error("Failed to write timings");
        report<<"\n## Time by scene\n\nOne GPU interval per measured frame, from its own Metal completion handler. "
              <<"Finish intervals describe GPU output. The display is outside this test. All times are in milliseconds. "
              <<"Transitions count toward the incoming scene. Over counts frames taking more than 16.67 ms on the CPU"
              <<(all.pipelined?" through submission.":" including the fence.")<<"\n\n"
              <<"|Scene|Frames|Physics p95|HUD and audio p95|Frame p95|Over|Peak debt|GPU p50|GPU p95|GPU p99|Finish interval p99|\n"
              <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        for(size_t i=0;i<slices.size();i++){
            auto& s=slices[i];if(s.gpu.samples.empty())continue;
            report<<'|'<<course[i].label()<<'|'<<s.gpu.samples.size()<<'|'<<s.physics.percentile(.95)<<'|'<<s.hud.percentile(.95)
                  <<'|'<<s.submit.percentile(.95)<<'|'<<s.misses<<'|'<<s.debt<<'|'<<s.gpu.percentile(.5)<<'|'
                  <<s.gpu.percentile(.95)<<'|'<<s.gpu.percentile(.99)<<'|'<<s.finish.percentile(.99)<<"|\n";
        }
        report<<"\n|Completed work|Count|p50|p95|p99|Maximum|\n|---|---:|---:|---:|---:|---:|\n";
        finish.line(report,"GPU finish interval ms");
        late.line(report,"Frame start after target ms");
        dynamics.line(report,"Main thread CPU in physics ms");
        busy.line(report,"Main thread CPU for frame ms");
        other.line(report,"Frame wall time outside main thread CPU ms");
        if(!frames.empty()){
            const auto& sample=frames[worst];auto& c=sample.cpu;
            report<<"\nCPU is measured with the current thread clock. Wall time outside it can include blocked calls, "
                  <<"worker threads, GPU waits and preemption. Frame lateness also includes backlog from earlier frames.\n";
            if(sample.debt>0)report<<"\nLargest backlog at scored frame "<<worst<<" ("<<course[sample.scene].label()
                <<"). It began "<<c.late<<" ms late and took "<<sample.submit<<" ms through submission. "
                <<"Physics took "<<sample.physics<<" ms elapsed and "<<c.dynamics<<" ms on the driving thread. "
                <<"Full frame thread CPU was "<<c.dynamics+c.hud+c.submit<<" ms.\n";
            const auto& f=frames.front();
            report<<"\nFirst internal view "<<f.width<<" × "<<f.height<<" at "<<f.msaa<<" sample"<<(f.msaa==1?"":"s")<<" per pixel.\n";
        }
    }
};
} // namespace pg::timing
