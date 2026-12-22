#pragma once
#include <atomic>
#include <chrono>
#include <system_error>
#include <thread>
#if defined(__APPLE__)
#include <pthread.h>
#endif

namespace pg::detail {
// One helper per simulation thread, created on the first heavy single-target
// impact. The owner posts at most one read-only material pass, then waits
// before applying any of its results. No queue survives a physics step.
class ContactWorker {
    using Clock=std::chrono::steady_clock;
    enum Phase : int { Idle, Ready, Running, Exit };
    std::atomic<int> state{Idle};
    void (*run)(void*)=nullptr;
    void* data=nullptr;
    std::thread service;
    void await(Phase phase,Clock::time_point deadline){
        // A 5 kHz contact sequence often has another pass ready before a
        // sleeping thread can wake up. Bound polling to a single substep.
        int reads=0;
        while(state.load(std::memory_order_acquire)==phase){
            if((++reads&63)==0&&Clock::now()>=deadline){
                state.wait(phase,std::memory_order_acquire);
                break;
            }
#if defined(__aarch64__)
            __builtin_arm_yield();
#else
            std::this_thread::yield();
#endif
        }
    }
    void loop(){
#if defined(__APPLE__)
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE,0);
#endif
        auto deadline=Clock::now();
        for(;;){
            await(Idle,deadline);
            // The owner may have withdrawn a late job, or posted the
            // next one. Claim the current job before reading either
            // pointer. Once claimed, it must finish on this thread.
            int expected=Ready;
            if(!state.compare_exchange_strong(expected,Running,std::memory_order_acquire)){
                if(expected==Exit)return;
                continue;
            }
            run(data);
            deadline=Clock::now()+std::chrono::microseconds(200);
            state.store(Idle,std::memory_order_release);
            state.notify_one();
        }
    }
public:
    // Keep the scheduling policy and diagnostics outside the vehicle,
    // so a batch runner can opt out without affecting a recording.
    inline static thread_local bool inlineOnly=false;
    inline static thread_local unsigned long submissions=0,reclaims=0;
    ContactWorker(){
        try{service=std::thread([this]{loop();});}
        catch(const std::system_error&){ /* Use the inline material pass. */ }
    }
    ContactWorker(const ContactWorker&)=delete;
    ContactWorker& operator=(const ContactWorker&)=delete;
    ~ContactWorker(){
        if(!service.joinable())return;
        state.store(Exit,std::memory_order_release);
        state.notify_one();service.join();
    }
    template<class Job> bool post(Job& job){
        if(!service.joinable())return false;
        ++submissions;
        run=[](void* p){(*static_cast<Job*>(p))();};
        data=&job;
        state.store(Ready,std::memory_order_release);
        state.notify_one();
        return true;
    }
    // Returns false if the helper has not started yet. The caller
    // must use the ordinary serial path in that case. A delayed
    // thread may pick up the next job as soon as it wakes up.
    [[nodiscard]] bool finish(){
        int phase=state.load(std::memory_order_acquire);
        if(phase==Idle)return true;
        if(phase==Ready){
            if(state.compare_exchange_strong(phase,Idle,std::memory_order_acq_rel)){
                ++reclaims;
                return false;
            }
            if(phase==Idle)return true;
        }
        await(Running,Clock::now()+std::chrono::microseconds(70));
        return true;
    }
};
} // namespace pg::detail
