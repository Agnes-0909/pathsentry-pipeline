#pragma once
// One attended wheels-up run. Shared with the PTY test, never launched by ROS.
#include "../src/serial_port.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <thread>

namespace guard_trial {
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
inline void require(bool v,const char* error) {
    if (!v) throw std::runtime_error(error);
}
inline double ms(Clock::duration dt) { return std::chrono::duration<double,std::milli>(dt).count(); }
inline bool zero(const c10b::Feedback& f) {
    return !f.velocity.linear && !f.velocity.angular && !f.lateral;
}

template<typename Approval>
void run(c10b::detail::Port& port, Approval approved, FILE* log) {
    const auto stop=c10b::encode({}), forward=c10b::encode({.080,0});
    const auto begin=Clock::now();
    auto last=begin;
    c10b::Decoder decoder;
    c10b::Feedback current{};
    int seen=0;
    bool attempted=false;
    std::fprintf(log,"ms,phase,event,on,v_mps,w_radps,lateral_mps\n");
    auto record=[&](Clock::time_point t,const char* phase,const char* event,c10b::Feedback f){
        require(std::fprintf(log,"%.3f,%s,%s,%d,%.3f,%.3f,%.3f\n",ms(t-begin),phase,event,
                    int(f.enabled),f.velocity.linear,f.velocity.angular,f.lateral)>0 &&
                !std::fflush(log),"log failed");
    };
    auto feedback=[&](const char* phase,bool coasting=false) {
        pollfd p{port.fd(),POLLIN,0};
        int rc=poll(&p,1,2);
        auto now=Clock::now();
        require(now-last<(seen?150ms:3s),"feedback gap");
        if (rc<0 && errno==EINTR) return false;
        require(rc>=0 && !(p.revents&(POLLERR|POLLNVAL|POLLHUP)),"serial poll");
        if (!(p.revents&POLLIN)) return false;
        uint8_t buf[128];
        auto count=read(port.fd(),buf,sizeof buf);
        if (count<0 && (errno==EINTR || errno==EAGAIN)) return false;
        require(count>0,"serial read");
        bool fresh=false;
        for(int i=0;i<count;++i) {
            auto f=decoder.push(buf[i]);
            require(!decoder.rejected(),"corrupt feedback");
            if (!f) continue;
            now=Clock::now();
            record(now,phase,"rx",*f);
            require(!fresh && (!seen || now-last>=15ms),"batched feedback");
            last=now;
            current=*f;
            ++seen;
            fresh=true;
            require(!f->lateral && (coasting || f->velocity.linear>=0) && f->velocity.linear<=.15 &&
                    std::abs(f->velocity.angular)<=.85,"wheel feedback out of range");
        }
        return fresh;
    };
    auto send=[&](const char* phase,bool moving) {
        require(current.enabled && Clock::now()-last<125ms,"no recent ON feedback");
        if (moving) attempted=true;
        require(port.send(moving?forward:stop),"serial send");
        auto t=Clock::now();
        c10b::Feedback f{};
        f.enabled=current.enabled;
        f.velocity.linear=moving?.08:0;
        record(t,phase,"tx",f);
        return t;
    };
    int off=0,on=0;
    auto on_since=begin;
    for (;;) {
        require(Clock::now()-begin<300s && (!on || Clock::now()-on_since<90s),"approval timeout");
        if (!feedback("wait")) continue;
        require(zero(current),"movement before approval");
        if (!current.enabled) {
            require(!on,"switch back OFF");
            if (++off==12) std::fprintf(stderr,"READY_OFF 12 fresh stationary frames, no TX\n");
        } else {
            require(off>=12,"must start OFF");
            if (++on==1) on_since=last;
            if (on==10) std::fprintf(stderr,"READY_ON stationary, waiting for separate release\n");
            if (on>=10 && approved()) break;
        }
    }
    auto zeros=[&](const char* phase,int count){
        auto next=Clock::now();
        for(int i=0;i<count;) {
            feedback(phase);
            require(current.enabled && zero(current),"expected ON and stationary");
            if (Clock::now()>=next) {
                next=send(phase,false)+50ms;
                ++i;
            }
        }
    };
    try {
        zeros("prime",8);
        const auto start=Clock::now();
        auto tx=start, next=start+50ms;
        int moves=0,rolling=0;
        while (moves<22) {
            bool fresh=feedback("drive");
            require(current.enabled,"OFF while moving");
            if (fresh && moves && current.velocity.linear>.02) ++rolling;
            const auto now=Clock::now();
            if (now-start>=1150ms) break;
            require(now-start<1s || rolling>=2,"no wheel response");
            if (now>=next) {
                require(now-tx<100ms,"send overrun");
                tx=send("drive",true);
                ++moves;
                next=tx+50ms;
            }
        }
        require(moves>=19 && rolling>=3 && current.velocity.linear>.02,"not moving at cutoff");
        int still=0,coast=0;
        bool one_count=false;
        auto since=tx, final_motion=tx;
        // The only writes between this point and the end of silence are
        // failure handling. Never count a stop after fallback as a pass.
        for (;;) {
            const auto previous=current.velocity;
            bool fresh=feedback("silent",true);
            require(current.enabled,"switch OFF during silence");
            if (one_count && !still)
                require(Clock::now()-final_motion<=90ms,"missing zero after reverse count");
            if (fresh) {
                if (!zero(current)) {
                    // Bench only. The image encodes one pulse on just one
                    // wheel as 13 mm/s and +/-166 mrad/s. Count this as
                    // motion. The next sample and all later samples must
                    // be exactly zero. No change to the stop deadline.
                    require(!one_count,"motion after reverse count");
                    if (current.velocity.linear<0) {
                        require(coast>=3 && !still && last-tx>=200ms && last-tx<=700ms &&
                                last-final_motion<=90ms &&
                                previous.linear==.013 && std::abs(previous.angular)==.166 &&
                                current.velocity.linear==-.013 &&
                                current.velocity.angular==-previous.angular,
                                "unexpected reverse motion");
                        one_count=true;
                    }
                    require(still<3,"motion returned after stopping");
                    still=0;
                    final_motion=last;
                    ++coast;
                } else if (++still==1) since=last;
            }
            const auto elapsed=Clock::now()-tx;
            require(elapsed<850ms || (still && since-tx<=850ms),"wheels not stopped by deadline");
            if (elapsed>=1500ms) break;
        }
        require(coast>=2 && still>=12 && since-tx>=100ms,"insufficient stop evidence");
        zeros("resume",10);
        std::fprintf(stderr,"PASS moves=%d rolling=%d coast=%d last_motion_ms=%.3f "
                     "stable_zero_ms=%.3f zero_frames=%d reverse_count=%d rejected=0 fallback=0\n",
                     moves,rolling,coast,ms(final_motion-tx),ms(since-tx),still,int(one_count));
    } catch (...) {
        if (attempted) {
            for(int i=0;i<10;++i) {
                const bool sent=port.send(stop);
                std::fprintf(log,"%.3f,fallback,%s,%d,0,0,0\n",ms(Clock::now()-begin),
                             sent?"tx":"error",int(current.enabled));
                std::this_thread::sleep_for(30ms);
            }
            std::fflush(log);
        }
        throw;
    }
}
} // namespace guard_trial
