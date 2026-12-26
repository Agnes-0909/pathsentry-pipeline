// Never open a board. Check every command on a fresh private pseudo-terminal.
#include "guard_trial.hpp"
#include <pty.h>
#include <sys/wait.h>
#include <signal.h>
#include <array>
#include <cstring>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
enum class Case { normal, already_on, no_consent, stuck, silent, corrupt, no_motion, off, overspeed,
                  observed, repeated, larger, wrong_wheel, forward_again, reverse_drive };
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }

void exercise(Case c) {
    int master,slave;
    char name[128]{};
    check(!openpty(&master,&slave,name,nullptr,nullptr),"openpty");
    c10b::detail::Port port;
    port.open(name);
    close(slave);
    const pid_t pid=fork();
    check(pid>=0,"fork");
    if (!pid) {
        close(master);
        auto* log=std::fopen("/dev/null","w");
        if (!log) _exit(3);
        try {
            guard_trial::run(port,[&](){return c!=Case::no_consent;},log);
            _exit(0);
        } catch (const std::exception& e) {
            std::fprintf(stderr,"Expected rejection in case %d: %s\n",int(c),e.what());
            _exit(1);
        }
    }
    // Keep the slave open in this process until the final command is read.
    auto start=Clock::now(), next=start, first=start, last=start, resume=start;
    int status=-1, ticks=0, zeros=0, moves=0, after=0, decel=0;
    c10b::Command bytes{};
    int used=0;
    bool good=true, exited=false;
    while (Clock::now()-start<8s) {
        const auto now=Clock::now();
        if (now>=next) {
            next=now+55ms;
            bool on=c==Case::already_on || ticks>=14;
            if (moves>=5 && c==Case::off) on=false;
            // The simulated wheels stop only after commands cease for 450 ms.
            const bool moving=moves>=3 && c!=Case::no_motion &&
                              (c==Case::stuck || now-last<450ms);
            std::array<unsigned char,24> f{0x7b};
            f[1]=on?0:1;
            f[3]=moving ? (c==Case::overspeed ? 180 : 80) : 0;
            auto motion=[&](int v,int w) {
                f[2]=uint16_t(v)>>8; f[3]=uint8_t(v);
                f[6]=uint16_t(w)>>8; f[7]=uint8_t(w);
            };
            if (moving && c==Case::reverse_drive) motion(-13,-166);
            if (c>=Case::observed && c<Case::reverse_drive && moves && now-last>=90ms) {
                // Reproduce the measured deceleration, including the two
                // adjacent, opposite counts. Later frames are synthetic.
                ++decel;
                if (decel<=2) motion(80,0);
                else if (decel==3) motion(53,0);
                else if (decel==4) motion(13,166);
                else if (decel==5 || c==Case::repeated) {
                    if (c==Case::larger) motion(-26,-333);
                    else motion(-13,c==Case::wrong_wheel ? 166 : -166);
                } else if (c==Case::forward_again) motion(13,166);
                else motion(0,0);
            }
            for (int j=0;j<22;++j) f[22]^=f[j];
            f[23]=0x7d;
            if (c==Case::corrupt && moves>=4) f[22]^=1;
            if (!(c==Case::silent && moves>=4))
                good &= write(master,f.data(),f.size())==ssize_t(f.size());
            ++ticks;
        }
        pollfd p{master,POLLIN,0};
        if (poll(&p,1,3)>0 && (p.revents&POLLIN)) {
            auto n=read(master,bytes.data()+used,bytes.size()-used);
            if (n<=0) { good=false; break; }
            used+=int(n);
            if (used==int(bytes.size())) {
                used=0;
                if (bytes==c10b::encode({})) {
                    if (!moves) ++zeros;
                    else if (!after++) resume=Clock::now();
                } else {
                    good &= bytes==c10b::encode({.08,0}) && after==0 && zeros>=6 && ticks>=24;
                    if (!moves++) first=Clock::now();
                    last=Clock::now();
                    good &= moves<=22 && last-first<1150ms;
                }
            }
        } else if (waitpid(pid,&status,WNOHANG)==pid) { exited=true; break; }
        if (c==Case::no_consent && now-start>2s) {
            good &= !moves && !zeros;
            kill(pid,SIGTERM);
            waitpid(pid,&status,0);
            exited=WIFSIGNALED(status) && WTERMSIG(status)==SIGTERM;
            break;
        }
    }
    if (!exited) { kill(pid,SIGKILL); waitpid(pid,nullptr,0); }
    close(master);
    check(exited && good && !used,"invalid wire sequence or timeout");
    if (c==Case::no_consent) return;
    const bool success=c==Case::normal || c==Case::observed;
    check(WIFEXITED(status) && WEXITSTATUS(status)==(success?0:1),"unexpected exit");
    if (c==Case::already_on) check(!moves && !zeros,"sent before OFF");
    else if (success)
        check(moves>=19 && after>=8 && resume-last>=1450ms,"no true silence or no zero recovery");
    else check(moves && after>=4 && resume-last<1050ms,"missing fallback");
    std::fprintf(stderr,"case=%d pre=%d moves=%d final=%d\n",int(c),zeros,moves,after);
}
}
int main() try {
    for(auto c:{Case::observed,Case::repeated,Case::larger,Case::wrong_wheel,Case::forward_again,
                Case::reverse_drive,Case::normal,Case::already_on,Case::no_consent,Case::stuck,
                Case::silent,Case::corrupt,Case::no_motion,Case::off,Case::overspeed}) exercise(c);
    std::puts("PASS 15 private PTY cases, no hardware");
    return 0;
} catch(const std::exception& e) { std::fprintf(stderr,"FAIL %s\n",e.what()); return 1; }
