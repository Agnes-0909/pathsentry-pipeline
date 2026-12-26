// X5 only. A single-use, supervised wheels-up test. No ROS subscriptions.
// The ON transition cannot itself authorize movement. Require a fresh
// SIGUSR1 while READY_ON. Never reconnect, change port or repeat the run.
#include "guard_trial.hpp"
#include <csignal>
#include <fstream>

namespace {
using namespace guard_trial;
volatile std::sig_atomic_t ready=0, released=0;
void release(int) { if (ready) released=1; }

void identify(const char* field,const char* expected) {
    std::ifstream in(std::string("/sys/class/tty/ttyACM0/device/../")+field);
    std::string value;
    require((in>>value) && value==expected,"wrong USB device");
}

void confirm_off(c10b::detail::Port& port) {
    c10b::Decoder decoder;
    auto start=Clock::now(), last=start;
    int off=0;
    std::fprintf(stderr,"WAIT_OFF receive only\n");
    while (Clock::now()-start<180s) {
        pollfd p{port.fd(),POLLIN,0};
        int rc=poll(&p,1,100);
        if (rc<0 && errno==EINTR) continue;
        require(rc>=0 && !(p.revents&(POLLERR|POLLNVAL|POLLHUP)) &&
                Clock::now()-last<500ms,"no post-run feedback");
        if (!(p.revents&POLLIN)) continue;
        uint8_t buf[128];
        auto n=read(port.fd(),buf,sizeof buf);
        require(n>0,"post-run read");
        for (int i=0;i<n;++i) {
            auto f=decoder.push(buf[i]);
            require(!decoder.rejected(),"post-run corrupt feedback");
            if (!f) continue;
            auto now=Clock::now();
            if (now-last>=150ms || now-last<15ms) off=0;
            last=now;
            if (!f->enabled && zero(*f)) ++off;
            else off=0;
        }
        if (off>=12) {
            std::fprintf(stderr,"CONFIRMED_OFF 12 stationary frames\n");
            return;
        }
    }
    throw std::runtime_error("OFF not confirmed");
}
}
int main(int argc,char** argv) try {
    require(argc==2 && std::string(argv[1])=="--attended-wheels-up-once",
            "attended wheels-up mode only");
    require(std::signal(SIGUSR1,release)!=SIG_ERR,"signal");
    identify("idVendor","1a86");
    identify("idProduct","55d4");
    identify("serial","0002");
    FILE* log=std::fopen("wire.csv","wx");
    require(log,"new private run directory required");
    c10b::detail::Port port;
    port.open("/dev/ttyACM0");
    int result=0;
    try {
        run(port,[](){ ready=1; return released!=0; },log);
    } catch(const std::exception& e) {
        std::fprintf(stderr,"FAIL %s. Switch OFF. No retry.\n",e.what());
        result=1;
    }
    ready=0;
    bool saved=std::fclose(log)==0;
    confirm_off(port);
    require(saved,"log close");
    return result;
} catch(const std::exception& e) {
    std::fprintf(stderr,"STOP %s. Keep motor OFF.\n",e.what());
    return 2;
}
