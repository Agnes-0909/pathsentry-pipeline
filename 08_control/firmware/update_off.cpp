// X5 Linux, opt-in only. This tool cannot send motor commands. It will only
// program the exact, simulated image on the original USB adapter and firmware.
#include "board_update.hpp"
#include "off_startup.hpp"
#include "../src/serial_port.hpp"
#include <openssl/sha.h>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>
#include <sys/stat.h>

namespace {
using namespace guard_update;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
constexpr char original[]="736fa0e34407fe3b1326f5563500bd07261f3e083130ed7ac7b8215247dabef5";
constexpr char candidate[]="9124bd5d57cc67bc67d7b584323f62ac4bd8f1c73eb6ef6adcf34525b9133ae7";
Bytes pinned(const char *path,const char *expected) {
    std::ifstream in(path,std::ios::binary | std::ios::ate);
    Bytes bytes(capacity);
    require(in && in.tellg()==std::streamoff(bytes.size()) &&
            in.seekg(0).read(reinterpret_cast<char*>(bytes.data()),bytes.size()),"image size or read");
    unsigned char digest[SHA256_DIGEST_LENGTH];
    require(SHA256(bytes.data(),bytes.size(),digest)!=nullptr,"digest");
    char text[65];
    for(size_t i=0;i<32;++i) std::snprintf(text+2*i,3,"%02x",digest[i]);
    require(std::string(text)==expected,"unapproved image");
    return bytes;
}
void save(const char *name,const Bytes& data) {
    int fd=open(name,O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
    require(fd>=0,"expected new backup file or lock");
    bool ok=write(fd,data.data(),data.size())==ssize_t(data.size()) && fsync(fd)==0;
    require(close(fd)==0 && ok,"backup write");
    fd=open(".",O_DIRECTORY|O_RDONLY);
    require(fd>=0 && fsync(fd)==0 && close(fd)==0,"directory sync");
}

class Usb {
    c10b::detail::Port port;
    void line(int bit,bool high) {
        require(ioctl(port.fd(),high?TIOCMBIS:TIOCMBIC,&bit)==0,"DTR/RTS");
    }
    void configure(bool loader) {
        termios t{};
        require(tcgetattr(port.fd(),&t)==0,"termios");
        t.c_cflag &= ~(PARENB|PARODD|CSIZE|CSTOPB|CRTSCTS);
        t.c_cflag |= CS8 | (loader ? PARENB : 0);
        if (loader) t.c_iflag |= INPCK;
        else t.c_iflag &= ~INPCK;
        require(cfsetspeed(&t,loader?B57600:B115200)==0 &&
                tcsetattr(port.fd(),TCSANOW,&t)==0 && tcflush(port.fd(),TCIFLUSH)==0,"serial config");
    }
    void wait_io(short events,Clock::time_point end) {
        auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(end-Clock::now()).count();
        pollfd p{port.fd(),events,0};
        require(ms>0 && poll(&p,1,int(ms))==1 && !(p.revents&(POLLERR|POLLHUP|POLLNVAL)) &&
                (p.revents&events),"port error/timeout");
    }
public:
    Usb() {
        auto identify=[](const char *field,const char *expected) {
            std::ifstream in(std::string("/sys/class/tty/ttyACM0/device/../")+field);
            std::string value;
            require((in>>value) && value==expected,"USB identity mismatch");
        };
        identify("idVendor","1a86");
        identify("idProduct","55d4");
        identify("serial","0002");
        port.open("/dev/ttyACM0");
    }
    void off(bool reboot=false) {
        c10b::Decoder decoder;
        StartupSync sync(reboot);
        unsigned recorded=0;
        int n=0;
        auto first=Clock::now(),last=first;
        while(n<36) {
            wait_io(POLLIN,n?last+200ms:first+6s);
            uint8_t buf[256];
            auto count=read(port.fd(),buf,sizeof buf);
            require(count>0,"status read");
            for(int i=0;i<count;++i) {
                if(reboot && recorded<47) {
                    std::printf("%02x",buf[i]);
                    if(++recorded==47) std::puts("");
                }
                if (sync.consume(buf[i])) continue;
                auto frame=decoder.push(buf[i]);
                require(!decoder.rejected(),"corrupt feedback");
                if(!frame) continue;
                if(frame->enabled || frame->velocity.linear!=0 || frame->velocity.angular!=0 ||
                   frame->lateral!=0) throw UnsafeSwitch("physical OFF and standstill required");
                last=Clock::now();
                ++n;
            }
            require(Clock::now()-first<10s,"preflight timeout");
        }
        if (sync.aligned_fragment()) std::puts("Recognized first OFF suffix, excluded from count");
        std::printf("PASS %d fresh stationary OFF frames\n",n);
    }
    void boot() {
        line(TIOCM_DTR,false);
        line(TIOCM_RTS,true);
        std::this_thread::sleep_for(250ms);
        configure(true);
        line(TIOCM_DTR,true);
        std::this_thread::sleep_for(550ms);
        int n=0;
        require(ioctl(port.fd(),FIONREAD,&n)==0 && !n,"boot not quiet");
    }
    void restart() {
        line(TIOCM_RTS,true);
        line(TIOCM_DTR,false);
        std::this_thread::sleep_for(160ms);
        configure(false);
        line(TIOCM_RTS,false);
        off(true);
    }
    void send(const Bytes& data) {
        auto until=Clock::now()+1500ms;
        for(size_t i=0;i<data.size();) {
            wait_io(POLLOUT,until);
            auto n=write(port.fd(),data.data()+i,data.size()-i);
            require(n>0,"ROM write failed");
            i+=n;
        }
    }
    Bytes receive(size_t count) {
        Bytes data(count);
        auto until=Clock::now()+2000ms;
        for(size_t i=0;i<count;) {
            wait_io(POLLIN,until);
            auto n=read(port.fd(),data.data()+i,count-i);
            require(n>0,"ROM read failed");
            i+=n;
        }
        return data;
    }
    void failure(const char *why) {
        std::fprintf(stderr,"FAIL %s, attempting verified restore to previous firmware\n",why);
    }
};
}
int main(int argc,char** argv) try {
    std::setvbuf(stdout,nullptr,_IONBF,0);
    require(argc==2,"requires explicit mode");
    const std::string mode=argv[1];
    const auto old=pinned("pre.bin",original),next=pinned("candidate.bin",candidate);
    validate(old,next);
    if (mode=="--files-only") { std::puts("PASS pinned images without opening port"); return 0; }
    require(mode=="--attended-install-off","unsupported mode");
    save("started.lock",{1});
    Usb port;
    bool ok=update(port,old,next,[](const Bytes& bytes) {
        save("live-backup.bin",bytes);
        require(pinned("live-backup.bin",original)==bytes,"backup reread");
        std::puts("PASS full live readback, ROM and backup. Updating pages 38, 4, 8, 10.");
    });
    if (!ok) { std::puts("RESTORED prior firmware, full verification passed"); return 3; }
    std::puts("PASS installed, full 256 KiB comparison and OFF startup");
    return 0;
} catch(const std::exception& e) {
    std::fprintf(stderr,"STOP %s. Keep power stable and motor OFF. No automatic retry.\n",e.what());
    return 2;
}
