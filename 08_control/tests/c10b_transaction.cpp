// Fault injection with a memory-only STM32 protocol simulator. No port type.
#include "../firmware/board_update.hpp"
#include "../firmware/off_startup.hpp"
#include <algorithm>
#include <cstdio>
#include <string>
using namespace guard_update;

namespace {
struct VirtualRom {
    Bytes flash;
    std::vector<unsigned> erased;
    int stage=0, op=0, boots=0, bad_write=-1, writes=0;
    bool fail_start=false, wrong_id=false, on=false;
    size_t address=0;
    Bytes response;
    explicit VirtualRom(Bytes before):flash(std::move(before)) {}
    void failure(const char*) {}
    void off() { require(!on,"ON"); }
    void boot() { ++boots; stage=0; response.clear(); }
    void restart() {
        if (fail_start) {
            fail_start=false;
            throw std::runtime_error("boot failure");
        }
    }
    void send(Bytes b) {
        require(response.empty() && !b.empty(),"empty or out-of-order tx");
        response={0x79};
        if (stage==0) {
            if (b==Bytes{0x7f}) return;
            require(b.size()==2 && (b[0]^b[1])==255,"command encoding");
            op=b[0];
            if (op==0) response={0x79,11,0x22,0,1,2,0x11,0x21,0x31,0x43,0x63,0x73,0x82,0x92,0x79};
            else if (op==2) response={0x79,1,4,uint8_t(wrong_id?0:0x14),0x79};
            else { require(op==0x11||op==0x31||op==0x43,"unexpected operation"); stage=1; }
        } else if (op==0x43) {
            require(b.size()==3 && b[0]==0 && b[1]==b[2],"page erase only");
            erased.push_back(b[1]);
            size_t start=size_t(b[1])*2048;
            require(start+2048<=flash.size(),"page range");
            std::fill_n(flash.begin()+start,2048,0xff);
            stage=0;
        } else if (stage==1) {
            require(b.size()==5 && uint8_t(b[0]^b[1]^b[2]^b[3])==b[4],"address encoding");
            address=0;
            for(int i=0;i<4;++i) address=address*256+b[i];
            stage=2;
        } else if (op==0x11) {
            require(b.size()==2 && (b[0]^b[1])==255,"length encoding");
            if (address==0x1ffff7e0 && b[0]==1) response={0x79,0,1};
            else {
                const auto i=address-0x08000000;
                require(i<flash.size() && i+b[0]<flash.size(),"read address");
                response.insert(response.end(),flash.begin()+i,flash.begin()+i+b[0]+1);
            }
            stage=0;
        } else {
            require(b.size()==258 && b[0]==255 && address%256==0,"aligned write");
            uint8_t sum=0;
            for(auto v:b) sum^=v;
            require(sum==0,"checksum");
            auto i=address-0x08000000;
            require(i<flash.size() && i+256<=flash.size(),"write range");
            std::copy_n(b.begin()+1,256,flash.begin()+i);
            if (writes++==bad_write) response={0x1f};
            stage=0;
        }
    }
    Bytes receive(size_t n) {
        require(n<=response.size(),"short response");
        Bytes out(response.begin(),response.begin()+n);
        response.erase(response.begin(),response.begin()+n);
        return out;
    }
};

void test() {
    // The first power-on frame sometimes lacks byte 0. Its checksum is
    // itself 0x7b, which the streaming decoder sees as a false header.
    Bytes frame{123,1,0,0,0,0,0,0,255,255,0,1,255,255,0,0,0,0,0,0,0,0,123,125};
    auto replay=[&](Bytes prefix, bool reboot, Bytes next) {
        StartupSync sync(reboot);
        c10b::Decoder parser;
        int count=0;
        prefix.insert(prefix.end(),next.begin(),next.end());
        try {
            for (auto v : prefix) {
                if (sync.consume(v)) continue;
                auto f=parser.push(v);
                if (parser.rejected()) return -1;
                if (f) {
                    if (f->enabled || f->velocity.linear || f->velocity.angular || f->lateral)
                        return -1;
                    ++count;
                }
            }
        } catch (const std::exception&) { return -1; }
        return count;
    };
    Bytes tail(frame.begin()+1,frame.end());
    require(replay(tail,true,frame)==1 && replay(frame,true,frame)==2 &&
            replay(tail,false,frame)==-1,"initial fragment alignment");
    for (auto &v:tail) {
        v^=1;
        require(replay(tail,true,frame)==-1,"wrong startup fragment");
        v^=1;
    }
    auto bad=frame;
    bad[22]^=1;
    require(replay(tail,true,bad)==-1 && replay(frame,true,bad)==-1,"corrupt full frame");
    bad=frame;
    bad[1]=0;
    bad[22]^=1;
    require(replay(tail,true,bad)==-1 && replay(bad,true,frame)==-1,"unexpected switch");
    Bytes old(262144,0xff);
    for (size_t i=0;i<0x13000;++i) old[i]=uint8_t(i);
    Bytes next=old;
    for (auto i:{0x22e2,0x41bc,0x559a,0x13000}) next[i]^=7;
    auto install=[&](VirtualRom& hw){
        return update(hw,old,next,[&](const Bytes& saved){require(saved==old && hw.erased.empty(),"backup first");});
    };
    VirtualRom good(old);
    require(install(good) && good.flash==next &&
            good.erased==std::vector<unsigned>{38,4,8,10},"ordered flash");
    for(int fault=0;fault<5;++fault) {
        VirtualRom hw(old);
        if (fault==0) hw.on=true;
        if (fault==1) hw.wrong_id=true;
        if (fault==2) hw.flash[0x10001]^=1;
        if (fault==3) next[123]^=1;
        bool failed=false;
        try {
            if (fault==4) update(hw,old,next,[](const Bytes&){ throw std::runtime_error("disk"); });
            else install(hw);
        } catch (const std::exception&) { failed=true; }
        if (fault==3) next[123]^=1;
        require(failed && hw.erased.empty(),"preflight did not reject");
    }
    for (int fault=0;fault<=good.writes;++fault) {
        VirtualRom hw(old);
        hw.bad_write=fault==good.writes ? -1 : fault;
        hw.fail_start=fault==good.writes;
        require(!install(hw) && hw.flash==old,"rollback on NACK or boot failure");
    }
    std::puts("PASS offline transaction: OFF, ID, image, range, backup, all write NACKs, startup and rollback");
}
}
int main() try { test(); return 0; }
catch (const std::exception& e) { std::fprintf(stderr,"FAIL %s\n",e.what()); return 1; }
