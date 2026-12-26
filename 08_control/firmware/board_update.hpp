#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <cstdio>
#include <vector>

// STM32 AN3155. The only real transport pins both 256 KiB images by SHA256.
// No command to mass erase, change option bytes, or change read protection.
namespace guard_update {
using Bytes=std::vector<uint8_t>;
struct UnsafeSwitch : std::runtime_error { using std::runtime_error::runtime_error; };
constexpr uint32_t start=0x08000000;
constexpr size_t capacity=262144, page_size=2048;
constexpr std::array<uint8_t,4> order{38,4,8,10};
inline void require(bool valid,const char *why) {
    if (!valid) throw std::runtime_error(why);
}
inline void validate(const Bytes& before,const Bytes& after) {
    require(before.size()==capacity && after.size()==capacity,"capacity");
    for(size_t i=0;i<capacity;++i) {
        if (i>=0x13000 && i<0x13800) require(before[i]==255,"page in use");
        if(before[i]==after[i]) continue;
        require((i>=0x22e2 && i<0x22e6) || (i>=0x41bc && i<0x41c0) ||
                (i>=0x559a && i<0x55a2) || (i>=0x13000 && i<0x13800),"unapproved change");
    }
}

template<class Wire> class Loader {
    Wire& port;
    void ack() { require(port.receive(1)[0]==0x79,"ROM NACK"); }
    void request(const Bytes& cmd) { port.send(cmd); ack(); }
    Bytes info(uint8_t op) {
        request({op,uint8_t(255-op)});
        auto size=port.receive(1)[0]+1;
        require(size<=32,"ROM length");
        auto b=port.receive(size);
        ack();
        return b;
    }
    void packet(Bytes b) {
        uint8_t x=0;
        for(auto v:b) x^=v;
        b.push_back(x);
        request(b);
    }
    void at(uint32_t address) {
        packet({uint8_t(address>>24),uint8_t(address>>16),uint8_t(address>>8),uint8_t(address)});
    }
    Bytes read(uint32_t address,size_t n) {
        require((address==0x1ffff7e0 && n==2) ||
                (address>=start && address<start+capacity && n==256 &&
                 address%256==0),"read bounds");
        request({0x11,0xee});
        at(address);
        request({uint8_t(n-1),uint8_t(256-n)});
        return port.receive(n);
    }
public:
    explicit Loader(Wire& link):port(link){}
    void connect() {
        port.boot();
        request({0x7f});
        require(info(0)==Bytes{0x22,0,1,2,0x11,0x21,0x31,0x43,0x63,0x73,0x82,0x92},"ROM revision");
        require(info(2)==Bytes{4,0x14} && read(0x1ffff7e0,2)==Bytes{0,1},"part ID/size");
    }
    Bytes region(size_t base=0,size_t size=capacity) {
        Bytes b;
        b.reserve(size);
        for(size_t pos=base;pos<base+size;pos+=256) {
            auto row=read(start+pos,256);
            b.insert(b.end(),row.begin(),row.end());
        }
        return b;
    }
    void program(uint8_t p,const Bytes& image) {
        require(std::find(order.begin(),order.end(),p)!=order.end() && image.size()==capacity,
                "out of scope page");
        const size_t i=p*page_size;
        Bytes slice(image.begin()+i,image.begin()+i+page_size);
        if (region(i,page_size)==slice) return;
        request({0x43,0xbc});
        request({0,p,p});
        require(region(i,page_size)==Bytes(page_size,255),"erase verification");
        for(size_t j=0;j<page_size;j+=256) {
            auto first=slice.begin()+j;
            if (std::all_of(first,first+256,[](uint8_t x){return x==255;})) continue;
            request({0x31,0xce});
            at(start+i+j);
            Bytes b{255};
            b.insert(b.end(),first,first+256);
            packet(b);
        }
        require(region(i,page_size)==slice,"page verification");
    }
};

template<class Wire,class Backup>
bool update(Wire& port,const Bytes& old,const Bytes& next,Backup backup) {
    validate(old,next);
    port.off();
    Loader<Wire> rom(port);
    try {
        rom.connect();
        auto current=rom.region();
        require(current==old,"live firmware differs from verified backup");
        backup(current);
    } catch(...) {
        port.restart();
        throw;
    }
    try {
        for(auto p:order) rom.program(p,next);
        require(rom.region()==next,"full verify");
        std::puts("PASS candidate 256 KiB full comparison before reboot");
        port.restart();
        return true;
    } catch(const UnsafeSwitch&) {
        // A human moved the switch after reboot. Never start another write.
        throw;
    } catch(const std::exception& error) {
        // Remain on the same open, exclusive descriptor. Do not write a
        // different board after a USB disconnect. Never start a partial image.
        port.failure(error.what());
        rom.connect();
        for(auto it=order.rbegin();it!=order.rend();++it) rom.program(*it,old);
        require(rom.region()==old,"failed restore verification");
        std::puts("PASS original 256 KiB full comparison before reboot");
        port.restart();
        return false;
    }
}
} // namespace guard_update
