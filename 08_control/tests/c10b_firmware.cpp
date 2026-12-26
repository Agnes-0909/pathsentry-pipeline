// Offline only. This executable has no serial transport or firmware writer.
#include <c10b/protocol.hpp>
#include "serial_guard.h"
#include <unicorn/unicorn.h>
#ifdef __APPLE__
#include <CommonCrypto/CommonDigest.h>
#else
#include <openssl/sha.h>
#endif
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void check(bool ok, const char *why) {
    if (!ok) throw std::runtime_error(why);
}
void checked(uc_err e) {
    if (e != UC_ERR_OK) throw std::runtime_error(uc_strerror(e));
}

std::vector<uint8_t> read_image(const char *path, bool baseline = true) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    check(in && in.tellg() == 0x40000, "expected a 256 KiB C10B readback");
    std::vector<uint8_t> bytes(0x40000);
    check(bool(in.seekg(0).read(reinterpret_cast<char *>(bytes.data()), bytes.size())), "read");
    uint8_t digest[32];
#ifdef __APPLE__
    CC_SHA256(bytes.data(), static_cast<CC_LONG>(bytes.size()), digest);
#else
    SHA256(bytes.data(), bytes.size(), digest);
#endif
    char hex[65];
    for (size_t i=0; i<32; ++i) std::snprintf(hex+2*i, 3, "%02x", digest[i]);
    if (!baseline) std::printf("offline replay image %s\n",hex);
    check(!baseline || std::string(hex) == "736fa0e34407fe3b1326f5563500bd07261f3e083130ed7ac7b8215247dabef5",
          "unknown firmware, refusing to use revision-specific addresses");
    return bytes;
}

class Board {
    static constexpr uint32_t sp = 0x20003b60, done = 0x0803ff00;
    static constexpr uint32_t key = 0x42220134, supply = 0x2000002c;
    static constexpr uint32_t uart = 0x40013800, timer = 0x40000c00;
    static constexpr uint32_t vx = 0x200000b0, steer = 0x200000b4;
    std::unique_ptr<uc_engine, decltype(&uc_close)> owner{nullptr, &uc_close};
    uc_engine *cpu = nullptr;
    bool guarded;
    serial_guard guard{};
    bool accepted = false;
    static void valid_packet(uc_engine *, uint64_t, uint32_t, void *opaque) {
        static_cast<Board *>(opaque)->accepted = true;
    }

    template<class T> T read(uint32_t address) const {
        T value{};
        checked(uc_mem_read(cpu, address, &value, sizeof value));
        return value;
    }
    template<class T> void write(uint32_t address, T value) {
        checked(uc_mem_write(cpu, address, &value, sizeof value));
    }
    uint32_t reg(int r) const {
        uint32_t value;
        checked(uc_reg_read(cpu, r, &value));
        return value;
    }
    void set(int r, uint32_t value) { checked(uc_reg_write(cpu, r, &value)); }
    void run(uint32_t start, uint32_t end) {
        const auto err = uc_emu_start(cpu, start | 1u, end, 0, 200000);
        if (err || reg(UC_ARM_REG_PC) != end) {
            std::fprintf(stderr, "start=%08x pc=%08x end=%08x\n", start, reg(UC_ARM_REG_PC), end);
            checked(err);
            throw std::runtime_error("unexpected execution path");
        }
    }
    bool checked_timer = false;
    static void after_turn_off(uc_engine *cpu, uint64_t, uint32_t, void *opaque) noexcept {
        auto &board = *static_cast<Board *>(opaque);
        try {
            board.inhibit();
            board.checked_timer = true;
        } catch (...) {
            uc_emu_stop(cpu);
        }
    }
    void inhibit() {
        // After Turn_Off, only add an inhibit. The ROM still selects and writes PWM.
        if (!serial_guard_tick(&guard, read<uint32_t>(key)!=0, reg(UC_ARM_REG_R0)!=0)) {
            set(UC_ARM_REG_R0, 1);
            write(vx, 0.f);
            write(steer, 0.f);
            write(0x2000082c, 0.f); // MotorA/B.Target
            write(0x2000083c, 0.f);
            write(0x20000214, std::array<float,6>{}); // both PI histories
            write(0x20000844, std::array<float,20>{}); // two moving averages
        }
    }
    void call(uint32_t handler) {
        set(UC_ARM_REG_SP, sp);
        set(UC_ARM_REG_LR, done|1);
        checked_timer = false;
        run(handler, done);
        if (guarded && handler == 0x0800549c) check(checked_timer, "guard not invoked");
        check(reg(UC_ARM_REG_SP)==sp, "unbalanced interrupt stack");
    }
public:
    Board(const std::vector<uint8_t> &image, bool with_guard) : guarded(with_guard) {
        checked(uc_open(UC_ARCH_ARM, uc_mode(UC_MODE_THUMB|UC_MODE_MCLASS), &cpu));
        owner.reset(cpu);
        checked(uc_mem_map(cpu, 0x08000000, image.size(), UC_PROT_READ|UC_PROT_EXEC));
        checked(uc_mem_write(cpu, 0x08000000, image.data(), image.size()));
        checked(uc_mem_map(cpu, 0x20000000, 0xc000, UC_PROT_READ|UC_PROT_WRITE));
        checked(uc_mem_map(cpu, 0x40000000, 0x30000, UC_PROT_READ|UC_PROT_WRITE));
        checked(uc_mem_map(cpu, key & ~4095u, 4096, UC_PROT_READ|UC_PROT_WRITE));
        check(read<uint32_t>(0x080000d4)==0x080041bd && read<uint32_t>(0x08000108)==0x0800549d,
              "unexpected USART1/TIM5 vectors");
        if (guarded) {
            uc_hook hook;
            checked(uc_hook_add(cpu, &hook, UC_HOOK_CODE, reinterpret_cast<void *>(valid_packet),
                                this, 0x0800427a, 0x0800427a));
            checked(uc_hook_add(cpu, &hook, UC_HOOK_CODE, reinterpret_cast<void *>(after_turn_off),
                                this, 0x080055a2, 0x080055a2));
        }
        // Only the in-memory copy. Stub menu keys, IMU, physical UART init/TX
        // and LED. TIM4/8 counters default to zero, read and cleared by the image.
        for (auto pc : {0x08002622,0x08005128,0x080028b4,0x08004050,0x08002748})
            write<uint16_t>(pc, 0x4770);
        set(UC_ARM_REG_SP, sp);
        run(0x08000130, 0x080022b8); // C runtime initialization, stop before main
        write(0x20004000, std::array<uint32_t,8>{0xffffffff,0xffffffff,0xffffffff,0xffffffff,
                                                  0xffffffff,0xffffffff,0xffffffff,0xffffffff});
        startup();
        write<uint8_t>(0x20000032, 1);  // Ackermann
        write<uint8_t>(0x200000c8, 0);  // Normal
        write<uint32_t>(0x20000034, read<uint32_t>(0x08005714));
        write<uint32_t>(0x20000038, read<uint32_t>(0x0800571c));
        write<uint16_t>(supply, 1200);
        motor(false);
    }
    void startup() {
        set(UC_ARM_REG_SP, sp);
        run(0x080022e2, 0x080022e6);
        check(reg(UC_ARM_REG_SP)==sp,"init stack");
    }
    void verify_reset() {
        check(read<std::array<uint8_t,20>>(0x20004000)==std::array<uint8_t,20>{},
              "guard SRAM not initialized");
    }
    void mode(uint8_t n) { write<uint8_t>(0x200000c8,n); }
    void remote() {
        write<uint8_t>(0x20000030,1);
        write<float>(vx,.5f);
    }
    c10b::Feedback telemetry(bool on) {
        c10b::Decoder decoder;
        auto frame = read<std::array<uint8_t,24>>(0x200007d4);
        std::optional<c10b::Feedback> out;
        for (auto x : frame) out=decoder.push(x);
        check(out && out->enabled==on,"missing or incorrect switch feedback");
        return *out;
    }
    // Supply simulated encoder counts, then pack the resulting single
    // control sample immediately instead of waiting for a tenth update.
    c10b::Feedback encoder_sample(int16_t a,int16_t b) {
        write<uint16_t>(0x40000824,uint16_t(a));
        write<uint16_t>(0x40013424,uint16_t(-b));
        ticks(1);
        call(0x08003d6c);
        return telemetry(true);
    }
    void motor(bool on) { write<uint32_t>(key, on ? 0 : 1); }
    void low_voltage() { write<uint16_t>(supply, 900); }
    void send(c10b::Command frame, int first=0, int end=11, uint32_t flags=0xe0) {
        for (int i=first;i<end;++i) {
            const auto previous = read<std::array<float,2>>(vx);
            accepted = false;
            write(uart, std::array<uint32_t,4>{flags, frame.at(i), 0, 0x202c});
            call(0x080041bc);
            // No timer runs mid-frame in this model. Roll back publication
            // unless the validated full packet also passes the guard.
            if (guarded && accepted) {
                const auto packet = read<c10b::Command>(0x20000804);
                if (!serial_guard_receive(&guard, packet.data(), packet.size())) write(vx, previous);
            }
        }
    }
    void ticks(int count) {
        while (count-- > 0) {
            write<uint32_t>(timer+0x0c, 1);
            write<uint32_t>(timer+0x10, 1);
            call(0x0800549c);
            check(reg(UC_ARM_REG_PRIMASK)==0,"interrupt mask not restored");
            check(!(read<uint16_t>(timer+0x10)&1), "missed timer update");
        }
    }
    float target() const { return read<float>(vx); }
    int servo() const { return read<uint16_t>(0x40012c34); }
    bool neutral() const {
        for (int i=0; i<4; ++i)
            if (read<uint16_t>(0x40000434+4*i)!=7200) return false;
        return servo()==1500;
    }
    void trace(const char *label) const {
        std::printf("%s v=%.3f steer=%.3f CCR=%u/%u/%u/%u servo=%d\n", label,
                    target(), read<float>(steer), read<uint16_t>(0x40000434),
                    read<uint16_t>(0x40000438), read<uint16_t>(0x4000043c),
                    read<uint16_t>(0x40000440), servo());
    }
};

void exercise(Board &b, c10b::Velocity command) {
    b.motor(false);
    b.ticks(10);
    check(b.neutral(), "OFF did not inhibit");
    b.motor(true);
    b.ticks(1);
    for (int i=0; i<3; ++i) { b.send(c10b::encode({})); b.ticks(10); }
    for (int i=0; i<10; ++i) { b.send(c10b::encode(command)); b.ticks(10); }
    b.trace("drive");
    check(!b.neutral() && std::abs(b.target()-command.linear)<1e-6, "no drive before silence");
    if (command.angular) check(b.servo()!=1500, "no steering before silence");
}

void test(const std::vector<uint8_t> &image) {
    // Offline, original firmware. Replay the first low-speed corrections from
    // short_correction and a sub-LSB input. PWM is not measured wheel angle.
    auto steering = [&](double w) {
        Board sim(image, false);
        sim.ticks(10);
        sim.motor(true);
        sim.ticks(1);
        for (int i=0; i<3; ++i) { sim.send(c10b::encode({})); sim.ticks(10); }
        for (int i=0; i<10; ++i) { sim.send(c10b::encode({.08,w})); sim.ticks(10); }
        check(std::abs(sim.target()-.080)<1e-6, "missing simulated forward target");
        std::printf("offline w=%+.7f servo=%d\n", w, sim.servo());
        return sim.servo();
    };
    const int centre = steering(0);
    check(centre==1500 && steering(.0004)==centre && steering(-.0004)==centre,
          "sub-resolution command should encode as straight");
    for (double sign : {1., -1.}) {
        const int small = steering(sign * .0032476), large = steering(sign * .0117933);
        check((centre-small)*sign>0 && (small-large)*sign>0, "wrong small-correction response");
    }

    const c10b::Velocity straight{.080, 0};
    Board original(image, false);
    exercise(original, straight);
    original.ticks(390);
    original.trace("silent+400");
    check(!original.neutral() && std::abs(original.target()-.080)<1e-6,
          "expected to reproduce stale drive on the original firmware");
    original.motor(false);
    original.ticks(10);
    check(original.neutral(), "original physical OFF path");
    original.motor(true);
    original.ticks(1);
    original.trace("original re-enable without new frame");
    check(!original.neutral(), "baseline switch behavior changed");
    std::puts("REPRODUCED original retains drive under UART silence");
}

void guarded_tests(const std::vector<uint8_t> &image, bool host_guard) {
    const c10b::Velocity straight{.080, 0};
    for (auto cmd : {straight, c10b::Velocity{.065,.150}, c10b::Velocity{.065,-.150},
                     c10b::Velocity{-.080,0}}) {
        Board b(image, host_guard);
        exercise(b, cmd);
        b.ticks(25); // exercise() ended ten ticks after last good frame
        check(!b.neutral(), "premature timeout");
        b.ticks(1);
        b.trace("guarded+36");
        check(b.neutral() && b.target()==0, "failed to inhibit on expiry");
        b.ticks(364);
        check(b.neutral() && b.target()==0, "lost inhibit during prolonged silence");
        for (int i=0; i<6; ++i) {
            b.send(c10b::encode(i<4 ? c10b::Velocity{} : cmd));
            b.ticks(10);
            check(b.neutral() && b.target()==0, "unexpected automatic restart");
        }
        b.motor(false);
        b.ticks(10);
        b.send(c10b::encode(cmd));
        b.motor(true);
        b.ticks(2);
        check(b.neutral(), "retained OFF command");
        for (int i=0; i<3; ++i) {
            b.send(c10b::encode({}));
            b.ticks(10);
            check(b.neutral(), "residual PI output");
        }
        b.send(c10b::encode(cmd));
        b.ticks(10);
        check(!b.neutral(), "fresh command after physical reset");
        b.low_voltage();
        b.ticks(1);
        check(b.neutral(), "undervoltage must prevail");
    }
    Board noise(image, host_guard);
    exercise(noise, straight);
    for (int tick=11; tick<=36; ++tick) {
        auto bad = c10b::encode(straight);
        bad[9 + tick%2] ^= 1;
        noise.send(bad);
        noise.ticks(1);
        check(noise.neutral()==(tick==36), "invalid bytes changed expiry");
    }
    Board fault(image, host_guard);
    exercise(fault, straight);
    fault.send(c10b::encode({.081,0}));
    fault.ticks(1);
    check(fault.neutral(), "valid checksum, command exceeds limits");
    Board off(image, host_guard);
    exercise(off, straight);
    off.motor(false);
    off.ticks(1);
    check(off.neutral(), "OFF while driving");
    off.motor(true);
    for (int i=0; i<6; ++i) {
        off.send(c10b::encode(i<4 ? c10b::Velocity{} : straight));
        off.ticks(10);
        check(off.neutral(), "brief OFF glitch unlocked drive");
    }
    std::puts("PASS timeout / reconnect / physical reset / voltage / bad frames");
}

void firmware_tests(const std::vector<uint8_t>& image,const std::vector<uint8_t>& original) {
    Board coast(image,false);
    exercise(coast,{.08,0});
    coast.ticks(26);
    for (int sign : {1,-1}) {
        for (int channel : {0,1}) {
            auto f=coast.encoder_sample(channel?0:sign,channel?sign:0);
            std::printf("count %c=%+d v=%+.3f w=%+.3f\n",channel?'B':'A',sign,
                        f.velocity.linear,f.velocity.angular);
            check(coast.neutral() && coast.target()==0,"encoder changed inhibited drive");
            check(f.velocity.linear==.013*sign && f.velocity.angular==.166*sign*(channel?1:-1),
                  "one-count telemetry mismatch");
        }
    }
    coast.ticks(10);
    check(!coast.telemetry(true).velocity.linear && coast.neutral(),"counter did not clear");
    std::puts("PASS single-count encoder telemetry with inhibited PWM");
    const c10b::Velocity turn{.08,-.123}; // Includes 0x85 in the payload.
    const auto drive = c10b::encode(turn), zero = c10b::encode({});
    auto locked = [&](Board& b) {
        for (int i=0;i<8;++i) {
            b.send(i<4?zero:drive);
            b.ticks(10);
            check(b.neutral() && !b.target(),"unintended rearm");
        }
    };
    Board boot(image,false);
    boot.verify_reset();
    boot.motor(true);
    locked(boot);
    exercise(boot,turn);
    boot.telemetry(true);
    boot.startup(); // a warm reset must not trust retained SRAM
    boot.verify_reset();
    boot.ticks(1);
    locked(boot);
    boot.motor(false);
    boot.ticks(20);
    boot.telemetry(false);
    Board old(original,false), updated(image,false);
    exercise(old,turn);
    exercise(updated,turn);
    for (double w : {.123,.04,.011,.004,0.,-.004,-.011,-.04,-.123,-.30,.30}) {
        auto packet=c10b::encode({.08,w});
        for (int i=0;i<10;++i) {
            old.send(packet);
            updated.send(packet);
            old.ticks(10);
            updated.ticks(10);
            check(old.servo()==updated.servo() && old.target()==updated.target(),
                  "valid steering or velocity conversion changed");
        }
    }
    updated.telemetry(true);
    for (int cut=1;cut<11;++cut) {
        auto data=c10b::encode({.08,cut%2 ? .123 : -.123});
        updated.send(data,0,cut);
        const int angle=updated.servo();
        updated.ticks(1);
        check(angle==updated.servo(),"torn command");
        updated.send(data,cut);
        updated.ticks(1);
        check((cut%2 ? updated.servo()<1500 : updated.servo()>1500),"interleaved RX");
    }
    for (int i=1;i<11;++i) {
        Board b(image,false);
        exercise(b,turn);
        b.send(zero);
        b.ticks(1);
        check(b.neutral() && !b.target(),"residual output after zero");
        b.send(drive,0,i);
        b.ticks(4);
        b.send(drive,i);
        b.ticks(1);
        check(b.neutral() && !b.target(),"stale partial packet");
    }
    for (int event=0;event<4;++event) {
        Board b(image,false);
        exercise(b,turn);
        if (event==0) b.mode(1);
        if (event==1) b.remote();
        if (event==2) b.send(drive,0,1,0xe8); // overrun
        if (event==3) b.send(c10b::encode({.04,-.301}));
        b.ticks(1);
        check(b.neutral() && !b.target(),"mode, remote, UART or steering fault");
        b.mode(0);
        locked(b);
    }
    std::puts("PASS on-image ARM guard without host guard callbacks");
}

void assemble(std::vector<uint8_t>& image, const std::string& dir) {
    auto part = [&](const char *section, size_t offset, size_t capacity) {
        std::ifstream input(dir+"/"+section,std::ios::binary|std::ios::ate);
        const std::streamoff n=input.tellg();
        check(input && n>0 && size_t(n)<=capacity && (capacity==2048 || size_t(n)==capacity),
              "wrong fragment length");
        check(bool(input.seekg(0).read(reinterpret_cast<char*>(image.data()+offset),n)),
              "read fragment");
    };
    for (size_t i=0x13000;i<0x13800;++i) check(image.at(i)==255,"extension area not erased");
    part("init",0x22e2,4);
    part("rx",0x41bc,4);
    part("tick",0x559a,8);
    part("guard",0x13000,2048);
}
}
int main(int argc, char **argv) try {
    const bool build=argc==5 && std::string(argv[2])=="--assemble";
    check(argc==2 || argc==3 || build,
          "usage: c10b_firmware <readback> [offline-candidate | --assemble fragments output]");
    auto original=read_image(argv[1]);
    test(original);
    if (argc==2) guarded_tests(original,true);
    else {
        auto candidate=build?original:read_image(argv[2],false);
        if (build) assemble(candidate,argv[3]);
        for (size_t i=0;i<original.size();++i)
            if (candidate[i]!=original[i])
                check((i>=0x22e2 && i<0x22e6) || (i>=0x41bc && i<0x41c0) ||
                      (i>=0x559a && i<0x55a2) || (i>=0x13000 && i<0x13800 && original[i]==255),
                      "unexpected change to baseline image");
        guarded_tests(candidate,false);
        firmware_tests(candidate,original);
        if (build) {
            std::unique_ptr<FILE,decltype(&std::fclose)> out(std::fopen(argv[4],"wbx"),&std::fclose);
            check(out && std::fwrite(candidate.data(),1,candidate.size(),out.get())==candidate.size(),
                  "new output file required");
            check(std::fclose(out.release())==0 && read_image(argv[4],false)==candidate,
                  "candidate write or verify failed");
        }
    }
    return 0;
} catch (const std::exception &e) {
    std::fprintf(stderr, "FAIL %s\n", e.what());
    return 1;
}
