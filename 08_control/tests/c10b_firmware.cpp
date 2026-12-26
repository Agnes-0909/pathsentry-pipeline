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

std::vector<uint8_t> read_image(const char *path) {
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
    check(std::string(hex) == "736fa0e34407fe3b1326f5563500bd07261f3e083130ed7ac7b8215247dabef5",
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
        uc_hook hook;
        checked(uc_hook_add(cpu, &hook, UC_HOOK_CODE, reinterpret_cast<void *>(valid_packet),
                            this, 0x0800427a, 0x0800427a)); // successful USART1 decode
        if (guarded)
            checked(uc_hook_add(cpu, &hook, UC_HOOK_CODE, reinterpret_cast<void *>(after_turn_off),
                                this, 0x080055a2, 0x080055a2));
        // Only the in-memory copy. Stub encoder sampling (fixed zero), menu keys,
        // IMU, telemetry packing/transmission and LED. Keep Turn_Off, PI and PWM.
        for (auto pc : {0x08005358,0x08002622,0x08005128,0x08003d6c,0x08004050,0x08002748})
            write<uint16_t>(pc, 0x4770);
        set(UC_ARM_REG_SP, sp);
        run(0x08000130, 0x080022b8); // C runtime initialization, stop before main
        write<uint8_t>(0x20000032, 1);  // Ackermann
        write<uint8_t>(0x200000c8, 0);  // Normal
        write<uint32_t>(0x20000034, read<uint32_t>(0x08005714));
        write<uint32_t>(0x20000038, read<uint32_t>(0x0800571c));
        write<uint16_t>(supply, 1200);
        motor(false);
    }
    void motor(bool on) { write<uint32_t>(key, on ? 0 : 1); }
    void low_voltage() { write<uint16_t>(supply, 900); }
    void send(c10b::Command frame) {
        for (auto byte : frame) {
            const auto previous = read<std::array<float,2>>(vx);
            accepted = false;
            write(uart, std::array<uint32_t,4>{0xe0, byte, 0, 0x202c});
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

    for (auto cmd : {straight, c10b::Velocity{.065,.150}, c10b::Velocity{.065,-.150},
                     c10b::Velocity{-.080,0}}) {
        Board b(image, true);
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
    Board noise(image, true);
    exercise(noise, straight);
    for (int tick=11; tick<=36; ++tick) {
        auto bad = c10b::encode(straight);
        bad[9 + tick%2] ^= 1;
        noise.send(bad);
        noise.ticks(1);
        check(noise.neutral()==(tick==36), "invalid bytes changed expiry");
    }
    Board fault(image, true);
    exercise(fault, straight);
    fault.send(c10b::encode({.081,0}));
    fault.ticks(1);
    check(fault.neutral(), "valid checksum, command exceeds limits");
    Board off(image, true);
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
    std::puts("PASS simulated guard: timeout / reconnect / physical reset / voltage / bad frames");
}
}
int main(int argc, char **argv) try {
    check(argc==2, "usage: c10b_firmware <local-readback.bin>");
    test(read_image(argv[1]));
    return 0;
} catch (const std::exception &e) {
    std::fprintf(stderr, "FAIL %s\n", e.what());
    return 1;
}
