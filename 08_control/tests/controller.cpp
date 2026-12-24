#include <c10b/controller.hpp>
#include <pty.h>
#include <unistd.h>
#include <cassert>
#include <stdexcept>
#include <thread>

int main() {
    using namespace std::chrono_literals;
    int master, slave;
    char path[128];
    if (openpty(&master, &slave, path, nullptr, nullptr)) return 2;
    c10b::Options opts;
    opts.port = path;
    c10b::Controller car(opts);
    try { car.arm(); return 3; } catch (const std::runtime_error&) {}
    const unsigned char f[] = {123,0,0,0,0,0,0,0,255,255,0,1,255,255,0,0,0,0,255,255,236,8,158,125};
    for (int i=0; i<7; ++i) {
        if (write(master,f,sizeof f)!=sizeof f) return 4;
        std::this_thread::sleep_for(25ms);
    }
    if (!car.status().ready) return 5;
    car.arm();
    car.set_velocity(0.08,0);
    std::this_thread::sleep_for(350ms);
    if (car.status().armed || car.status().connected) return 6;
    car.close();
    close(master);
    close(slave);
}
