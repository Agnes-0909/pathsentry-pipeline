#include <c10b/protocol.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace c10b;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
int main() {
    const Command stop = {0x7b,0,0,0,0,0,0,0,0,0x7b,0x7d};
    const Command forward = {0x7b,0,0,0,80,0,0,0,0,0x2b,0x7d};
    const Command backward = {0x7b,0,0,255,176,0,0,0,0,0x34,0x7d};
    const Command turn = {0x7b,0,0,0,0,0,0,0xff,0x38,0xbc,0x7d};
    CHECK(encode({}) == stop);
    CHECK(encode({0.08,0}) == forward);
    CHECK(encode({-0.08,0}) == backward);
    CHECK(encode({0,-0.2}) == turn);
    for (double v : {NAN,INFINITY,-INFINITY,33.f,-33.f}) {
        bool threw=false;
        try { (void)encode({v,0}); } catch (const std::invalid_argument&) { threw=true; }
        CHECK(threw);
    }
    // Captured from the car with the switch OFF and both wheels stationary.
    const std::uint8_t raw[] = {0x7b,1,0,0,0,0,0,0,255,255,0,1,255,255,0,0,0,0,0,0,0xec,8,0x9f,0x7d};
    Decoder decoder;
    std::vector<Feedback> out;
    for (auto v : {1,0x7b,14,1,3,0x7b,0,0}) CHECK(!decoder.push(v));
    for (int i=0;i<2;++i) for (auto v : raw)
        if (auto f = decoder.push(v)) out.push_back(*f);
    CHECK(out.size() == 2 && decoder.rejected() > 0);
    CHECK(!out[0].enabled && out[0].voltage_raw == 0xec08);
    CHECK(out[1].acceleration_raw[0] == -1 && out[1].acceleration_raw[1] == 1);
    std::cout << "protocol OK\n";
}
