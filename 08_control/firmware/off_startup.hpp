#pragma once
#include <c10b/protocol.hpp>
#include <stdexcept>
namespace guard_update {
// Only for the first bytes after a local hardware reset. This USB adapter
// sometimes drops the very first 0x7b. The remaining 23 bytes then end
// in 0x7b,0x7d. The first 0x7b is a checksum, not a new header.
class StartupSync {
    static constexpr std::array<uint8_t,23> off_suffix{
        1,0,0,0,0,0,0,255,255,0,1,255,255,0,0,0,0,0,0,0,0,123,125};
    bool start;
    size_t pos=0;
public:
    explicit StartupSync(bool reboot):start(reboot) {}
    bool consume(uint8_t v) {
        if (!start) return false;
        if ((!pos || pos==off_suffix.size()) && v==0x7b) {
            start=false;
            return false;
        }
        if (pos==off_suffix.size() || v!=off_suffix[pos])
            throw std::runtime_error("unknown startup fragment");
        ++pos;
        return true;
    }
    bool aligned_fragment() const { return !start && pos==off_suffix.size(); }
};
}
