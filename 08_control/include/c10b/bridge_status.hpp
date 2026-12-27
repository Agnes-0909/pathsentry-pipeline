#pragma once
#include <rapidjson/document.h>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace c10b {
struct State {
  double stamp, age, v, w, lateral, target, turn;
  int64_t frame, generation, rejected;
  bool armed, ready, stopped, enabled;
  std::string owner, reason;
  bool zero() const { return v == 0 && w == 0 && lateral == 0; }
};

inline State read_state(const std::string& text, bool sim) {
  auto require=[](bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
  };
  rapidjson::Document d;
  d.Parse(text.c_str(), text.size());
  require(d.IsObject(), "malformed state");
  auto bit = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsBool(), k);
    return d[k].GetBool();
  };
  auto number = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsNumber() && std::isfinite(d[k].GetDouble()), k);
    return d[k].GetDouble();
  };
  auto integer = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsInt64(), k);
    return d[k].GetInt64();
  };
  auto str = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsString(), k);
    return std::string(d[k].GetString());
  };
  require(bit("connected"), "disconnected");
  auto port = str("port");
  require(sim ? port.rfind("/dev/pts/", 0) == 0 : port == "/dev/ttyACM0", "unexpected port");
  return {number("stamp"), number("age_ms"), number("linear"), number("angular"),
          number("lateral"), number("target_linear"), number("target_angular"),
          integer("frames"), integer("generation"), integer("rejected"), bit("armed"),
          bit("ready"), bit("stopped"), bit("enabled"), str("owner"), str("reason")};
}

} // namespace c10b
