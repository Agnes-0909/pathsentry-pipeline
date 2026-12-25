// Read only the calibration fields of a GS130W with SZYGSJKJ EEPROM.
// Layout matches the RDK mipi_cam driver, getCamCalibration_yugang.
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>

struct Lens {
  int32_t width, height;
  float fx, fy, cx, cy, distortion[8];
};
static_assert(sizeof(Lens) == 56 && sizeof(float) == 4);
using Header = std::array<uint8_t, 16>;

template <class T>
T fetch(int fd, uint16_t offset) {
  // Combined I2C transaction: set the 16-bit read pointer and read bytes.
  uint8_t addr[2] = {uint8_t(offset >> 8), uint8_t(offset)};
  T result{};
  i2c_msg msgs[] = {{0x50, 0, 2, addr},
                    {0x50, I2C_M_RD, sizeof(T), reinterpret_cast<uint8_t*>(&result)}};
  i2c_rdwr_ioctl_data data{msgs, 2};
  if (ioctl(fd, I2C_RDWR, &data) != 2) throw std::runtime_error("EEPROM read failed");
  return result;
}
void write_array(const char* name, const float* v, int count) {
  std::cout << name << ": [";
  for (int i = 0; i < count; ++i) {
    if (!std::isfinite(v[i])) throw std::runtime_error("non-finite parameter");
    std::cout << (i ? ", " : "") << v[i];
  }
  std::cout << "]\n";
}
int main(int argc, char** argv) try {
  if (argc != 2) throw std::runtime_error("usage: read_gs130w /dev/i2c-4");
  const int fd = open(argv[1], O_RDWR | O_CLOEXEC);
  if (fd < 0) throw std::runtime_error("cannot open I2C device");
  const auto h = fetch<Header>(fd, 0);
  if (std::memcmp(h.data(), "SZYGSJKJ", 8) || h[8] != 1 ||
      std::accumulate(h.begin(), h.end() - 1, 0) % 255 + 1 != h.back())
    throw std::runtime_error("unknown module or invalid header");
  auto left = fetch<Lens>(fd, 0x10), right = fetch<Lens>(fd, 0x48);
  auto rt = fetch<std::array<float, 12>>(fd, 0x8c);
  close(fd);
  int n = h[13] > 0 && h[13] < 8 ? h[13] : 8;
  if (h[9] > 1 || h[12] > 3 || left.width != right.width || left.height != right.height ||
      !((left.width == 1280 && left.height == 1088) || (left.height == 1280 && left.width == 1088)))
    throw std::runtime_error("unexpected lens model, rotation or size");
  std::cout << std::setprecision(10) << "%YAML:1.0\n---\nmodule: SZYGSJKJ\nwidth: " << left.width
            << "\nheight: " << left.height << "\nrotation: " << 90 * h[12]
            << "\nfisheye: " << int(h[9]) << '\n';
  for (const auto* l : {&left, &right}) {
    float intrinsics[] = {l->fx, l->fy, l->cx, l->cy};
    write_array(l == &left ? "K1" : "K2", intrinsics, 4);
    write_array(l == &left ? "D1" : "D2", l->distortion, n);
  }
  write_array("R", rt.data(), 9);
  // SZYGSJKJ stores the translation in millimetres. Export SI units only.
  for (int i = 9; i < 12; i++) rt[i] *= 0.001f;
  if (!(rt[9] < -0.07f && rt[9] > -0.09f)) throw std::runtime_error("unexpected baseline");
  write_array("T", rt.data() + 9, 3);
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
