#pragma once
#include <fstream>
#include <iomanip>

#include "ps/tracker.hpp"

namespace ps {
// The SVG uses the simulated samples, the actual planned path and the configured footprint.
inline void plot(const Route& samples, const Route& plan, const Route& obstacles,
                 const Vehicle& v) {
  std::ofstream out("bypass.svg");
  out << std::fixed << std::setprecision(2);
  out << R"svg(<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1160 450" width="1160" height="450">
<rect width="1160" height="450" fill="#f7f9fc"/>
<g font-family="system-ui,sans-serif" fill="#142639">
<text x="50" y="50" font-size="26" font-weight="bold">避障后回归起始直线</text>
<text x="50" y="80" font-size="16" fill="#47576b">运动学仿真　·　后轴中心　·　R3 mini 阿克曼底盘标称尺寸</text>
<text x="1100" y="55" font-size="20" text-anchor="end">终点横向误差　)svg"
      << 1000 * std::abs(samples.back().y) << R"svg( mm</text>
<rect x="70" y="109" width="1030" height="243" fill="white" rx="8"/>
<g font-size="14" fill="#49586b" text-anchor="middle">)svg";
  for (int i = 0; i <= 9; i++) {
    int x = 110 + i * 100;
    out << "<path stroke='#dce3eb' d='M" << x << " 110v242'/><text x='" << x << "' y='375'>"
        << i * 0.5 << "</text>";
  }
  for (int i = -1; i <= 3; i++) {
    int y = 275 - i * 50;
    out << "<path stroke='#dce3eb' d='M70 " << y << "h1030'/><text x='42' y='" << y + 5 << "'>"
        << i * .25 << "</text>";
  }
  out << "</g><path stroke='#74859d' stroke-width='2' stroke-dasharray='6 5' d='M70 275h1030'/>";
  for (auto p : obstacles)
    out << "<circle cx='" << 110 + p.x * 200 << "' cy='" << 275 - p.y * 200
        << "' r='8' fill='#d25e37'/>";
  for (size_t i = 0; i < samples.size(); i += 60) {
    auto p = samples[i];
    out << "<rect x='" << -200 * v.rear << "' y='" << -100 * v.width << "' width='"
        << 200 * (v.rear + v.front) << "' height='" << 200 * v.width
        << "' fill='#d8f3ed' stroke='#81c4b9' rx='3' transform='translate(" << 110 + p.x * 200
        << " " << 275 - p.y * 200 << ") rotate(" << -p.yaw / rad << ")'/>";
  }
  auto line = [&](const Route& path, const char* attr) {
    out << "<polyline fill='none' " << attr << " points='";
    for (auto p : path) out << 110 + p.x * 200 << "," << 275 - p.y * 200 << " ";
    out << "'/>";
  };
  line(samples, "stroke='#067d71' stroke-width='5'");
  line(plan, "stroke='#3458bc' stroke-width='2' stroke-dasharray='7 5'");
  out << R"svg(<g font-size="16">
<path stroke="#067d71" stroke-width="5" d="M80 410h36"/><text x="126" y="416">仿真轨迹</text>
<path stroke="#3458bc" stroke-width="2" stroke-dasharray="7 5" d="M260 410h36"/><text x="306" y="416">规划轨迹</text>
<path stroke="#74859d" stroke-width="2" stroke-dasharray="6 5" d="M440 410h36"/><text x="486" y="416">起始直线</text>
<circle cx="649" cy="410" r="7" fill="#d25e37"/><text x="668" y="416">障碍点</text>
<text x="1100" y="416" text-anchor="end">横轴为前进距离，纵轴为左移距离（米）</text>
</g></g></svg>)svg";
  if (!out) throw std::runtime_error("cannot write trajectory chart");
}
}  // namespace ps
