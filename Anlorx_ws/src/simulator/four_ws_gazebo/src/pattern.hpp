#pragma once
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace four_ws {
constexpr double pi = 3.14159265358979323846;
struct Direction { double x, y, z; };
inline Direction spherical(double az, double el) {
  return {std::cos(el)*std::cos(az), std::cos(el)*std::sin(az), std::sin(el)};
}
// A rotating azimuth and an incommensurate elevation sweep keep successive
// frames distinct. The sample index advances across frame boundaries.
inline Direction synthetic(std::uint64_t sample, double sample_rate, unsigned head) {
  const double t = sample / sample_rate;
  const double phase = head * (pi * (3.0 - std::sqrt(5.0)));
  const double sweep = 2*pi*(173.0*std::sqrt(2.0))*t + phase;
  const double az = 2*pi*10.0*t + phase + 0.075*std::sin(sweep);
  const double el = (22.5 + 29.5*std::cos(sweep))*pi/180.0;
  return spherical(az, el);
}
inline std::vector<Direction> read_pattern(const std::string & path) {
  std::ifstream in(path);
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("Cannot read pattern: "+path);
  if (!line.empty() && line.back()=='\r') line.pop_back();
  if (line!="azimuth_deg,elevation_deg") throw std::runtime_error("Invalid pattern CSV header");
  std::vector<Direction> out;
  while (std::getline(in,line)) {
    if (line.find_first_not_of(" \t\r")==std::string::npos) continue;
    double az{}, el{};
    char comma{}, extra{};
    std::istringstream s(line);
    if (!(s >> az >> comma >> el) || comma!=',' || (s >> extra) ||
        !std::isfinite(az) || !std::isfinite(el) || el < -7.00001 || el > 52.00001)
      throw std::runtime_error("Invalid pattern at data row "+std::to_string(out.size()+1));
    out.push_back(spherical(std::remainder(az,360.)*pi/180.,el*pi/180.));
  }
  if (out.empty()) throw std::runtime_error("Empty pattern");
  return out;
}
}  // namespace four_ws
