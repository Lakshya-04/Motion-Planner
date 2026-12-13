#include "collision_audit/joint_log.hpp"

#include <cmath>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>

namespace collision_audit
{
namespace
{
std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> out;
  std::string cur;
  std::stringstream ss(line);
  while (std::getline(ss, cur, ',')) {
    while (!cur.empty() && (cur.back() == '\r' || cur.back() == ' ')) { cur.pop_back(); }
    std::size_t b = cur.find_first_not_of(' ');
    out.push_back(b == std::string::npos ? std::string() : cur.substr(b));
  }
  if (!line.empty() && line.back() == ',') { out.emplace_back(); }
  return out;
}

bool toDouble(const std::string & s, double * v)
{
  if (s.empty()) { return false; }
  try {
    std::size_t n = 0;
    *v = std::stod(s, &n);
    return n == s.size();
  } catch (...) { return false; }
}
}  // namespace

JointLog parseJointLogCsv(std::istream & in)
{
  JointLog log;
  std::string line;
  if (!std::getline(in, line)) { throw std::runtime_error("joint log: empty file"); }
  auto head = split(line);
  if (head.empty() || head[0] != "t") { throw std::runtime_error("joint log: first column must be t"); }
  std::size_t nj = head.size();
  int bx = -1, by = -1, byaw = -1;
  for (std::size_t i = 1; i < head.size(); ++i) {
    if (head[i] == "base_x") { bx = static_cast<int>(i); }
    else if (head[i] == "base_y") { by = static_cast<int>(i); }
    else if (head[i] == "base_yaw") { byaw = static_cast<int>(i); }
  }
  bool base_cols = bx > 0 && by > 0 && byaw > 0;
  std::vector<std::size_t> jcols;
  for (std::size_t i = 1; i < nj; ++i) {
    if (static_cast<int>(i) == bx || static_cast<int>(i) == by || static_cast<int>(i) == byaw) { continue; }
    for (const auto & n : log.names) {
      if (n == head[i]) { throw std::runtime_error("joint log: duplicate column " + n); }
    }
    log.names.push_back(head[i]);
    jcols.push_back(i);
  }
  if (log.names.empty()) { throw std::runtime_error("joint log: no joint columns"); }
  double lx = 0, ly = 0, lyaw = 0;
  bool have_base = false;
  double last_t = -1e300;
  while (std::getline(in, line)) {
    if (line.empty() || line == "\r") { continue; }
    auto f = split(line);
    JointSample s;
    bool ok = f.size() >= nj && toDouble(f[0], &s.t) && std::isfinite(s.t) && s.t >= last_t;
    if (ok) {
      s.q.resize(jcols.size());
      for (std::size_t k = 0; k < jcols.size() && ok; ++k) {
        ok = toDouble(f[jcols[k]], &s.q[k]) && std::isfinite(s.q[k]);
      }
    }
    if (!ok) { ++log.skipped_rows; continue; }
    if (base_cols) {
      double x, y, yaw;
      if (toDouble(f[bx], &x) && toDouble(f[by], &y) && toDouble(f[byaw], &yaw) && std::isfinite(x) &&
        std::isfinite(y) && std::isfinite(yaw))
      {
        lx = x; ly = y; lyaw = yaw; have_base = true;
      }
    }
    s.base_x = lx; s.base_y = ly; s.base_yaw = lyaw;
    last_t = s.t;
    log.samples.push_back(std::move(s));
  }
  log.has_base = base_cols && have_base;
  return log;
}

std::optional<double> parseStartJson(const std::string & text)
{
  try {
    auto j = nlohmann::json::parse(text);
    if (j.contains("wall_start") && j["wall_start"].is_number()) { return j["wall_start"].get<double>(); }
  } catch (...) {}
  return std::nullopt;
}

}  // namespace collision_audit
