/**
 * @file safety_gate.hpp
 * @brief What the manager does with the safety chain's latched state string.
 * @details Pure logic, ROS-free. `safety_chain_node` publishes `OK`, `HOLD cause[,cause...]` or
 *          `ESTOP cause[,cause...]` (see docs/safety_chain.md). `parseSafetyState()` turns that string into a
 *          level and the causes; `SafetyGate` decides: OK proceeds, HOLD pauses and waits for at most
 *          `hold_timeout_s` (then aborts), ESTOP aborts at once and stays aborting until `reset()`.
 *          A message that cannot be read is treated as HOLD (fail safe), never as OK. Not a safety function.
 * @author Lakshya Agarwal <100lakshyaagarwal@gmail.com>
 */
#pragma once

#include <cctype>
#include <cmath>
#include <string>
#include <vector>

namespace manipulation_manager
{

enum class SafetyLevel { kOk, kHold, kEstop };

struct SafetyState
{
  SafetyLevel level{SafetyLevel::kOk};
  std::vector<std::string> causes;   ///< as published, in order
  bool unparsed{false};              ///< the text was not OK / HOLD / ESTOP (level is then kHold)
};

/// Text of the causes joined with commas, "unspecified" when none.
inline std::string joinCauses(const std::vector<std::string> & causes)
{
  std::string s;
  for (const auto & c : causes) {
    s += (s.empty() ? "" : ",") + c;
  }
  return s.empty() ? "unspecified" : s;
}

/// Parses `OK`, `HOLD a,b` or `ESTOP a,b` (keyword case-insensitive, surrounding blanks ignored).
inline SafetyState parseSafetyState(const std::string & text)
{
  SafetyState st;
  size_t i = 0;
  const auto blank = [](char c) {return std::isspace(static_cast<unsigned char>(c)) != 0;};
  while (i < text.size() && blank(text[i])) {++i;}
  size_t j = i;
  while (j < text.size() && !blank(text[j])) {++j;}
  std::string kw = text.substr(i, j - i);
  for (auto & c : kw) {c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));}
  if (kw == "OK") {
    st.level = SafetyLevel::kOk;
  } else if (kw == "HOLD") {
    st.level = SafetyLevel::kHold;
  } else if (kw == "ESTOP") {
    st.level = SafetyLevel::kEstop;
  } else {
    st.level = SafetyLevel::kHold;
    st.unparsed = true;
    return st;
  }
  std::string cur;
  const auto flush = [&]() {
      if (!cur.empty()) {st.causes.push_back(cur); cur.clear();}
    };
  for (size_t k = j; k < text.size(); ++k) {
    if (text[k] == ',' || blank(text[k])) {flush();} else {cur += text[k];}
  }
  flush();
  return st;
}

enum class SafetyAction { kProceed, kWait, kAbort };

struct SafetyDecision
{
  SafetyAction action{SafetyAction::kProceed};
  std::string reason;   ///< empty on kProceed; for kWait / kAbort a clear text for the log and the result
};

/// HOLD wait limit and the e-stop latch. Feed it the latest state and a monotonic time in seconds.
class SafetyGate
{
public:
  /// @param hold_timeout_s longest wait in HOLD before aborting; <= 0 or NaN = abort at once on HOLD.
  explicit SafetyGate(double hold_timeout_s = 30.0)
  : hold_timeout_s_(std::isfinite(hold_timeout_s) && hold_timeout_s > 0.0 ? hold_timeout_s : 0.0) {}

  SafetyDecision decide(const SafetyState & st, double now_s)
  {
    if (st.level == SafetyLevel::kEstop) {
      estop_reason_ = "safety chain ESTOP (" + joinCauses(st.causes) + ")";
    }
    if (!estop_reason_.empty()) {
      return {SafetyAction::kAbort, estop_reason_};
    }
    if (st.level == SafetyLevel::kOk) {
      holding_ = false;
      return {};
    }
    const std::string what = st.unparsed ? "unreadable safety state" : "safety chain HOLD (" + joinCauses(st.causes) + ")";
    if (!holding_) {
      holding_ = true;
      hold_since_s_ = now_s;
    }
    const double waited = now_s - hold_since_s_;
    if (waited >= hold_timeout_s_) {
      return {SafetyAction::kAbort, what + " not cleared within the hold timeout"};
    }
    return {SafetyAction::kWait, what};
  }

  /// Forget the e-stop latch and the hold timer (the start of a new task).
  void reset()
  {
    estop_reason_.clear();
    holding_ = false;
  }

private:
  double hold_timeout_s_{0.0};
  bool holding_{false};
  double hold_since_s_{0.0};
  std::string estop_reason_;
};

}  // namespace manipulation_manager
