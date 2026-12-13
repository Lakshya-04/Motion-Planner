/**
 * @file stand_abort.hpp
 * @brief ROS-free rule that gives up the rest of a stand after N failed columns in a row.
 * @details A stuck arm (a start state the planners refuse) makes every following column fail, each after several planning
 *          attempts; the room runs lost minutes per column that way. A column that is done or partly done resets the count.
 *          0 disables the rule.
 * @author Lakshya Agarwal <100lakshyaagarwal@gmail.com>
 */

#pragma once

namespace manipulation_manager
{

class StandAbortRule
{
public:
  explicit StandAbortRule(int after_failed) : after_(after_failed < 0 ? 0 : after_failed) {}

  /// Feed the outcome of a column; true when the stand should be given up now.
  bool onColumn(bool failed)
  {
    in_row_ = failed ? in_row_ + 1 : 0;
    return after_ > 0 && in_row_ >= after_;
  }

  int failedInRow() const {return in_row_;}

private:
  int after_{0};
  int in_row_{0};
};

}  // namespace manipulation_manager
