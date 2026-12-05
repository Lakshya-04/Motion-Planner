/**
 * @file exit_contact.hpp
 * @brief Scoped wall-contact allowance for the segments that start with the pad pressed on the wall (unload,
 *        retract). ROS-free.
 * @details The tool carries a collision pad ending at the TCP, and the scene wall sits on the contact plane, so a pad
 *          pressed on the wall touches the planning scene at the start of the retract. The Cartesian planner then
 *          refuses its first waypoint ("collision truncation <octomap> <-> tool_mount_link", path fraction 0) and
 *          every free-space retry fails the same way from that start state (7 identical aborts in the Gazebo run).
 *          The contact segment already lifts that one tool-versus-wall pair; the segments that leave the wall get
 *          the same allowance, with the same wall-penetration bound, and nothing else changes: the approach and
 *          every free-space segment still see the wall as an obstacle, and the planner restores the allowance when
 *          the segment ends. Only the Cartesian planner honours the allowance (the free-space planner has no
 *          allowed-collision handling), so a segment that is not Cartesian is left alone.
 * @author Lakshya Agarwal <100lakshyaagarwal@gmail.com>
 */
#pragma once

#include <string>

#include "manipulation_manager/core/motion_segment_spec.hpp"

namespace manipulation_manager
{

/// Whether `leaving` may carry the wall-contact allowance of `contact`: it is a Cartesian segment, and the contact
/// segment names the wall object and carries the wall plane for the penetration bound.
inline bool exitContactApplies(const MotionSegmentSpec & leaving, const MotionSegmentSpec & contact)
{
  return leaving.mode_hint == "cartesian" && contact.allow_target_contact &&
         !contact.target_collision_object_id.empty() && contact.max_wall_penetration > 0.0;
}

/// Gives `leaving` the wall-contact allowance and the wall plane of `contact`. Returns whether it did.
inline bool allowExitContact(MotionSegmentSpec & leaving, const MotionSegmentSpec & contact)
{
  if (!exitContactApplies(leaving, contact)) {
    return false;
  }
  leaving.allow_target_contact = true;
  leaving.target_collision_object_id = contact.target_collision_object_id;
  leaving.wall_reference_pose = contact.wall_reference_pose;
  leaving.max_wall_penetration = contact.max_wall_penetration;
  return true;
}

/// Takes the allowance back (a retry that is not Cartesian, or any later use of the same spec): the wall is an
/// obstacle again.
inline void clearExitContact(MotionSegmentSpec & leaving)
{
  leaving.allow_target_contact = false;
  leaving.target_collision_object_id.clear();
  leaving.wall_reference_pose = core_types::Pose{};
  leaving.max_wall_penetration = 0.0;
}

}  // namespace manipulation_manager
