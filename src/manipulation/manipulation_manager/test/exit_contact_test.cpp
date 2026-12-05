#include <gtest/gtest.h>

#include "manipulation_manager/core/exit_contact.hpp"

using namespace manipulation_manager;

namespace
{
MotionSegmentSpec contactSeg()
{
  MotionSegmentSpec s;
  s.label = "col_contact";
  s.mode_hint = "cartesian";
  s.allow_target_contact = true;
  s.target_collision_object_id = "<octomap>";
  s.max_wall_penetration = 0.12;
  s.wall_reference_pose.x = 0.98;
  s.wall_reference_pose.qy = 0.7;
  return s;
}

MotionSegmentSpec retractSeg(const char * hint)
{
  MotionSegmentSpec s;
  s.label = "col_retract";
  s.mode_hint = hint;
  s.min_path_fraction = 0.99;
  return s;
}
}  // namespace

TEST(ExitContact, CartesianRetractGetsTheWallAllowanceAndPlane)
{
  auto retract = retractSeg("cartesian");
  ASSERT_TRUE(allowExitContact(retract, contactSeg()));
  EXPECT_TRUE(retract.allow_target_contact);
  EXPECT_EQ(retract.target_collision_object_id, "<octomap>");
  EXPECT_DOUBLE_EQ(retract.max_wall_penetration, 0.12);
  EXPECT_DOUBLE_EQ(retract.wall_reference_pose.x, 0.98);
  EXPECT_DOUBLE_EQ(retract.wall_reference_pose.qy, 0.7);
  EXPECT_DOUBLE_EQ(retract.min_path_fraction, 0.99);   // nothing else changes
  EXPECT_EQ(retract.label, "col_retract");
}

TEST(ExitContact, FreeSpaceSegmentsKeepTheWallAsAnObstacle)
{
  // the free-space planner has no allowed-collision handling: the allowance would only add the penetration bound
  auto fsp = retractSeg("fsp");
  EXPECT_FALSE(allowExitContact(fsp, contactSeg()));
  EXPECT_FALSE(fsp.allow_target_contact);
  EXPECT_TRUE(fsp.target_collision_object_id.empty());
  auto unset = retractSeg("");
  EXPECT_FALSE(allowExitContact(unset, contactSeg()));
}

TEST(ExitContact, NeedsAContactSegmentThatNamesTheWallAndBoundsPenetration)
{
  auto no_contact = contactSeg();
  no_contact.allow_target_contact = false;
  auto no_object = contactSeg();
  no_object.target_collision_object_id.clear();
  auto no_bound = contactSeg();
  no_bound.max_wall_penetration = 0.0;
  for (const auto & c : {no_contact, no_object, no_bound}) {
    auto retract = retractSeg("cartesian");
    EXPECT_FALSE(allowExitContact(retract, c));
    EXPECT_FALSE(retract.allow_target_contact);
  }
}

TEST(ExitContact, ClearingRestoresAnObstacleWall)
{
  auto retract = retractSeg("cartesian");
  ASSERT_TRUE(allowExitContact(retract, contactSeg()));
  clearExitContact(retract);
  EXPECT_FALSE(retract.allow_target_contact);
  EXPECT_TRUE(retract.target_collision_object_id.empty());
  EXPECT_DOUBLE_EQ(retract.max_wall_penetration, 0.0);
  EXPECT_DOUBLE_EQ(retract.wall_reference_pose.x, 0.0);
}

TEST(ExitContact, TheContactSegmentItselfIsNotTouched)
{
  const auto contact = contactSeg();
  auto retract = retractSeg("cartesian");
  allowExitContact(retract, contact);
  clearExitContact(retract);
  EXPECT_TRUE(contact.allow_target_contact);
  EXPECT_EQ(contact.target_collision_object_id, "<octomap>");
}
