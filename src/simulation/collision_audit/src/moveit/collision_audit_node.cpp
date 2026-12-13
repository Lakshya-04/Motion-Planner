// collision_audit: replays the recorded joint states of a sim run against the planning model (URDF collision
// geometry, the SRDF's allowed-collision matrix) and a wall/room scene, and writes collision_audit.json.
// No ROS node, no simulator: moveit_core's PlanningScene + FCL on files. See docs/collision_audit.md.
//
//   collision_audit --urdf robot.urdf --srdf robot.srdf --joint-log joint_track.csv
//       (--wall-scene room_scene.json | --scene-pcd walls.pcd) [--segments collision_audit_segments.json]
//       [--out collision_audit.json] [--padding 0.0] [--tcp-link tcp_link] [--max-tcp-step 0.01]
//       [--max-joint-step 0.01] [--base-pose X Y YAW] [--wall-start S] [--time-offset S] [--tool-links a,b]
//       [--wall-thickness 0.1] [--pcd-resolution 0.02]
// Exit: 0 no collision and verified, 1 collisions, 3 no collision but not verified, 2 bad input.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <set>
#include <sstream>
#include <string>

#include <Eigen/Geometry>
#include <geometric_shapes/shapes.h>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <srdfdom/model.h>
#include <urdf/model.h>

#include "collision_audit/joint_log.hpp"
#include "collision_audit/report.hpp"
#include "collision_audit/sampling.hpp"
#include "collision_audit/scene_spec.hpp"
#include "collision_audit/segments.hpp"

using namespace collision_audit;

namespace
{
std::string slurp(const std::string & path)
{
  std::ifstream f(path);
  if (!f) { throw std::runtime_error("cannot read " + path); }
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

struct Args
{
  std::string urdf, srdf, joint_log, wall_scene, scene_pcd, segments, out = "collision_audit.json";
  std::string tcp_link = "tcp_link", tool_links = "tool_mount_link";
  double padding = 0.0, wall_thickness = 0.1, pcd_resolution = 0.02;
  double wall_start = std::nan(""), time_offset = 0.0;
  bool base_given = false;
  double base[3] = {0, 0, 0};
  SamplingLimits lim;
};

Eigen::Isometry3d basePose(double x, double y, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << x, y, 0.0;
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}

// The scene's boxes in the robot's root frame for one base pose: one world object per group.
class WorldInRobotFrame
{
public:
  WorldInRobotFrame(planning_scene::PlanningScenePtr scene, std::vector<BoxSpec> boxes)
  : scene_(std::move(scene)), boxes_(std::move(boxes))
  {
    for (const auto & b : boxes_) { groups_.insert(b.group); }
  }

  void place(const Eigen::Isometry3d & world_T_base)
  {
    if (placed_ && world_T_base.isApprox(last_, 1e-9)) { return; }
    Eigen::Isometry3d inv = world_T_base.inverse();
    auto & world = *scene_->getWorldNonConst();
    for (const auto & g : groups_) {
      if (placed_) { world.removeObject(g); }
      std::vector<shapes::ShapeConstPtr> shapes;
      EigenSTL::vector_Isometry3d poses;
      for (const auto & b : boxes_) {
        if (b.group != g) { continue; }
        shapes.push_back(std::make_shared<shapes::Box>(b.size.x(), b.size.y(), b.size.z()));
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation() = b.center;
        T.linear() = b.rotation;
        poses.push_back(inv * T);
      }
      world.addToObject(g, Eigen::Isometry3d::Identity(), shapes, poses);
    }
    last_ = world_T_base;
    placed_ = true;
  }

private:
  planning_scene::PlanningScenePtr scene_;
  std::vector<BoxSpec> boxes_;
  std::set<std::string> groups_;
  Eigen::Isometry3d last_ = Eigen::Isometry3d::Identity();
  bool placed_ = false;
};

bool parseArgs(int argc, char ** argv, Args & a)
{
  auto need = [&](int & i, int n) {
      if (i + n >= argc) { throw std::runtime_error(std::string("missing value for ") + argv[i]); }
    };
  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i];
    if (k == "--urdf") { need(i, 1); a.urdf = argv[++i]; }
    else if (k == "--srdf") { need(i, 1); a.srdf = argv[++i]; }
    else if (k == "--joint-log") { need(i, 1); a.joint_log = argv[++i]; }
    else if (k == "--wall-scene") { need(i, 1); a.wall_scene = argv[++i]; }
    else if (k == "--scene-pcd") { need(i, 1); a.scene_pcd = argv[++i]; }
    else if (k == "--segments") { need(i, 1); a.segments = argv[++i]; }
    else if (k == "--out") { need(i, 1); a.out = argv[++i]; }
    else if (k == "--tcp-link") { need(i, 1); a.tcp_link = argv[++i]; }
    else if (k == "--tool-links") { need(i, 1); a.tool_links = argv[++i]; }
    else if (k == "--padding") { need(i, 1); a.padding = std::stod(argv[++i]); }
    else if (k == "--wall-thickness") { need(i, 1); a.wall_thickness = std::stod(argv[++i]); }
    else if (k == "--pcd-resolution") { need(i, 1); a.pcd_resolution = std::stod(argv[++i]); }
    else if (k == "--max-tcp-step") { need(i, 1); a.lim.max_tcp_step_m = std::stod(argv[++i]); }
    else if (k == "--max-joint-step") { need(i, 1); a.lim.max_joint_step_rad = std::stod(argv[++i]); }
    else if (k == "--wall-start") { need(i, 1); a.wall_start = std::stod(argv[++i]); }
    else if (k == "--time-offset") { need(i, 1); a.time_offset = std::stod(argv[++i]); }
    else if (k == "--base-pose") {
      need(i, 3);
      for (double & v : a.base) { v = std::stod(argv[++i]); }
      a.base_given = true;
    } else { throw std::runtime_error("unknown option " + k); }
  }
  return !a.urdf.empty() && !a.srdf.empty() && !a.joint_log.empty() && (!a.wall_scene.empty() || !a.scene_pcd.empty()) &&
         a.lim.max_tcp_step_m > 0 && a.lim.max_joint_step_rad > 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  Args a;
  try {
    if (!parseArgs(argc, argv, a)) {
      std::cerr << "usage: collision_audit --urdf F --srdf F --joint-log F (--wall-scene F | --scene-pcd F) "
        "[--segments F] [--out F] [--padding M] [--base-pose X Y YAW] ...\n";
      return 2;
    }
    auto urdf = std::make_shared<urdf::Model>();
    if (!urdf->initFile(a.urdf)) { throw std::runtime_error("cannot parse URDF " + a.urdf); }
    auto srdf = std::make_shared<srdf::Model>();
    if (!srdf->initFile(*urdf, a.srdf)) { throw std::runtime_error("cannot parse SRDF " + a.srdf); }
    auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    auto scene = std::make_shared<planning_scene::PlanningScene>(model);   // its ACM is the SRDF's
    if (a.padding != 0.0) { scene->getCollisionEnvNonConst()->setPadding(a.padding); }

    std::vector<BoxSpec> boxes;
    std::string scene_desc;
    if (!a.wall_scene.empty()) {
      boxes = boxesFromWallScene(slurp(a.wall_scene), a.wall_thickness);
      scene_desc = "wall scene " + a.wall_scene.substr(a.wall_scene.find_last_of('/') + 1) + ", " +
        std::to_string(boxes.size()) + " wall boxes";
    } else {
      std::ifstream f(a.scene_pcd);
      if (!f) { throw std::runtime_error("cannot read " + a.scene_pcd); }
      boxes = boxesFromAsciiPcd(f, a.pcd_resolution);
      scene_desc = "point cloud " + a.scene_pcd.substr(a.scene_pcd.find_last_of('/') + 1) + ", " +
        std::to_string(boxes.size()) + " voxel boxes of " + std::to_string(a.pcd_resolution) + " m";
    }
    WorldInRobotFrame world(scene, boxes);

    std::ifstream jf(a.joint_log);
    if (!jf) { throw std::runtime_error("cannot read " + a.joint_log); }
    JointLog log = parseJointLogCsv(jf);
    if (log.samples.empty()) { throw std::runtime_error("joint log has no usable state"); }
    std::optional<double> wall_start = log.wall_start;
    {
      std::ifstream sc(a.joint_log + ".start.json");
      if (sc && !wall_start) { wall_start = parseStartJson(slurp(a.joint_log + ".start.json")); }
    }
    if (std::isfinite(a.wall_start)) { wall_start = a.wall_start; }

    ReportMeta meta;
    meta.padding_m = a.padding;
    meta.max_tcp_step_m = a.lim.max_tcp_step_m;
    meta.max_joint_step_rad = a.lim.max_joint_step_rad;
    meta.robot_description = "urdf " + a.urdf.substr(a.urdf.find_last_of('/') + 1) + ", srdf " +
      a.srdf.substr(a.srdf.find_last_of('/') + 1) + " (allowed-collision matrix from the SRDF only)";
    meta.scene_description = scene_desc;
    meta.skipped_states = log.skipped_rows;

    SegmentTable table;
    if (!a.segments.empty()) { table = parseSegmentsJson(slurp(a.segments)); }
    if (a.segments.empty() || table.windows.empty()) {
      meta.unverified_reasons.push_back(
        "no contact-stage window (manager.log segments): the tool pad on the wall counts as a collision everywhere");
    }
    if (!wall_start) {
      meta.unverified_reasons.push_back("no wall_start sidecar for the joint log: stage windows cannot be applied");
    }
    bool base_from_log = log.has_base;
    meta.base_pose_source = base_from_log ? "log" : "assumed";
    if (!base_from_log && !a.base_given) {
      meta.unverified_reasons.push_back("joint log has no base pose: the base is assumed at the origin of the scene frame");
    }

    // joint-log columns -> model variables
    std::set<std::string> vars(model->getVariableNames().begin(), model->getVariableNames().end());
    std::vector<int> col_ok(log.names.size(), 0);
    std::set<std::string> in_log;
    for (std::size_t k = 0; k < log.names.size(); ++k) {
      col_ok[k] = vars.count(log.names[k]) ? 1 : 0;
      if (col_ok[k]) { in_log.insert(log.names[k]); } else { meta.unknown_joints.push_back(log.names[k]); }
    }
    for (const auto * jm : model->getActiveJointModels()) {
      if (jm->getVariableCount() > 0 && !in_log.count(jm->getName())) { meta.unset_joints.push_back(jm->getName()); }
    }
    if (in_log.empty()) { throw std::runtime_error("none of the logged joints is a joint of the model"); }
    if (!meta.unset_joints.empty()) {
      std::string l;
      for (const auto & n : meta.unset_joints) { l += (l.empty() ? "" : ", ") + n; }
      meta.notes.push_back("joints of the model that are not in the log stay at their default position: " + l);
    }
    if (!model->hasLinkModel(a.tcp_link)) { throw std::runtime_error("no link " + a.tcp_link + " in the model"); }

    AuditConfig cfg;
    cfg.tool_links.clear();
    {
      std::stringstream ss(a.tool_links);
      std::string n;
      while (std::getline(ss, n, ',')) { if (!n.empty()) { cfg.tool_links.insert(n); } }
    }
    Auditor auditor(cfg, table, wall_start.has_value(), wall_start.value_or(0.0) + a.time_offset);

    auto & state = scene->getCurrentStateNonConst();
    collision_detection::CollisionRequest req;
    req.contacts = true;
    req.max_contacts = 1000;
    req.max_contacts_per_pair = 1;
    req.verbose = false;
    auto set_state = [&](const std::vector<double> & q) {
        for (std::size_t k = 0; k < q.size(); ++k) { if (col_ok[k]) { state.setVariablePosition(log.names[k], q[k]); } }
        state.update();
        return state.getGlobalLinkTransform(a.tcp_link).translation();
      };
    auto check = [&](double t, const std::vector<double> & q, const Eigen::Isometry3d & base, bool recorded) {
        set_state(q);
        world.place(base);
        collision_detection::CollisionResult res;
        scene->checkCollision(req, res, state);
        std::vector<ContactObs> obs;
        for (const auto & [names, contacts] : res.contacts) {
          for (const auto & c : contacts) {
            ContactObs o;
            o.a = names.first;
            o.b = names.second;
            // By name, not by c.body_type_*: those flags came back swapped in a real run (the robot link flagged as
            // the world object), which turned every pad-on-wall contact into a link_world collision.
            o.a_is_object = !model->hasLinkModel(o.a) && scene->getWorld()->hasObject(o.a);
            o.b_is_object = !model->hasLinkModel(o.b) && scene->getWorld()->hasObject(o.b);
            o.depth = std::abs(c.depth);
            obs.push_back(o);
          }
        }
        auditor.feed(t, obs, recorded);
      };
    auto base_of = [&](const JointSample & s) {
        return base_from_log ? basePose(s.base_x, s.base_y, s.base_yaw) : basePose(a.base[0], a.base[1], a.base[2]);
      };

    Eigen::Vector3d tcp_prev = set_state(log.samples[0].q);
    check(log.samples[0].t, log.samples[0].q, base_of(log.samples[0]), true);
    for (std::size_t i = 1; i < log.samples.size(); ++i) {
      const JointSample & p = log.samples[i - 1], & c = log.samples[i];
      Eigen::Vector3d tcp_next = set_state(c.q);
      Eigen::Isometry3d b0 = base_of(p), b1 = base_of(c);
      double dyaw = wrapAngle(c.base_yaw - p.base_yaw);
      if (!base_from_log) { dyaw = 0.0; }
      bool capped = false;
      int n = substeps(p.q, c.q, (tcp_next - tcp_prev).norm(), (b1.translation() - b0.translation()).norm(), dyaw,
          a.lim, &capped);
      if (capped) { ++meta.capped_gaps; }
      for (int s = 1; s < n; ++s) {
        double f = static_cast<double>(s) / n;
        std::vector<double> q(p.q.size());
        for (std::size_t k = 0; k < q.size(); ++k) { q[k] = p.q[k] + f * (c.q[k] - p.q[k]); }
        Eigen::Vector3d pos = b0.translation() + f * (b1.translation() - b0.translation());
        double yaw = p.base_yaw + f * dyaw;
        Eigen::Isometry3d bi = base_from_log ? basePose(pos.x(), pos.y(), yaw) : b0;
        check(p.t + f * (c.t - p.t), q, bi, false);
      }
      check(c.t, c.q, b1, true);
      tcp_prev = tcp_next;
    }
    if (meta.capped_gaps > 0) {
      meta.notes.push_back("some gaps between states hit the interpolation cap; a hole in the recording is not checked finely");
    }
    meta.notes.push_back("planning-model collision geometry only (URDF collision shapes plus padding), not the "
      "simulator's physics geometry; the scene is thin boxes (or voxels), the tool pad and mount are one link so a "
      "mount-body touch of the target inside a contact-stage window is allowed like the pad");
    meta.notes.push_back("joint states are the measured /joint_states (10 Hz recorder), interpolated linearly between them");

    auto summary = auditor.finish();
    std::string json = buildReportJson(summary, cfg, meta);
    std::ofstream o(a.out);
    if (!o) { throw std::runtime_error("cannot write " + a.out); }
    o << json << "\n";
    std::cout << "collision_audit: " << summary.events.size() << " collision event(s), " << summary.checked_states
              << " recorded + " << summary.interpolated_states << " interpolated states -> "
              << (summary.events.empty() ? "PASS" : "FAIL") << (meta.unverified_reasons.empty() ? ", verified" : ", NOT VERIFIED")
              << " (" << a.out << ")\n";
    if (!summary.events.empty()) { return 1; }
    return meta.unverified_reasons.empty() ? 0 : 3;
  } catch (const std::exception & e) {
    std::cerr << "collision_audit: " << e.what() << "\n";
    return 2;
  }
}
