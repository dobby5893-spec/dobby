#pragma once
#include "go2_surface_3d_planner/surface_graph.hpp"

namespace frontier_exploration_ros2 {
enum class RecoveryStartState {ready,needs_clearance,unsupported,contact};
struct RecoveryStartAssessment {
  RecoveryStartState state{RecoveryStartState::unsupported};
  double gap{-1};
};
// A deficit against the preferred margin alone must not interrupt narrow transit.
inline bool needsImmediateClearance(const RecoveryStartAssessment & start)
{
  return start.state==RecoveryStartState::contact ||
    (start.state==RecoveryStartState::needs_clearance && start.gap<.01-1e-9);
}
// A failed fallback only arms a probe at its own stationary origin. Consume
// one attempt until a real relocation, not on every failed planning tick.
struct NominalRecoveryProbe {
  double x{},y{},yaw{},since{-1},failed_at{-1},last_x{},last_y{};
  bool consumed{};
  void failed(double now,double sx,double sy) {
    if(since>=0 && std::hypot(sx-x,sy-y)<.01)failed_at=now;
  }
  bool stationary(double now,double px,double py,double heading) {
    if(consumed && std::hypot(px-last_x,py-last_y)>.10)consumed=false;
    if(since<0 || now<since || std::hypot(px-x,py-y)>.01 ||
       std::abs(std::remainder(heading-yaw,2*M_PI))>.03) {
      x=px;y=py;yaw=heading;since=now;failed_at=-1;
    }
    return !consumed && now-since>=2. && failed_at>=since &&
      now>=failed_at && now-failed_at<=10.;
  }
  void consume(){consumed=true;last_x=x;last_y=y;failed_at=-1;}
};

inline bool nominalExitAvailable(const octomap::OcTree & tree,
  go2_surface_3d_planner::SurfaceSearchConfig config,
  go2_surface_3d_planner::SurfacePoint start)
{
  using namespace go2_surface_3d_planner;
  if(config.infer_flat_support) {
    if(!configureSupportPlane(config,tree,start))return false;
    start.z-=config.support_reference_height;
  }
  const double target=std::max(.04,config.clearance_margin);
  config.snap_radius=0;config.clearance_margin=0;config.narrow_clearance_margin=0;
  SurfaceGraph graph(tree,config);
  const auto surface=graph.snapToSupportedSurface(start);
  return surface && graph.findClearanceRecovery(*surface,target,.06,false).has_value();
}

inline RecoveryStartAssessment assessRecoveryStart(
  const octomap::OcTree & tree,go2_surface_3d_planner::SurfaceSearchConfig config,
  const go2_surface_3d_planner::SurfacePoint & start)
{
  using namespace go2_surface_3d_planner;
  const double required=std::max(.01,config.clearance_margin);
  if(config.infer_flat_support && !configureSupportPlane(config,tree,start))return {};
  auto stance=start;
  if(config.infer_flat_support)stance.z-=config.support_reference_height;
  // Inspect the measured XY, without snapping sideways to a different pose.
  config.clearance_margin=0;config.narrow_clearance_margin=0;config.snap_radius=0;
  SurfaceGraph graph(tree,config);
  const auto surface=graph.snapToSupportedSurface(stance);
  if(!surface)return {};
  const auto diagnostic=graph.diagnosePose(*surface);
  if(!diagnostic.surface || !diagnostic.support)return {};
  if(diagnostic.gap<=1e-9)
    return {RecoveryStartState::contact,diagnostic.gap};
  return {diagnostic.gap<required?RecoveryStartState::needs_clearance:
    RecoveryStartState::ready,diagnostic.gap};
}
}
