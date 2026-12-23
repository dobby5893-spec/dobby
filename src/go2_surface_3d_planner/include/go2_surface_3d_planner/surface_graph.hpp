#ifndef GO2_SURFACE_3D_PLANNER__SURFACE_GRAPH_HPP_
#define GO2_SURFACE_3D_PLANNER__SURFACE_GRAPH_HPP_

#include <octomap/OcTree.h>
#include "go2_surface_3d_planner/surface_regions.hpp"

#include <cstddef>
#include <chrono>
#include <stdexcept>
#include <optional>
#include <limits>
#include <unordered_map>
#include <vector>
#include <string>

namespace go2_surface_3d_planner
{

struct SurfacePoint
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
};

struct SupportAvoidanceRegion {double x,y,z,radius;};

struct TurnExclusionRegion {double x,y,z,yaw,radius;};

// Temporary execution evidence, not occupied space. Translation and turns
// toward the retained heading remain possible; large turns need room elsewhere.
inline bool violatesTurnExclusion(
  const SurfacePoint & a,const SurfacePoint & b,const TurnExclusionRegion & region)
{
  const double turn=std::remainder(b.yaw-a.yaw,2*M_PI);
  if(std::abs(turn)<1e-8)return false;
  const double dx=b.x-a.x,dy=b.y-a.y,length2=dx*dx+dy*dy;
  const double t=length2>1e-12?std::clamp(
    ((region.x-a.x)*dx+(region.y-a.y)*dy)/length2,0.,1.):0.;
  if(std::hypot(a.x+t*dx-region.x,a.y+t*dy-region.y)>region.radius)return false;
  const double allowed=std::max(.12,std::abs(std::remainder(a.yaw-region.yaw,2*M_PI)));
  const int steps=std::max({1,static_cast<int>(std::ceil(std::sqrt(length2)/.02)),
    static_cast<int>(std::ceil(std::abs(turn)/.03))});
  for(int i=0;i<=steps;++i) {
    const double u=double(i)/steps;
    if(std::hypot(a.x+u*dx-region.x,a.y+u*dy-region.y)<=region.radius &&
       std::abs(a.z+u*(b.z-a.z)-region.z)<=.15 &&
       std::abs(std::remainder(a.yaw+u*turn-region.yaw,2*M_PI))>allowed+1e-8)return true;
  }
  return false;
}

struct SurfaceSearchConfig
{
  double xy_resolution{0.10};
  double z_resolution{0.05};
  double collision_radius{0.21};
  double cylinder_offset{0.10};
  int yaw_bins{32};
  double body_bottom{0.15};
  double body_height{0.48};
  double clearance_margin{0.01};
  // Zero disables fallback. It never changes the collision model or support rules.
  double narrow_clearance_margin{0.0};
  double preferred_clearance{0.20};
  double clearance_weight{2.0};
  double turn_cost_weight{0.10};
  double sweep_resolution{0.02};
  double sweep_angle{0.05235987755982989};
  double support_probe_depth{0.16};
  double max_step_height{0.12};
  double snap_radius{0.60};
  double snap_vertical_range{0.55};
  double search_padding_xy{1.50};
  double search_padding_z{0.35};
  double vertical_cost_weight{2.0};
  double goal_tolerance{0.16};
  int max_iterations{250000};
  bool require_known_clearance{false};
  bool infer_flat_support{false};
  bool flat_support_requires_prior{false};
  std::vector<SurfaceExclusionRegion> excluded_regions{};
  std::vector<TurnExclusionRegion> turn_exclusions{};
  std::vector<SupportAvoidanceRegion> support_avoidance{};
  // Explicit continuous slab prior: map pose xyz+xyzw, half extents xy, height tolerance.
  // Empty by default. This is scene knowledge, not an inferred absence of holes.
  std::vector<double> continuous_floor_region{};
  double flat_support_height{std::numeric_limits<double>::quiet_NaN()};
  double support_reference_height{0.21};
  double flat_support_origin_x{0.0};
  double flat_support_origin_y{0.0};
  double flat_support_slope_x{0.0};
  double flat_support_slope_y{0.0};
  double flat_support_radius{4.0};
  std::chrono::steady_clock::time_point search_deadline{
    std::chrono::steady_clock::time_point::max()};
};

// Floor3D's configured transit fallback, bounded by the existing hard minimum.
std::optional<double> narrowTransitMargin(const SurfaceSearchConfig & config);

enum class MotionFailure {None, Support, Collision, Clearance, UnknownClearance,
  Height, Turn, Timeout};
const char * motionFailureName(MotionFailure failure);

// Counts are per rejected edge or margin attempt, not failed navigation goals.
// A sample index is local to its segment. -1 means no sample was evaluated.
struct SearchDiagnostics {
  size_t passes{}, start_snap{}, goal_snap{}, sweeps{}, collision{}, support{},
    clearance{}, unknown{}, timeouts{}, guide{}, no_path{};
  size_t failed_narrow_from_start{};
  size_t enlargements{}, guide_nodes{}, guide_reached{}, guide_limited{}, forward_nodes{};
  const char * stage{"surface_snap"};
  const char * first{nullptr};
  SurfacePoint first_point{};
  double first_margin{},last_margin{};
  size_t turn_rejections{};
  struct Attempt {double margin{},resolution{};size_t snaps{},turns{};const char * first{};};
  Attempt attempts[3]{};
  size_t attempt_count{};
  void rejectAt(const char * reason,const SurfacePoint & point,int i=-1) {
    if(!first)first_point=point;
    note(reason,i);
  }
  int sample{-1};
  double start_gap{std::numeric_limits<double>::quiet_NaN()};
  void note(const char * stage,int point=-1) {
    if(!first){first=stage;sample=point;}
  }
  void merge(const SearchDiagnostics & other);
  std::string summary() const;
};

struct MotionCheck {
  MotionFailure failure{MotionFailure::None};
  double minimum_gap{std::numeric_limits<double>::infinity()};
  bool complete_gap{false};
  // Keep the first sample independently of the strongest rejection on the edge.
  int sample{-1}, probes{-1};
  bool center{};
  SurfacePoint point{};
  double gap{std::numeric_limits<double>::quiet_NaN()};
  MotionFailure first_failure{MotionFailure::None};
};

struct SurfacePathMap {
  const octomap::OcTree * tree;
  SurfaceSearchConfig config;
};

struct SurfacePathFailure {
  std::size_t map_index, segment;
  SurfacePoint from, to;
  MotionCheck motion;
  double margin;
};

struct SurfacePathCheck {
  std::optional<double> effective_margin;
  std::optional<SurfacePathFailure> nominal_failure, narrow_failure;
};

// Recheck the unchanged path on every supplied map at one common margin.
SurfacePathCheck verifySurfacePath(const std::vector<SurfacePathMap> & maps,
  const std::vector<SurfacePoint> & points);

class SurfaceSearchTimeout : public std::runtime_error
{
public:
  SurfaceSearchTimeout() : std::runtime_error("3D search time budget exceeded") {}
};
struct SupportPlane
{
  double height, origin_x, origin_y, slope_x, slope_y;
};

std::optional<SupportPlane> estimateSupportPlane(
  const octomap::OcTree & tree, const SurfacePoint & robot, double reference_height = 0.21);
std::optional<double> inferSupportPlane(
  const octomap::OcTree & tree, const SurfacePoint & robot, double reference_height = 0.21);
std::optional<SupportPlane> continuousFloorPlane(
  const SurfaceSearchConfig & config, const SurfacePoint & point);
bool configureSupportPlane(
  SurfaceSearchConfig & config, const octomap::OcTree & tree, const SurfacePoint & robot);
bool restoreCompatibleSupportPlane(
  SurfaceSearchConfig & config, const SurfaceSearchConfig & prior, const SurfacePoint & robot);

// Autonomous boundary targets may need an observation point inside mapped space.
// Every returned endpoint has a verified full-body support-connected path.
std::optional<SurfacePoint> selectExplorationGoal(
  const octomap::OcTree & tree, SurfaceSearchConfig config,
  const SurfacePoint & start, const SurfacePoint & requested, double max_retreat = 1.5);

class SurfaceGraph
{
public:
  explicit SurfaceGraph(const octomap::OcTree & tree, SurfaceSearchConfig config);

  std::optional<SurfacePoint> snapToSurface(const SurfacePoint & requested) const;
  std::optional<SurfacePoint> snapToSupportedSurface(const SurfacePoint & requested) const;
  bool isClearanceRecoveryMotionValid(const SurfacePoint & start,const SurfacePoint & end) const;
  bool isWalkableSurface(const SurfacePoint & point) const;
  struct PoseDiagnostics {bool surface, support, clearance; double gap;};
  PoseDiagnostics diagnosePose(const SurfacePoint & point) const
  {return {hasSurface(point),hasSupport(point),hasClearance(point),bodyClearance(point)};}

  enum class CloudSupport {confirmed, unknown, drop};
  CloudSupport inspectCloudSupport(const SurfacePoint & point) const;
  struct Limiter {double x{NAN},y{NAN},z{NAN}; int cylinder{};};
  Limiter nearestLimiter(const SurfacePoint & point) const;
  double bodyClearanceAt(const SurfacePoint & point) const;
  // Recovery-only zero-margin graph. Keep support, reduce each existing overlap,
  // introduce no new contact, and retain short improving prefixes.
  std::optional<SurfacePoint> findClearanceRecovery(
    const SurfacePoint & start, double required_margin, double max_distance,
    bool allow_partial = false, std::optional<double> direction_lock = {},
    std::optional<SurfacePoint> terminal = {}) const;
  bool isMotionValid(const SurfacePoint & start, const SurfacePoint & end) const;
  size_t rejectedSweeps() const {return diagnostics_.sweeps;}
  const SearchDiagnostics & diagnostics() const {return diagnostics_;}
  MotionCheck inspectMotion(const SurfacePoint & start, const SurfacePoint & end) const;
  std::vector<SurfacePoint> plan(
    const SurfacePoint & requested_start,
    const SurfacePoint & requested_goal) const;

private:
  void checkSearchBudget() const;
  struct Key
  {
    int x{0};
    int y{0};
    int z{0};
    int yaw{0};
    bool operator==(const Key & other) const noexcept;
  };

  struct KeyHash
  {
    std::size_t operator()(const Key & key) const noexcept;
  };

  Key pointToKey(const SurfacePoint & point) const;
  SurfacePoint keyToPoint(const Key & key) const;
  bool occupied(double x, double y, double z) const;
  bool known(double x, double y, double z) const;
  bool hasSupport(const SurfacePoint & point, MotionCheck * detail=nullptr) const;
  bool hasSurface(const SurfacePoint & point) const;
  bool hasPrimarySurface(const SurfacePoint & point) const;
  double supportHeightAt(const SurfacePoint & point) const;
  bool hasClearance(const SurfacePoint & point) const;
  double bodyClearance(const SurfacePoint & point) const;
  struct ClearanceDetails {bool known{true}, body_collision{false}; Limiter limiter{};};
  double bodyClearance(const SurfacePoint & point, ClearanceDetails * details) const;
  bool checkMotion(const SurfacePoint & start, const SurfacePoint & end, MotionCheck * details) const;
  bool walkable(const Key & key) const;
  std::vector<SurfacePoint> planAtMargin(const SurfacePoint & start, const SurfacePoint & goal) const;
  std::vector<Key> neighbors(const Key & key, const Key & min_key, const Key & max_key) const;

  const octomap::OcTree & tree_;
  SurfaceSearchConfig config_;
  mutable SearchDiagnostics diagnostics_;
  mutable std::unordered_map<Key, bool, KeyHash> walkability_cache_;
  mutable std::unordered_map<Key, double, KeyHash> clearance_cache_;
};

}  // namespace go2_surface_3d_planner

#endif  // GO2_SURFACE_3D_PLANNER__SURFACE_GRAPH_HPP_
