#include <rclcpp/rclcpp.hpp>
#pragma once
#include "frontier_exploration_ros2/residual_region_audit.hpp"
#include "frontier_exploration_ros2/region_observation_task.hpp"
#include <set>
#include <deque>
namespace frontier_exploration_ros2 {
// A failed action is never evidence of stationarity. Require distinct
// measured poses spanning the stop window, checked on both current maps.
struct StationStopWindow {
 static constexpr std::chrono::milliseconds poll_period{100};
 double since=-1,last=-1,x=0,y=0,z=0,yaw=0;
 bool sample(double stamp,double px,double py,double pz,double angle,
             bool matched,bool healthy,bool paired,bool live){
   if(!matched || !healthy || !paired || !live || !std::isfinite(stamp+px+py+pz+angle)){
     since=last=-1;return false;
   }
   if(since<0 || stamp<last || stamp-last>.5 || std::hypot(px-x,py-y)>.01 ||
      std::abs(pz-z)>.01 || std::abs(std::remainder(angle-yaw,2*M_PI))>.02){
     x=px;y=py;z=pz;yaw=angle;since=stamp;
   }
   last=stamp;
   return stamp-since>=.6;
 }
};
inline bool dispatchTfFresh(int64_t age_ns) {
 return age_ns>=-100000000LL && age_ns<=500000000LL;
}
inline void sealSpatialDependency(AuditMapEvidence & evidence,MapDependency dependency,
 const PairedFloorMap & pair)
{
 const OccupancyGrid2d grid(pair.floor);
 dependency.floor_hash=regionalFloorDigest(grid,dependency,auditReachability(grid,evidence));
 const auto [bottom,top]=*evidence.spatial_band;
 dependency.octomap_hash=observedVolumeDigest(*pair.tree,dependency,bottom,top);
 evidence.dependencies.push_back(dependency);
}
// Once accepted by Nav2, the pose and planning dependencies are historical.
// The controller owns live forward sweeps, including after a new Nav2 plan.
inline bool residualExecutionCurrent(const AuditMapEvidence & sent,const PairedFloorMap & current)
{
  const auto & v=current.version;
  return current.floor && v.scope==sent.version.scope &&
    v.octomap_generation>=sent.version.octomap_generation &&
    v.floor_map_generation>=sent.version.floor_map_generation &&
    (v.octomap_generation!=sent.version.octomap_generation || v.source_digest==sent.version.source_digest) &&
    (v.floor_map_generation!=sent.version.floor_map_generation || v.floor_digest==sent.version.floor_digest) &&
    floorSchemaDigest(*current.floor)==sent.schema;
}

inline const char * spatialVersionFailure(const AuditMapEvidence & evidence,const PairedFloorMap & pair)
{
 const auto & old=evidence.version;const auto & current=pair.version;
 if(old.scope.task!=current.scope.task)return "task_mismatch";
 if(!(old.scope==current.scope))return "session_or_producer_mismatch";
 if(old.octomap_generation>current.octomap_generation || old.floor_map_generation>current.floor_map_generation)
  return "map_generation_regression";
 if((old.octomap_generation==current.octomap_generation && old.source_digest!=current.source_digest) ||
    (old.floor_map_generation==current.floor_map_generation && old.floor_digest!=current.floor_digest))
  return "map_source_mismatch";
 if(evidence.schema!=floorSchemaDigest(*pair.floor) ||
    std::abs(evidence.floor_z-pair.floor->info.origin.position.z)>1e-6)return "floor_schema_changed";
 if(!evidence.present())return "candidate_generation_missing";
 if(evidence.dependencies.empty())return "candidate_dependencies_missing";
 if(!mapEvidenceVersionCompatible(evidence,pair))return "candidate_version_incompatible";
 return nullptr;
}
inline const char * spatialMapFailure(const AuditMapEvidence & evidence,const PairedFloorMap & pair,
 const octomap::OcTree * live)
{
 if(const auto reason=spatialVersionFailure(evidence,pair))return reason;
 if(!evidence.spatial_band) {
  for(const auto & dependency:evidence.dependencies)if(!dependencyUnchanged(dependency,evidence,pair,live))
    return "geometry_or_reachability_changed";
  return nullptr;
 }
 const auto [bottom,top]=*evidence.spatial_band;
 const OccupancyGrid2d grid(pair.floor);
 const auto membership=auditReachability(grid,evidence);
 for(const auto & dependency:evidence.dependencies) {
  if(regionalFloorDigest(grid,dependency,membership)!=dependency.floor_hash)return "floor_reachability_changed";
  if(!dependency.octomap_hash || observedVolumeDigest(*pair.tree,dependency,bottom,top)!=dependency.octomap_hash ||
     (live && observedVolumeDigest(*live,dependency,bottom,top)!=dependency.octomap_hash))
    return "relevant_geometry_changed";
 }
 return nullptr;
}
inline bool spatialEvidenceCurrent(const AuditMapEvidence & evidence,const PairedFloorMap & pair,const octomap::OcTree * live)
{
 return !spatialMapFailure(evidence,pair,live);
}
using ResidualPose=go2_surface_3d_planner::SurfacePoint;
enum class SpatialOutcome {Ready,Occluded,OutsideFov,SupportUnverified,MapInsufficient,NoRoute,Timeout,
 NavigationFailed,LocalizationInvalid,ObservedNoGain,ObservedGain,EntranceUpdated,StaleMap};
inline const char * spatialOutcomeName(SpatialOutcome s) {
 switch(s) {
 case SpatialOutcome::Ready:return "ready";case SpatialOutcome::Occluded:return "occluded";
 case SpatialOutcome::OutsideFov:return "outside_fov";case SpatialOutcome::SupportUnverified:return "support_unverified";
 case SpatialOutcome::MapInsufficient:return "map_insufficient";case SpatialOutcome::NoRoute:return "no_route";case SpatialOutcome::Timeout:return "verification_deferred";
 case SpatialOutcome::NavigationFailed:return "navigation_failed";case SpatialOutcome::LocalizationInvalid:return "localization_invalid";
 case SpatialOutcome::ObservedNoGain:return "observed_no_gain";case SpatialOutcome::ObservedGain:return "observed_gain";
 case SpatialOutcome::EntranceUpdated:return "entrance_updated";
 default:return "stale_map";
 }
}
struct SpatialAttempt {
 bool needsRetry(unsigned limit)const {
  return !arrived && ((outcome==SpatialOutcome::Timeout && retries<limit) ||
                      (outcome==SpatialOutcome::NoRoute && retries==0));
 }
 int cell{-1};ResidualPose pose;SpatialOutcome outcome{SpatialOutcome::Timeout};
 std::vector<int> visible_cells;unsigned retries{0};uint64_t coverage_hash{0};size_t visible_count{0};
 uint64_t observed_geometry{0};
 double information_score{0},route_length{0};
 // A transit endpoint never substitutes for the observation pose.
 std::optional<ResidualPose> prefix;
 double remaining_arc{std::numeric_limits<double>::infinity()};
 const ResidualPose & destination()const{return prefix?*prefix:pose;}
 std::vector<uint64_t> expected_voxels;
 std::vector<uint64_t> changed_voxels;
 MapVersion observation_version;
 int64_t observation_source_stamp{0};
 std::optional<geometry_msgs::msg::Pose> measured_sensor_pose;
 MapDependency region_bounds;
 uint64_t changed_digest{0};
 std::string terminal_reason;
 size_t free_voxels{0},occupied_voxels{0};double free_area{0},occupied_area{0},union_area{0},volume{0};
 size_t new_coverage{0};
 int ingress_review{0};
 bool projection_only{false},nav_checked{false},arrived{false},fresh_cloud{false};double verified_at{0};
};
// Measured prefixes and partial ingress scans can retain a region. The retained pose is
// a request for fresh planning, never a reusable clearance or visibility proof.
struct EmptyReviewWindow {
 int64_t last{},first{};
 unsigned empty{},hidden{};
 const char * observe(int64_t stamp,bool predicted) {
   if(stamp<=last)return nullptr;
   if(!empty)first=stamp;
   last=stamp;++empty;hidden=predicted?0:hidden+1;
   if(hidden>=3)return "visibility_lost";
   if(empty>=8 && stamp-first>=10000000000LL)return "empty_scan_limit";
   return nullptr;
 }
};
struct ReviewMisses {
 struct Sight {
   octomap::point3d origin;
   std::vector<int> targets;
   uint64_t evidence{},generation{},previous{};
   int64_t stamp{},since{};
   unsigned streak{};
   VisibilitySensor sensor;
   using Samples=std::map<std::array<int,3>,int>;
   Samples baseline;
   bool update(uint64_t gen,int64_t ns,bool changed,bool clear){
     if(gen<=generation || ns<=stamp)return false;
     generation=gen;stamp=ns;
     if(!changed || !clear){streak=0;return false;}
     if(!streak++)since=ns;
     return streak>=3 && ns-since>=1000000000LL;
   }
   // Only the actual beams up to first obstruction matter. Other observed
   // entrances, log odds and octree subdivision never invalidate a miss.
   uint64_t digest(const PairedFloorMap & pair,const FloorIngressModel & body,Samples * samples=nullptr) const {
     uint64_t h=floorSchemaDigest(*pair.floor);
     const OccupancyGrid2d grid(pair.floor);
     mapHashDouble(h,pair.tree->getResolution());
     thread_local octomap::KeyRay ray;
     for(int cell:targets){
       if(cell<0 || size_t(cell)>=pair.floor->data.size())return 0;
       const auto [x,y]=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
       mapHashMix(h,cell);mapHashMix(h,uint8_t(pair.floor->data[cell]));
       if(samples)(*samples)[{-1,cell,0}]=pair.floor->data[cell];
       for(double f:{0.,.5,1.}){
         const double z=grid.map().info.origin.position.z+body.bottom+f*(body.height-body.bottom);
         const octomap::point3d end(x,y,z);
         if(!pair.tree->computeRayKeys(origin,end,ray))return 0;
         auto sample=[&](const auto & key){
           const auto * n=pair.tree->search(key);
           const bool hit=n && pair.tree->isNodeOccupied(n);
           if(samples)(*samples)[{key[0],key[1],key[2]}]=hit?2:n?1:0;
           mapHashMix(h,hit?2:n?1:0);return hit;
         };
         if(!std::any_of(ray.begin(),ray.end(),sample))sample(pair.tree->coordToKey(end));
       }
     }
     return h;
   }
 };
 std::map<int,Sight> views;
 void refresh(const PairedFloorMap & pair,const FloorIngressModel & body,std::set<int> & excluded,
              const rclcpp::Logger * logger=nullptr);

};
struct ResidualCommitment {
 // Every continued prefix must beat the last reached arc by minimum_progress.
 // This is only a backstop for very long or repeatedly rebound journeys.
 static constexpr unsigned max_prefixes=40;
 static constexpr double minimum_progress=.15;
 uint64_t region{};
 SpatialAttempt view;
 unsigned reached{};
 double arrived_at{};
 unsigned replans{};
 bool alternate{};
 bool region_only{false},pending_refresh{false};
 unsigned stations{};
 static constexpr unsigned max_stations=6;
 // Scoped to one supplementary observation. Never a visit or a map obstacle.
 static constexpr unsigned max_reselections=3;
 std::set<int> station_vetoes{};
 unsigned execution_vetoes{};
 unsigned dispatch_retries{};
 bool retryDispatch(bool healthy) {
   if(!healthy || dispatch_retries>=2 || stations>=max_stations || reached>=max_prefixes)return false;
   ++dispatch_retries;
   const int id=view.ingress_review;
   view=SpatialAttempt{};view.ingress_review=id;
   region_only=true;alternate=false;
   return true;
 }
 bool vetoExecution(int cell,bool safe) {
   if(!safe || cell<0 || pending_refresh || execution_vetoes>=2 ||
      stations+execution_vetoes+1>=max_stations || station_vetoes.count(cell))return false;
   const auto review=view.ingress_review;
   view=SpatialAttempt{};view.ingress_review=review;region_only=true;
   alternate=false;replans=0;
   station_vetoes.insert(cell);++execution_vetoes;
   return true;
 }
 bool handoff_pending{};
 ResidualPose parked_pose{};
 SpatialAttempt parked_view{};
 static bool handoffAllowed(double xy,bool parked,double gain,bool dual) {
   return parked && xy<=.10 && gain>minimum_progress && dual;
 }
 unsigned refresh_misses{0};
 enum class Binding {Ready,Pending,Expired,Retired,Terminal};
 Binding bind(bool accepted,bool pending,bool terminal,bool installed) {
  if(terminal)return Binding::Terminal;
  if(accepted){pending_refresh=false;refresh_misses=0;return Binding::Ready;}
  if(!pending)return Binding::Retired;
  // A poll of the same source is not another completed inventory.
  if(pending_refresh && installed && ++refresh_misses>=2)return Binding::Expired;
  pending_refresh=true;
  if(!region_only) {
   const int review=view.ingress_review;
   view=SpatialAttempt{};view.ingress_review=review;
   region_only=true;alternate=false;replans=0;
  }
  return Binding::Pending;
 }
 // Replan per stance, but bound the number of replacements per leg.
 unsigned replacements{};
 bool adoptAlternate(const SpatialAttempt & next) {
  if(!alternate || region_only || pending_refresh || replacements>=max_reselections ||
     next.cell<0 || station_vetoes.count(next.cell) || reject(next))return false;
  station_vetoes.insert(view.cell);
  // Selection does not earn progress. Keep the last reached arc until arrival.
  const double prior=view.remaining_arc;
  view=next;view.remaining_arc=prior;
  ++replacements;
  replans=0;alternate=false;
  return true;
 }
 bool retry() {
  if(alternate)return false;
  if(replans<2)++replans;
  else if(replacements<max_reselections)alternate=true;
  else return false;
  return true;
 }
 bool matches(uint64_t id,int review)const {
  return region==id && view.ingress_review==review;
 }
 // Only rebind a candidate for validation. Epoch changes never certify a
 // route, a negative search result, or an observation.
 bool rebindCandidate(uint64_t id,int review,const std::vector<int> & planned,
   const std::vector<int> & remaining,bool same_core,const SpatialAttempt & candidate,
   uint64_t current,uint64_t & epoch)const {
   if(!matches(id,review) || pending_refresh || !same_core || remaining.empty() ||
      planned!=remaining || candidate.ingress_review!=review ||
      station_vetoes.count(candidate.cell) || (!region_only && reject(candidate)))return false;
   epoch=current;
   return true;
 }
 const char * reject(const SpatialAttempt & next)const {
  if(next.ingress_review!=view.ingress_review)return "review_changed";
  if(alternate && next.cell==view.cell)return "same_failed_view";
  if(!alternate && (next.cell!=view.cell ||
     std::hypot(next.pose.x-view.pose.x,next.pose.y-view.pose.y)>1e-5 ||
     std::abs(std::remainder(next.pose.yaw-view.pose.yaw,2*M_PI))>1e-5))
    return "view_changed";
  if(next.prefix && (!std::isfinite(next.remaining_arc) ||
     next.remaining_arc+minimum_progress>=view.remaining_arc))return "arc_not_decreasing";
  return nullptr;
 }
};
struct SpatialRegion {
 std::set<int> station_vetoes{};
 // Only present in the worker copy. Consume before updating the region book.
 std::shared_ptr<const SpatialAttempt> continuation;
 bool alternate{};
 ResidualRegion region;std::vector<int> frontier;
 std::vector<ResidualRegion> verified_partitions;
 bool checked_partitions{false};
 size_t verifiedPartitionCells()const {
  size_t count=0;for(const auto & part:verified_partitions)count+=part.cells.size();
  return count;
 }
 int ingress_review{0};
 bool stance_exhausted{false};
 uint64_t view_geometry{0};
 bool projection_only{false},transition{false},enumerated{false},verified_enclosed{false};
 // Immutable XY order only. A cache hit never certifies support or motion.
 std::shared_ptr<const std::vector<int>> order;
 int cursor{0},scan_remaining{-1};
 double retry_visited_at{0};double spent{0},cooldown_until{0};uint64_t dependency_hash{0},input_hash{0},executions{0},round_progress{0};unsigned rounds{0};
 ObservabilityModel proof_model;
 uint64_t proof_geometry_digest{0};double proof_max_step{0};
 std::optional<MapDependency> route_dependency;
 std::optional<std::pair<double,double>> route_height_band;
 std::optional<std::pair<double,double>> route_origin;std::set<std::pair<int64_t,int64_t>> evaluated_origins;
 std::map<int,SpatialAttempt> attempts;
 std::vector<std::pair<int,SpatialOutcome>> rejected;unsigned retry_limit{4};
 bool resolved()const {
  return transition || region.state=="verified_inaccessible";
 }
 bool schedulable(double budget)const {
  if(resolved() || region.state=="provisional_inaccessible" || region.state=="awaiting_ingress" || verified_enclosed || region.observation_proof ||
     (!verified_partitions.empty() && verifiedPartitionCells()==region.cells.size()) || spent>=budget)return false;
  if(stance_exhausted && attempts.empty())return false;
  if(!enumerated)return true;
  for(const auto & a:attempts)if(a.second.outcome==SpatialOutcome::Ready || a.second.needsRetry(retry_limit))return true;
  return false;
 }
 std::string classification(double budget)const {
  if(transition)return "transition";
  if(region.state=="awaiting_ingress")return "unverified";
  if(region.state=="verified_inaccessible" || region.state=="provisional_inaccessible")return region.state;
  if(region.observation_proof)return "verified_unobservable";
  if(verified_enclosed)return "verified_enclosed";
  if(spent>=budget)return "verification_deferred";
  for(const auto & [cell,attempt]:attempts) {
   (void)cell;
   if(attempt.outcome==SpatialOutcome::Ready)return "actionable";
  }
  if(!enumerated)return "unverified";
  bool nav=false,support=false,map=false,fov=false,timeout=false,route=false,observed=false,hidden=false;
  for(const auto & entry:attempts) {
   switch(entry.second.outcome) {
   case SpatialOutcome::Ready:return "actionable";
   case SpatialOutcome::Timeout:timeout=true;break;
   case SpatialOutcome::SupportUnverified:support=true;break;
   case SpatialOutcome::MapInsufficient:map=true;break;
   case SpatialOutcome::OutsideFov:fov=true;break;
   case SpatialOutcome::NavigationFailed:case SpatialOutcome::LocalizationInvalid:case SpatialOutcome::StaleMap:nav=true;break;
   case SpatialOutcome::NoRoute:route=true;break;
   case SpatialOutcome::ObservedNoGain:case SpatialOutcome::ObservedGain:observed=true;break;
   case SpatialOutcome::EntranceUpdated:map=true;break;
   default:hidden=true;break;
   }
  }
  if(timeout)return "verification_deferred";
  for(const auto & r:rejected) {
   timeout|=r.second==SpatialOutcome::Timeout;route|=r.second==SpatialOutcome::NoRoute;
   support|=r.second==SpatialOutcome::SupportUnverified;
   map|=r.second==SpatialOutcome::MapInsufficient;fov|=r.second==SpatialOutcome::OutsideFov;
   hidden|=r.second==SpatialOutcome::Occluded;
  }
  if(timeout)return "verification_deferred";
  if(nav)return "blocked_navigation";
  if(support)return "blocked_support";
  if(map)return "map_insufficient";
  if(fov)return "outside_fov";
  if(observed)return "observed_no_gain";
  if(route)return "no_route";
  return hidden?"occluded":"no_known_access";
 }
};
struct ReviewTrace {
 uint64_t planned{},current{},live_sequence{};
 size_t map{};
 int segment{-1};
 go2_surface_3d_planner::MotionCheck motion;
 double margin{};
 const char * phase{"input"};
 bool refreshed_origin{},aligned_stop{};
 ResidualPose from{},to{};
};
inline const char * reviewViewFailure(bool excluded,const std::vector<int> & current,
 const std::vector<int> * planned) {
 if(excluded)return "excluded_cell";
 if(current.empty())return "empty_visible_set";
 if(planned && std::none_of(current.begin(),current.end(),[&](int i){
    return std::binary_search(planned->begin(),planned->end(),i);}))return "no_common_entrance";
 return nullptr;
}
struct SpatialPlan {
 const char * view_failure{nullptr};
 int view_cell{-1};
 std::vector<int> planned_visible,predicted_visible;
 const char * stage{"stance_filter"};
 struct Timeout {const char * stage;double ms;size_t reverse,forward;int cell;};
 std::vector<Timeout> deadlines;
 go2_surface_3d_planner::SearchDiagnostics search;

 struct Rejections {
  size_t sweeps{0},no_path{0},route_timeout{0};
  size_t footprint{0}, support{0}, collision{0}, clearance{0}, height{0}, stance{0}, origin_support{0};
 } rejection;
 SpatialRegion region;AuditMapEvidence evidence;uint64_t epoch{0};
 bool continuing{false};
 size_t ranked_stances{},gain_stances{};
 double rank_ms{};
 double elapsed{0}, stance_ms{0.}, route_ms{0.};bool complete_input{true};
 std::optional<SpatialAttempt> selected;
 // Only the winning route crosses the worker boundary. Never cache it as proof.
 std::vector<ResidualPose> selected_path;
};
// Incremental work keeps only compact regional evidence, never historical trees.
class ActiveResidualBook {
public:
 static constexpr size_t history_limit=256;
 struct Visit {uint64_t region;SpatialAttempt attempt;};
 std::deque<Visit> history;
 std::map<uint64_t,SpatialRegion> regions;
 void record(uint64_t region,SpatialAttempt attempt) {
  static constexpr size_t coverage_limit=128;
  if(attempt.visible_cells.size()>coverage_limit || !attempt.arrived || !attempt.fresh_cloud)
   attempt.visible_cells={};
  else std::sort(attempt.visible_cells.begin(),attempt.visible_cells.end());
  if(attempt.expected_voxels.size()>512)attempt.expected_voxels={};
  if(attempt.changed_voxels.size()>512)attempt.changed_voxels={};
  history.push_back({region,std::move(attempt)});
  if(history.size()>history_limit)history.pop_front();
 }
 std::vector<SpatialAttempt> recentVisits(double now,double cooldown)const {
  std::vector<SpatialAttempt> visits;
  for(const auto & v:history)if(v.attempt.arrived && now>=v.attempt.verified_at && now-v.attempt.verified_at<cooldown)
   visits.push_back(v.attempt);
  return visits;
 }
 std::vector<SpatialAttempt> completedVisits(double now,double cooldown)const {
  auto visits=recentVisits(now,cooldown);
  for(const auto & v:history)if(v.attempt.arrived && v.attempt.fresh_cloud && v.attempt.observed_geometry &&
    now>=v.attempt.verified_at+cooldown && now>=v.attempt.verified_at)
   visits.push_back(v.attempt);
  return visits;
 }
 void releaseVisitedCooldown(double now) {
  for(auto & item:regions) {
   auto & r=item.second;
   if(!r.resolved() && r.region.state!="provisional_inaccessible" && r.retry_visited_at>0 && now>=r.retry_visited_at && r.enumerated) {
    r.retry_visited_at=0;r.enumerated=false;r.scan_remaining=-1;
   }
  }
 }
 uint64_t revision{0},last_region{0};
 void clear(){regions.clear();history.clear();schema_=0;scope_={};++revision;last_region=0;}
 void sync(const ResidualLayout & layout,const PairedFloorMap & pair,
   const ExplorationBoundaryPolygon & boundary,double margin,double padding,
   double bottom_offset=-.4,double top_offset=1.2) {
  const auto schema=floorSchemaDigest(*pair.floor);
  if(schema_ && (schema_!=schema || !(scope_==pair.version.scope)))clear();
  schema_=schema;scope_=pair.version.scope;
  std::set<uint64_t> alive;OccupancyGrid2d grid(*pair.floor);
  // Fixed map-frame origin for cache identity. Changing the robot's pose alone
  // does not erase completed spatial observations.
  (void)boundary;(void)margin;
  std::vector<uint8_t> membership(grid.getSizeX()*grid.getSizeY(),0);
  for(int cell:layout.reachable)membership[cell]=1;
  for(const auto & w:layout.work) {
   const auto d=dependency(w.region,grid,padding);
   // Stance enumeration covers a four-metre viewing annulus. Only
   // changes at the target/entrance can invalidate its cursor mid-pass.
   // Changes in the outer view area request a second pass after exhaustion.
   const auto local=dependency(w.region,grid,padding,0.);
   auto h=regionalFloorDigest(grid,local,membership);
   const double floor_z=pair.floor->info.origin.position.z;
   mapHashMix(h,observedVolumeDigest(*pair.tree,local,floor_z+bottom_offset,floor_z+top_offset));
   mapHashMix(h,w.stair);
   auto views=regionalFloorDigest(grid,d,membership);
   mapHashMix(views,observedVolumeDigest(*pair.tree,d,floor_z+bottom_offset,floor_z+top_offset));
   mapHashMix(h,w.region.state=="verified_inaccessible");mapHashMix(h,w.projection_only);
   mapHashMix(h,w.region.state=="provisional_inaccessible");
   mapHashMix(h,w.region.state=="awaiting_ingress");
   for(int cell:w.frontier)mapHashMix(h,cell);
   alive.insert(w.region.id);auto it=regions.find(w.region.id);
   const bool checked=it!=regions.end() && (it->second.verified_enclosed ||
     it->second.region.observation_proof || !it->second.verified_partitions.empty());
   const bool proof_current=checked && it->second.proof_geometry_digest &&
     it->second.proof_geometry_digest==proofRegionMapDigest(pair,w.region,it->second.proof_model,it->second.proof_max_step);
   if(it!=regions.end() && it->second.input_hash==h && !checked &&
      it->second.view_geometry!=views && !it->second.resolved() &&
      it->second.region.state!="provisional_inaccessible" && !w.frontier.empty() &&
      (it->second.enumerated || it->second.cooldown_until>0)) {
     auto & r=it->second;
     r.view_geometry=views;
     restartEvidence(r);
     mapHashMix(r.dependency_hash,++revision);
   }
   bool route_changed=false;
   if(it!=regions.end() && !it->second.resolved() &&
      it->second.route_dependency && it->second.route_height_band) {
    const auto & route=*it->second.route_dependency;
    const auto [low,high]=*it->second.route_height_band;
    route_changed=route.octomap_hash!=observedVolumeDigest(*pair.tree,route,low,high);
   }
   // Only a remote route changed: keep the current pass and stance-only
   // failures. Retry the affected routes after untested cells, not ahead of
   // them on every cloud. Never reuse a previously ready path.
   if(route_changed && (!checked || proof_current) && it->second.input_hash==h &&
      !it->second.resolved() && !it->second.ingress_review) {
    auto & r=it->second;
    invalidateRoutes(r);
    // Older exhausted regions without an order have no cursor to resume.
    if(!r.order){r.enumerated=false;r.scan_remaining=-1;}
    mapHashMix(r.dependency_hash,++revision);
    continue;
   }
   if(it==regions.end() || it->second.input_hash!=h || route_changed || (checked && !proof_current)) {
    SpatialRegion r;r.region=w.region;r.frontier=w.frontier;r.transition=w.stair;r.projection_only=w.projection_only;r.dependency_hash=h;
    // Preserve the next position in the lattice. Revisit a full pass in
    // rotated order, since newly opened space may precede the old cursor.
    if(it!=regions.end()) {
     if(it->second.frontier==w.frontier) {
      r.cursor=it->second.cursor;
      r.order=it->second.order;
     }
     if(proof_current) {
      r.verified_enclosed=it->second.verified_enclosed;r.region.observation_proof=it->second.region.observation_proof;
      r.proof_geometry_digest=it->second.proof_geometry_digest;r.proof_model=it->second.proof_model;
      r.proof_max_step=it->second.proof_max_step;
      r.verified_partitions=it->second.verified_partitions;r.checked_partitions=it->second.checked_partitions;
     }
    }
    // Fence asynchronous results computed under the previous route geometry.
    mapHashMix(r.dependency_hash,revision+1);
    r.input_hash=h;r.view_geometry=views;
    if(r.frontier.empty() && !r.transition && r.region.state!="verified_inaccessible") {
     r.enumerated=true;
     r.rejected.emplace_back(-1,SpatialOutcome::MapInsufficient);
    }
    regions[w.region.id]=std::move(r);++revision;
   }else it->second.frontier=w.frontier;
  }
  for(auto it=regions.begin();it!=regions.end();) {
   if(!alive.count(it->first)){it=regions.erase(it);++revision;}else ++it;
  }
 }
 // The map changed during a batch. Rotate the next full pass, never
 // transfer a negative, positive, or completion result to new evidence.
 bool rotateSearch(const SpatialRegion & previous) {
  auto it=regions.find(previous.region.id);
  if(it==regions.end() || !previous.order || previous.order->empty())return false;
  auto & current=it->second;
  if(current.frontier!=previous.frontier || current.resolved() ||
     current.region.state=="provisional_inaccessible" || current.enumerated ||
     current.scan_remaining>=0 || current.ingress_review || previous.ingress_review)return false;
  current.order=previous.order;
  current.cursor=previous.cursor;
  return true;
 }
 static void invalidateRoutes(SpatialRegion & r) {
  // Reuse the existing retry mechanism. These are scheduling hints only.
  for(auto it=r.rejected.begin();it!=r.rejected.end();) {
   if(it->second!=SpatialOutcome::NoRoute){++it;continue;}
   auto & a=r.attempts[it->first];
   a.cell=it->first;
   if(!a.arrived){a.outcome=SpatialOutcome::NoRoute;a.retries=0;}
   it=r.rejected.erase(it);
  }
  for(auto & [cell,a]:r.attempts) {
   (void)cell;
   if(!a.arrived && (a.outcome==SpatialOutcome::Ready || a.outcome==SpatialOutcome::Timeout ||
      a.outcome==SpatialOutcome::NavigationFailed || a.outcome==SpatialOutcome::NoRoute)) {
    a.outcome=SpatialOutcome::NoRoute;a.retries=0;
   }
  }
  r.stance_exhausted=false;
  r.route_dependency.reset();r.route_height_band.reset();
  r.spent=0;r.cooldown_until=0;r.round_progress=0;
 }
 static MapDependency dependency(const ResidualRegion & r,const OccupancyGrid2d & grid,double padding,double view_range=4.) {
  MapDependency d;d.region=r.id;d.min_x=d.min_y=INFINITY;d.max_x=d.max_y=-INFINITY;
  for(int i:r.cells){auto p=grid.mapToWorld(i%grid.getSizeX(),i/grid.getSizeX());d.min_x=std::min(d.min_x,p.first);d.max_x=std::max(d.max_x,p.first);d.min_y=std::min(d.min_y,p.second);d.max_y=std::max(d.max_y,p.second);}
  d.min_x-=view_range+padding;d.min_y-=view_range+padding;d.max_x+=view_range+padding;d.max_y+=view_range+padding;return d;
 }
 void recoverBudgets(double now,double budget,double cooldown) {
  for(auto & item:regions) {
   auto & r=item.second;if(r.spent<budget || !r.schedulable(std::numeric_limits<double>::infinity()))continue;
   const uint64_t progress=uint64_t(r.cursor)+r.rejected.size()+r.executions;
   // No progress means keep an explicit uncertain hold, not another identical
   // expensive proof. A yielding round resumes only new finite-lattice work.
   if(progress<=r.round_progress)continue;
   if(r.cooldown_until==0){r.cooldown_until=now+cooldown;continue;}
   if(now<r.cooldown_until)continue;
   r.round_progress=progress;r.spent=0;r.cooldown_until=0;++r.rounds;
  }
 }
 bool changedOrigin(double x,double y,double budget) {
  bool changed=false;
  for(auto & item:regions) {
   auto & r=item.second;
   if(!r.route_origin || r.resolved() || r.verified_enclosed || r.region.observation_proof ||
      (!r.enumerated && r.spent<budget) ||
      std::hypot(x-r.route_origin->first,y-r.route_origin->second)<=.35)continue;
   const auto origin=std::make_pair(int64_t(std::floor(x/.35)),int64_t(std::floor(y/.35)));
   if(r.evaluated_origins.size()>=128 || !r.evaluated_origins.insert(origin).second)continue;
   invalidateRoutes(r);
   r.scan_remaining=-1;r.enumerated=false;r.stance_exhausted=false;
   for(auto it=r.attempts.begin();it!=r.attempts.end();) {
    if(!it->second.arrived && it->second.outcome==SpatialOutcome::NoRoute)it=r.attempts.erase(it);
    else ++it;
   }
   r.route_origin=std::make_pair(x,y);changed=true;
  }
  return changed;
 }
 bool localizationRecovered() {
  bool changed=false;
  for(auto & item:regions) {
   auto & r=item.second;
   if(r.resolved() || (!r.enumerated && r.spent==0.))continue;
   const bool location_failed=std::any_of(r.attempts.begin(),r.attempts.end(),[](const auto & entry) {
    return entry.second.outcome==SpatialOutcome::LocalizationInvalid;
   });
   if(location_failed){restartEvidence(r);changed=true;}
  }
  return changed;
 }
 bool waitingForEvidence(double budget)const {
  return !regions.empty() && std::any_of(regions.begin(),regions.end(),
    [](const auto & entry){return !entry.second.resolved() &&
      entry.second.region.state!="provisional_inaccessible";}) &&
    std::none_of(regions.begin(),regions.end(),
    [&](const auto & entry){return entry.second.schedulable(budget);});
 }
 void refreshContext() {
  regions.clear();++revision;last_region=0;
 }

 std::optional<uint64_t> next(double budget) {
  auto it=regions.upper_bound(last_region);
  for(size_t n=0;n<regions.size();++n) {
   if(it==regions.end())it=regions.begin();
   auto current=it++;
   if(current->second.schedulable(budget)){last_region=current->first;return current->first;}
  }return {};
 }
 std::optional<SpatialAttempt> best(uint64_t id)const {
  auto it=regions.find(id);if(it==regions.end())return {};std::optional<SpatialAttempt> selected;
  for(const auto & entry:it->second.attempts)if(entry.second.outcome==SpatialOutcome::Ready &&
    (!selected || entry.second.information_score>selected->information_score))selected=entry.second;
  return selected;
 }
 bool apply(SpatialPlan plan) {
  auto it=regions.find(plan.region.region.id);
  if(it==regions.end() || it->second.dependency_hash!=plan.region.dependency_hash)return false;
  it->second=std::move(plan.region);return true;
 }
 ResidualAudit audit(double budget,std::pair<double,double> start,
   std::optional<FloorIngressModel> ingress_model=std::nullopt)const {
  ResidualAudit a;a.start=start;a.ingress_model=ingress_model;
  auto append=[&](ResidualRegion r,const ObservabilityModel & model) {
   a.remaining+=r.area;
   if(r.state=="transition")a.transition+=r.area;
   else if(r.state=="verified_unobservable") {
    if(a.unobservable>0 && a.proof_model.values()!=model.values())a.complete=false;
    a.proof_model=model;a.unobservable+=r.area;
   }else if(r.state=="verified_enclosed" || r.state=="verified_inaccessible" || r.state=="no_route" || r.state=="no_known_access" ||
     r.state=="blocked_navigation" || r.state=="blocked_support")a.deferred+=r.area;
   else a.pending+=r.area;
   a.regions.push_back(std::move(r));
  };
  for(const auto & item:regions) {
   const auto & state=item.second;
   if(state.projection_only){++a.projection_pending;continue;}
   auto r=state.region;r.state=state.classification(budget);
   if(!state.verified_partitions.empty()) {
    std::vector<int> proven;
    for(const auto & part:state.verified_partitions) {
     proven.insert(proven.end(),part.cells.begin(),part.cells.end());
     append(part,state.proof_model);
    }
    std::sort(proven.begin(),proven.end());
    const double cell_area=r.area/r.cells.size();
    std::vector<int> unresolved;
    std::set_difference(r.cells.begin(),r.cells.end(),proven.begin(),proven.end(),std::back_inserter(unresolved));
    if(unresolved.empty())continue;
    r.cells=std::move(unresolved);r.id=sortedRegionIdentity(r.cells);r.area=cell_area*r.cells.size();
   }
   append(std::move(r),state.proof_model);
  }return a;
 }
private:
 static void restartEvidence(SpatialRegion & region) {
  region.round_progress=0;region.spent=0.;region.cooldown_until=0.;
  region.scan_remaining=-1;region.enumerated=false;region.stance_exhausted=false;region.rejected.clear();
  for(auto it=region.attempts.begin();it!=region.attempts.end();) {
   if(!it->second.arrived)it=region.attempts.erase(it);else ++it;
  }
 }
 uint64_t schema_{0};MapScope scope_;
};
struct VoxelGain {
 std::vector<uint64_t> changed_voxels;
 uint64_t changed_digest{mapHashSeed()};
 size_t free_voxels{0},occupied_voxels{0};double free_area{0},occupied_area{0},union_area{0},volume{0};
 bool gained()const{return free_voxels+occupied_voxels>0;}
};
struct UnknownVoxelWindow {
 std::vector<octomap::OcTreeKey> keys;double resolution{0};bool complete{true};
};
octomap::point3d residualSensorOrigin(const ResidualPose &,const VisibilitySensor &);
enum class RayOpportunity { Direct, UnknownPrefix, Blocked, OutsideFov, Unresolved };
struct ObservationRay {
 RayOpportunity opportunity{RayOpportunity::Unresolved};
 std::optional<octomap::OcTreeKey> first_unknown;
 std::optional<octomap::OcTreeKey> first_occupied{};
};
bool ingressReviewRay(const octomap::OcTree &,const ResidualPose &,const OccupancyGrid2d &,
 int,const VisibilitySensor &,const go2_surface_3d_planner::SurfaceSearchConfig &,
 std::optional<octomap::point3d> * blocker=nullptr);
ObservationRay traceObservationRay(
 const octomap::OcTree &,const ResidualPose &,const octomap::point3d &,const VisibilitySensor &);
bool hasObservationRay(const octomap::OcTree &,const ResidualPose &,std::pair<double,double>,
 double,const VisibilitySensor &);
uint64_t observationGeometryDigest(const PairedFloorMap &,const SpatialAttempt &,double,double);
bool observationCoversCandidate(const PairedFloorMap &,const SpatialAttempt &,const SpatialAttempt &,double,double);
bool bodyFootprintInsideFloor(const OccupancyGrid2d &,const ResidualPose &,
 const go2_surface_3d_planner::SurfaceSearchConfig &,const ExplorationBoundaryPolygon &);
bool knownFreeBodyFootprint(const OccupancyGrid2d &,const ResidualPose &,const go2_surface_3d_planner::SurfaceSearchConfig &,
 const ExplorationBoundaryPolygon & boundary={});
UnknownVoxelWindow captureUnknownVoxels(const PairedFloorMap &,const ResidualRegion &,
 double below,double above,std::chrono::steady_clock::time_point deadline,size_t limit);
VoxelGain measureVoxelGain(const UnknownVoxelWindow &,const octomap::OcTree &);
bool observedClosedFence(const PairedFloorMap &,const ResidualRegion &,
 const go2_surface_3d_planner::SurfaceSearchConfig &,const VisibilitySensor &,
 std::chrono::steady_clock::time_point deadline,std::optional<octomap::point3d> sensor_origin={});
const char * recheckReviewRoute(const PairedFloorMap &,const octomap::OcTree &,
 const ResidualPose &,const ResidualPose &,const SpatialAttempt &,const std::vector<ResidualPose> &,
 go2_surface_3d_planner::SurfaceSearchConfig,const VisibilitySensor &,
 const ExplorationBoundaryPolygon &,double,ReviewTrace * trace=nullptr);
SpatialPlan planSpatialRegion(const PairedFloorMap &,SpatialRegion,
 const ResidualPose &,go2_surface_3d_planner::SurfaceSearchConfig,VisibilitySensor,
 const ExplorationBoundaryPolygon &,double margin,double budget,unsigned batch,unsigned retries,uint64_t epoch,
 const std::vector<SpatialAttempt> & recent={},double visit_cooldown=0.,
 const std::vector<ResidualPose> & safe_history={},const std::vector<uint8_t> & terminated={},
 const octomap::OcTree * planning_tree=nullptr);
} // namespace frontier_exploration_ros2
