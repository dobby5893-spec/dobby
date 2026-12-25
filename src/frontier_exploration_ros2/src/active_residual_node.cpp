#include "frontier_exploration_ros2/frontier_explorer_node.hpp"
#include "frontier_exploration_ros2/connected_dispatch.hpp"
#include <action_msgs/msg/goal_status.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.h>
namespace frontier_exploration_ros2 {
namespace {
void traceReviewBeams(const rclcpp::Logger & logger,const char * phase,int station,int cell,
 const ResidualPose & pose,const VisibilitySensor & sensor,const PairedFloorMap & pair,
 const octomap::OcTree & live,uint64_t sequence,const go2_surface_3d_planner::SurfaceSearchConfig & cfg){
 const OccupancyGrid2d grid(pair.floor);
 const auto [x,y]=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
 const auto origin=residualSensorOrigin(pose,sensor);
 auto describe=[&](const auto & tree,double z){
   auto ray=traceObservationRay(tree,pose,{float(x),float(y),float(z)},sensor);
   std::ostringstream out;
   if(ray.first_occupied)out<<"O"<<tree.keyToCoord(*ray.first_occupied);
   else if(ray.first_unknown)out<<"U"<<tree.keyToCoord(*ray.first_unknown);
   else out<<(ray.opportunity==RayOpportunity::OutsideFov?"outside_fov":"free");
   return out.str();
 };
 for(double f:{0.,.5,1.}){
   const double z=pair.floor->info.origin.position.z+cfg.body_bottom+f*(cfg.body_height-cfg.body_bottom);
   RCLCPP_INFO(logger,"ReviewBeam phase=%s station=%d entrance=%d origin=(%.5f,%.5f,%.5f) end=(%.5f,%.5f,%.5f) pair=%lu:%s live=%lu:%s",
     phase,station,cell,origin.x(),origin.y(),origin.z(),x,y,z,pair.version.octomap_generation,
     describe(*pair.tree,z).c_str(),sequence,describe(live,z).c_str());
 }
}
template<class Cells> std::string reviewCells(const Cells & cells) {
 std::string out;
 for(int i:cells){if(!out.empty())out+=",";out+=std::to_string(i);}
 return "["+out+"]";
}
double residualYaw(const geometry_msgs::msg::Quaternion & q){return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));}
}
void FrontierExplorerNode::restoreFloorTerminations(const PairedFloorMap & pair)
{
 const auto & task=pair.version.scope.task;
 const auto schema=floorSchemaDigest(*pair.floor);
 if(floor_termination_.matches(task,schema,pair.floor->data.size()))return;
 missed_stations_.clear();review_wait_.clear();review_orders_.clear();review_cursors_.clear();review_remaining_.clear();review_batches_.clear();review_yield_=false;review_inputs_={};review_cursor_inputs_.clear();releaseResidualCommitment("floor_changed");
 ingress_review_requested_=false;
 floor_termination_.reset(task,schema,pair.floor->data.size());
 if(floor_termination_dir_.empty() || !terminationTaskId(task))return;
 ingress_record_fault_=false;
 try {
  const auto model=floorIngressModel(surface_goal_config_);
  const auto prefix=terminationFilePrefix(task,schema);
  const auto current=floor_termination_dir_/(prefix+"reviews.cdr");
  const auto archived=floor_termination_resume_dir_/(prefix+"reviews.cdr");
  const bool has_current=std::filesystem::exists(current);
  const bool has_archived=!floor_termination_resume_dir_.empty() && std::filesystem::exists(archived);
  if((has_current || has_archived) && !floor_termination_.loadReviews(has_current?current:archived,model))
   throw std::runtime_error("invalid review progress record");
  for(const auto & entry:floor_termination_.reviews()) {
   const auto & review=entry.second;
   const auto proof_path=floor_termination_dir_/review.witness;
   auto proof=readFloorTermination(std::filesystem::exists(proof_path)?proof_path:
     floor_termination_resume_dir_/review.witness,task,schema,model,true);
   if(!proof || proof->source->version.source_digest!=review.source_digest ||
      proof->source->version.octomap_generation!=review.source_generation ||
      proof->cells!=review.cells || proof->entrances!=review.entrances)
    throw std::runtime_error("missing or invalid provisional witness "+review.witness);
  }
  std::set<std::string> accepted;
  for(const auto & path:floorTerminationFiles({floor_termination_dir_,floor_termination_resume_dir_},task,schema)) {
   auto record=readFloorTermination(path,task,schema,model);
   if(!record || !finalIngressSourceValid(*record,{floor_termination_dir_,floor_termination_resume_dir_},task,schema,model))
    throw std::runtime_error("missing final review certificate or invalid record "+path.filename().string());
   floor_termination_.accept(record->cells);
   accepted.insert(path.filename().string());
  }
  const auto & expected=floor_termination_.finalized();
  if(!std::includes(accepted.begin(),accepted.end(),expected.begin(),expected.end()))
   throw std::runtime_error("a finalized witness referenced by review progress is missing");
  for(const auto & name:accepted)floor_termination_.rememberFinal(name);
  // A crash after writing the immutable final record but before updating
  // progress must not cause another physical review of that record.
  std::vector<int> completed;
  for(const auto & entry:floor_termination_.reviews()) {
   if(std::all_of(entry.second.cells.begin(),entry.second.cells.end(),[&](int cell){
      return floor_termination_.contains(cell) || pair.floor->data[cell]>=0;
     }))completed.push_back(entry.first);
  }
  for(int id:completed)floor_termination_.release(id);
  size_t unknowns=0;
  for(const auto & item:floor_termination_.reviews())
    for(int cell:item.second.cells)unknowns+=pair.floor->data[cell]<0;
  RCLCPP_INFO(get_logger(),"Ingress restore task=%s floor=%lu reviews=%zu unknown_cells=%zu finals=%zu",
    task.c_str(),schema,floor_termination_.reviews().size(),unknowns,accepted.size());
 }catch(const std::exception & e) {
  ingress_record_fault_=true;
  RCLCPP_ERROR(get_logger(),"Floor ingress records invalid; exploration and handoff held: %s",e.what());
 }
}

bool FrontierExplorerNode::saveIngressReviewProgress()
{
 try {
  if(floor_termination_.saveReviews(floor_termination_dir_,floorIngressModel(surface_goal_config_)))
   return true;
 }catch(const std::exception & e) {
  RCLCPP_ERROR(get_logger(),"Cannot save ingress review progress: %s",e.what());
 }
 ingress_record_fault_=true;
 RCLCPP_ERROR(get_logger(),"Ingress review progress not durable; exploration and handoff held");
 return false;
}

void FrontierExplorerNode::publishFloorSpaceExclusions(
 const ResidualLayout & layout,const std::map<uint64_t,SpatialRegion> & regions,size_t size)
{
 auto result=std::make_shared<std::vector<uint8_t>>(size,0);
 for(const auto & entry:layout.work) {
  auto state=regions.find(entry.region.id);
  if(entry.stair || (state!=regions.end() && (state->second.region.state=="verified_inaccessible" || state->second.verified_enclosed || state->second.region.observation_proof)))
   for(int cell:entry.region.cells)(*result)[cell]=1;
  if(state!=regions.end())for(const auto & part:state->second.verified_partitions)
   for(int cell:part.cells)(*result)[cell]=1;
 }
 floor_space_exclusions_=std::move(result);
}
void FrontierExplorerNode::releaseResidualCommitment(const char * reason) {
 if(!residual_commitment_)return;
 const auto & c=*residual_commitment_;
 RCLCPP_INFO(get_logger(),"Residual release region=%lu review=%d cell=%d reached=%u last_prefix_arc=%.3f reason=%s",
   c.region,c.view.ingress_review,c.view.cell,c.reached,c.view.remaining_arc,reason);
 residual_commitment_.reset();
}

// True also on exhaustion: a rejected plan is never an executed visit.
bool FrontierExplorerNode::handleStationVeto(uint64_t region,int review,int cell,const char * reason) {
 if(!review || !residual_commitment_ || !residual_commitment_->matches(region,review) ||
    !residual_commitment_->region_only || residual_commitment_->pending_refresh)return false;
 auto & c=*residual_commitment_;
 review_cursors_.erase(review);review_remaining_.erase(review);
 if(cell<0 || c.replans>=ResidualCommitment::max_reselections) {
   releaseResidualCommitment(cell<0?"invalid_station_cell":"station_retry_limit");
   return true;
 }
 c.station_vetoes.insert(cell);
 ++c.replans;
 entrance_search_requested_=ingress_review_requested_=true;
 RCLCPP_INFO(get_logger(),"Review station retry region=%lu id=%d rejected_cell=%d retry=%u reason=%s",
   region,review,cell,c.replans,reason);
 return true;
}

bool FrontierExplorerNode::retryResidualLeg(uint64_t region,int review,const char * reason,uint64_t generation) {
 if(!residual_commitment_ || !residual_commitment_->matches(region,review))return false;
 auto & c=*residual_commitment_;
 if(!c.retry())return false;
 entrance_search_requested_=true;
 if(review)ingress_review_requested_=true;
 RCLCPP_INFO(get_logger(),"Residual %s region=%lu review=%d leg=%u cell=%d retries=%u gen=%lu reason=%s",
   c.alternate?"reselect":"replan",region,review,c.reached+1,c.view.cell,c.replans,generation,reason);
 return true;
}

bool FrontierExplorerNode::preferIngressReview(bool ordinary_ready) const {
 if(residual_commitment_)return residual_commitment_->view.ingress_review!=0;
 return reviewSlot(!floor_termination_.reviews().empty(),ordinary_ready,review_yield_);
}

void FrontierExplorerNode::resumeResidualPrefix(SpatialRegion & task) {
 if(!residual_commitment_ || !residual_commitment_->matches(task.region.id,task.ingress_review))return;
 const auto & c=*residual_commitment_;
 if(c.region_only)return;
 task.continuation=std::make_shared<SpatialAttempt>(c.view);
 task.alternate=c.alternate;
 task.station_vetoes.insert(c.station_vetoes.begin(),c.station_vetoes.end());
 RCLCPP_INFO(get_logger(),"Residual resume region=%lu review=%d cell=%d leg=%u prior_arc=%.3f",
   c.region,task.ingress_review,c.view.cell,c.reached+1,c.view.remaining_arc);
}

void FrontierExplorerNode::recordReviewCoverage(ProvisionalIngress & review,
 const std::vector<int> & scan,int64_t stamp) {
 const auto before=review.observed.size();
 review.recordScan(scan);
 residual_option_->new_coverage=review.observed.size()-before;
 RCLCPP_INFO(get_logger(),"Review observation id=%d stamp=%ld planned=%s received=%s covered=%s",
   residual_option_->ingress_review,stamp,reviewCells(residual_option_->visible_cells).c_str(),
   reviewCells(scan).c_str(),reviewCells(review.observed).c_str());
 if(review.observed.size()>before)review.attempts=0;
 review.last_scan=stamp;
 RCLCPP_INFO(get_logger(),"Review settlement id=%d new=%zu observed=%zu remaining=%zu certificate=%s",
   residual_option_->ingress_review,review.observed.size()-before,review.observed.size(),
   review.entrances.size()-review.observed.size(),
   review.covered()?"pending_physical_recheck":"uncovered_entrances");
}

void FrontierExplorerNode::finishResidualAttempt(SpatialOutcome outcome,const char * reason) {
 const double now=get_clock()->now().seconds();auto region=active_residual_.regions.find(residual_region_);
 if(residual_option_ && residual_option_->prefix && std::string_view(reason)=="prefix_pending_validation"){
  entrance_search_requested_=true;
 }else if(residual_option_ && residual_option_->prefix && outcome==SpatialOutcome::Ready) {
  auto & option=*residual_option_;
  option.nav_checked=false;
  const unsigned reached=residual_commitment_?residual_commitment_->reached+1:1;
  const unsigned stations=residual_commitment_?residual_commitment_->stations:0;
  auto previous=std::move(residual_commitment_);
  residual_commitment_=ResidualCommitment{residual_region_,option,reached,now};
  if(previous && previous->matches(residual_region_,option.ingress_review)){
    residual_commitment_->station_vetoes=std::move(previous->station_vetoes);
    residual_commitment_->execution_vetoes=previous->execution_vetoes;
    residual_commitment_->dispatch_retries=previous->dispatch_retries;
  }
  residual_commitment_->stations=stations;
  RCLCPP_INFO(get_logger(),"Residual %s region=%lu review=%d cell=%d leg=%u remaining=%.3f",
    reached==1?"lock":"progress",residual_region_,option.ingress_review,option.cell,reached,option.remaining_arc);
  if(reached>=ResidualCommitment::max_prefixes)releaseResidualCommitment("prefix_limit");
  auto review=floor_termination_.reviews().find(option.ingress_review);
  if(option.ingress_review && review!=floor_termination_.reviews().end() && review->second.attempts) {
   --review->second.attempts;saveIngressReviewProgress();
  }
  entrance_search_requested_=true;
  RCLCPP_INFO(get_logger(),"Residual prefix reached region=%lu review=%d cell=%d remaining=%.2f",
    residual_region_,option.ingress_review,option.cell,option.remaining_arc);
 }else if(residual_option_ && residual_phase_==ResidualPhase::Parking &&
          outcome==SpatialOutcome::NavigationFailed && std::string_view(reason)=="station_execution_blocked"){
  const int id=residual_option_->ingress_review;
  auto review=floor_termination_.reviews().find(id);
  if(id && review!=floor_termination_.reviews().end() && !review->second.covered() &&
     !residual_option_->prefix && !residual_cancel_outcome_ &&
     active_residual_epoch_==residual_context_ && runtime_state_==RuntimeState::RUNNING && !random_stair_mode_){
    if(!residual_commitment_){
      SpatialAttempt initial;initial.ingress_review=id;
      residual_commitment_=ResidualCommitment{residual_region_,initial,0,now};
    }
    auto & c=*residual_commitment_;
    if(c.matches(residual_region_,id) && c.vetoExecution(residual_option_->cell,true)){
      review_cursors_.erase(id);review_remaining_.erase(id);
      entrance_search_requested_=ingress_review_requested_=true;
      RCLCPP_INFO(get_logger(),"Station execution retry id=%d cell=%d count=%u covered=%zu",
        id,residual_option_->cell,c.execution_vetoes,review->second.observed.size());
    }else releaseResidualCommitment("station_execution_budget_or_context");
  }else releaseResidualCommitment("station_execution_not_eligible");
  // Never persist this veto, credit a scan or record an executed visit.
 }else if(residual_option_ && residual_phase_==ResidualPhase::CheckingPath &&
          outcome==SpatialOutcome::Timeout && residual_commitment_ &&
          residual_commitment_->matches(residual_region_,residual_option_->ingress_review)){
   const int id=residual_option_->ingress_review;
   auto review=floor_termination_.reviews().find(id);
   const bool session=!managed_floor_sessions_ || (!floor_session_paused_ && !floor_session_fenced_ && !floor_clock_rewound_.load() &&
     floor_session_.phase==msg::FloorSession::ACTIVE && floor_session_.generation &&
     std::chrono::duration<double>(std::chrono::steady_clock::now()-floor_session_seen_).count()<floor_session_lease_s_);
   bool fresh=false;
   try {
     const auto feet=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
     fresh=dispatchTfFresh(get_clock()->now().nanoseconds()-rclcpp::Time(feet.header.stamp).nanoseconds());
   }catch(const tf2::TransformException &) {}
   const bool healthy=session && fresh && !residual_localization_missing_ &&
     active_residual_epoch_==residual_context_ && runtime_state_==RuntimeState::RUNNING &&
     !random_stair_mode_ && !residual_cancel_outcome_ && core_ && !core_->goal_in_progress &&
     (id ? review!=floor_termination_.reviews().end() && !review->second.covered() :
           region!=active_residual_.regions.end());
   if(residual_commitment_->retryDispatch(healthy)){
     review_cursors_.erase(id);review_remaining_.erase(id);
     if(id && review->second.attempts){--review->second.attempts;saveIngressReviewProgress();}
     entrance_search_requested_=true;
     if(id)ingress_review_requested_=true;
     RCLCPP_INFO(get_logger(),"Dispatch retry token=%lu region=%lu id=%d count=%u last=%s",
       residual_token_,residual_region_,id,residual_commitment_->dispatch_retries,reason);
   }else releaseResidualCommitment(!session?"dispatch_session_invalid":!fresh?"dispatch_tf_unhealthy":
     !healthy?"dispatch_context_invalid":"dispatch_retry_limit");
 }else if(residual_option_ && residual_phase_==ResidualPhase::CheckingPath &&
    (outcome==SpatialOutcome::StaleMap || outcome==SpatialOutcome::MapInsufficient) &&
    (std::string_view(reason)=="returned_endpoint_support_or_clearance_changed" ||
     std::string_view(reason)=="route_swept_volume_changed" ||
     std::string_view(reason)=="projection_conflict" ||
     std::string_view(reason)=="dynamic_costmap_conflict" ||
     std::string_view(reason)=="observation_visibility_changed" ||
     std::string_view(reason)=="return_sweep_unverified" ||
     std::string_view(reason)=="spatial_revalidation_timeout") &&
    (handleStationVeto(residual_region_,residual_option_->ingress_review,residual_option_->cell,reason) ||
     retryResidualLeg(residual_region_,residual_option_->ingress_review,reason,
      residual_option_evidence_.version.octomap_generation))) {
  // A planning veto is not an executed visit. Never update coverage or tried.
  auto review=floor_termination_.reviews().find(residual_option_->ingress_review);
  if(review!=floor_termination_.reviews().end() && review->second.attempts) {
   --review->second.attempts;saveIngressReviewProgress();
  }
 }else if(residual_option_) {
  const auto & v=*residual_option_;
  const auto it=floor_termination_.reviews().find(v.ingress_review);
  const bool progress=v.arrived && v.fresh_cloud && v.new_coverage && it!=floor_termination_.reviews().end()
    && !it->second.covered() && outcome==SpatialOutcome::ObservedNoGain &&
    active_residual_epoch_==residual_context_ && runtime_state_==RuntimeState::RUNNING;
  const bool missed=v.arrived && !v.fresh_cloud && v.ingress_review &&
    (std::string_view(reason)=="visibility_lost" || std::string_view(reason)=="empty_scan_limit") &&
    it!=floor_termination_.reviews().end() && !it->second.covered() && it->second.attempts<3 &&
    active_residual_epoch_==residual_context_ && runtime_state_==RuntimeState::RUNNING && !random_stair_mode_;
  const unsigned stations=1+(residual_commitment_?residual_commitment_->stations:0);
  if((progress || missed) && stations<ResidualCommitment::max_stations) {
    // Keep identity only. A different entrance needs a fresh, unconstrained
    // choice of stance, start and route, not the last station's prefix.
    SpatialAttempt next;next.ingress_review=v.ingress_review;
    residual_commitment_=ResidualCommitment{residual_region_,next,0,now};
    residual_commitment_->stations=stations;
    residual_commitment_->region_only=true;
    review_cursors_.erase(v.ingress_review);review_remaining_.erase(v.ingress_review);
    entrance_search_requested_=ingress_review_requested_=true;
    RCLCPP_INFO(get_logger(),"Review continue region=%lu id=%d stations=%u remaining=%zu",
      residual_region_,v.ingress_review,stations,it->second.entrances.size()-it->second.observed.size());
  }else releaseResidualCommitment(progress?"station_limit":*reason?reason:spatialOutcomeName(outcome));
  if(residual_option_->arrived && residual_option_->ingress_review && !residual_option_->fresh_cloud)
   RCLCPP_INFO(get_logger(),"Review settlement id=%d new=0 certificate=no_valid_paired_scan outcome=%s",
     residual_option_->ingress_review,spatialOutcomeName(outcome));
  if(v.ingress_review && v.arrived && v.fresh_cloud && !v.prefix &&
     std::string_view(reason)=="paired_ingress_review_scan") {
   auto review=floor_termination_.reviews().find(v.ingress_review);
   if(review!=floor_termination_.reviews().end()) {
    review->second.tried.insert(residual_option_->cell);
    saveIngressReviewProgress();
   }
  }
  residual_option_->outcome=outcome;residual_option_->verified_at=now;
  residual_option_->terminal_reason=*reason?reason:spatialOutcomeName(outcome);
  // Keep compact coverage identity/results for history; full per-cell coverage
  // is needed only by the bounded set of unexecuted positive options.
  if(active_residual_epoch_==residual_context_ && runtime_state_==RuntimeState::RUNNING)
   active_residual_.record(residual_region_,*residual_option_);
  residual_option_->visible_cells.clear();residual_option_->visible_cells.shrink_to_fit();
  if(region!=active_residual_.regions.end()) {
   region->second.attempts[residual_option_->cell]=*residual_option_;
   region->second.spent+=std::max(0.,now-residual_phase_started_);++region->second.executions;
  }
  RCLCPP_INFO(get_logger(),"Active residual region=%lu view=(%.2f,%.2f): %s; U->F=%zu U->O=%zu projected_union=%.4fm2 volume=%.5fm3",
   residual_region_,residual_option_->pose.x,residual_option_->pose.y,spatialOutcomeName(outcome),
   residual_option_->free_voxels,residual_option_->occupied_voxels,residual_option_->union_area,residual_option_->volume);
  std::shared_ptr<const PairedFloorMap> current;
  {std::lock_guard<std::mutex> lock(surface_map_mutex_);current=paired_floor_map_;}
  const auto & expected=residual_option_evidence_.version;
  RCLCPP_INFO(get_logger(),
    "Residual evidence token=%lu phase=%d region=%lu cell=%d reason=%s planned=(%lu,%lu,%lu,%lu) current=(%lu,%lu,%lu,%lu) source_ns=%ld",
    residual_token_,static_cast<int>(residual_phase_),residual_region_,residual_option_->cell,
    *reason?reason:spatialOutcomeName(outcome),expected.octomap_generation,expected.floor_map_generation,
    expected.source_digest,expected.floor_digest,current?current->version.octomap_generation:0,
    current?current->version.floor_map_generation:0,current?current->version.source_digest:0,
    current?current->version.floor_digest:0,current?current->source_stamp_ns:0);
 }
 if(outcome==SpatialOutcome::ObservedGain || outcome==SpatialOutcome::EntranceUpdated) {
  entrance_search_requested_=false;
  idle_recovery_.clear();
 }
 if(residual_nav_watchdog_)residual_nav_watchdog_->cancel();
 residual_nav_watchdog_.reset();
 empty_review_={};++residual_token_;residual_phase_=ResidualPhase::Idle;residual_option_.reset();residual_unknown_window_={};
 active_observation_window_.clear();residual_input_scans_.clear();residual_evicted_through_=-1;residual_unmatched_map_=0;residual_cancel_outcome_.reset();residual_cancel_reason_="";residual_compute_handle_.reset();residual_path_.reset();residual_dispatch_=-1;
}
void FrontierExplorerNode::cancelResidualNavigation(SpatialOutcome outcome,const char * reason) {
 if(!core_ || residual_phase_!=ResidualPhase::Navigating)return;
 const double now=get_clock()->now().seconds();
 if(residual_cancel_outcome_ && now>=residual_cancel_retry_at_-residual_audit_budget_ && now<residual_cancel_retry_at_)return;
 releaseResidualCommitment(*reason?reason:spatialOutcomeName(outcome));
 if(!residual_cancel_outcome_){residual_cancel_outcome_=outcome;residual_cancel_reason_=reason;}
 residual_cancel_retry_at_=now+residual_audit_budget_;
 // A missing goal response queues cancellation in Core. Accepted cancellation
 // is not terminal. Keep ownership until rejection or the action result.
 core_->request_active_goal_cancel("Canceling active residual observation");
}
void FrontierExplorerNode::activeResidualNavigationResult(int dispatch,int status) {
 if(dispatch!=residual_dispatch_ || residual_phase_!=ResidualPhase::Navigating || !residual_option_)return;
 if(residual_cancel_outcome_){finishResidualAttempt(*residual_cancel_outcome_,residual_cancel_reason_);return;}
 if(active_residual_epoch_!=residual_context_ || runtime_state_!=RuntimeState::RUNNING || random_stair_mode_){finishResidualAttempt(SpatialOutcome::StaleMap,"navigation_context_changed");return;}
 if(status==action_msgs::msg::GoalStatus::STATUS_ABORTED && (path_blocked_ ||
    (station_blocked_ && (residual_option_->ingress_review || residual_option_->prefix)))){
   const auto & e=path_blocked_?*path_blocked_:*station_blocked_;
   const auto & goal=residual_requested_goal_;
   const double stamp=rclcpp::Time(e.header.stamp).seconds();
   const double age=get_clock()->now().seconds()-stamp;
   const auto & p=e.pose.position;const auto & g=goal.pose.position;
   if(stamp>residual_nav_started_ && age>=0. && age<1. &&
      e.header.frame_id==goal.header.frame_id && std::hypot(p.x-g.x,p.y-g.y)<.025 &&
      std::abs(std::remainder(residualYaw(e.pose.orientation)-residualYaw(goal.pose.orientation),2*M_PI))<.03 &&
      getCurrentPose() && measuredClearanceRestored(true)){
     if(path_blocked_){
       const char * why=residual_option_->prefix?"prefix_execution_blocked":"path_execution_blocked";
       RCLCPP_WARN(get_logger(),"Residual failure=%s dispatch=%d",why,dispatch);
       finishResidualAttempt(SpatialOutcome::NavigationFailed,why);return;
     }
     if(residual_option_->prefix){
       const auto pose=getCurrentPose();
       const auto & v=*residual_option_;
       const bool session=!managed_floor_sessions_ || (!floor_session_paused_ && !floor_session_fenced_ &&
         !floor_clock_rewound_.load() && floor_session_.phase==msg::FloorSession::ACTIVE);
       const double xy=pose?std::hypot(pose->position.x-g.x,pose->position.y-g.y):INFINITY;
       const double gain=pose?prefix_origin_distance_-std::hypot(pose->position.x-v.pose.x,pose->position.y-v.pose.y):0.;
       const unsigned count=residual_commitment_?residual_commitment_->reached:0;
       RCLCPP_WARN(get_logger(),"Prefix terminal_execution_exhausted dispatch=%d xy=%.4f gain=%.4f",dispatch,xy,gain);
       if(!v.ingress_review && session && xy<=.10 && gain>ResidualCommitment::minimum_progress &&
          count+1<ResidualCommitment::max_prefixes && !residual_cancel_outcome_){
         // Only reserve the worker. No arrival, leg credit or observation until dispatch validation.
         residual_commitment_=ResidualCommitment{residual_region_,v,count,get_clock()->now().seconds()};
         auto & c=*residual_commitment_;
         c.handoff_pending=true;
         c.parked_view=v;
         c.parked_pose={pose->position.x,pose->position.y,pose->position.z,residualYaw(pose->orientation)};
         RCLCPP_INFO(get_logger(),"Prefix parked pending dual verification region=%lu",residual_region_);
         finishResidualAttempt(SpatialOutcome::NavigationFailed,"prefix_pending_validation");return;
       }
       finishResidualAttempt(SpatialOutcome::NavigationFailed,"prefix_terminal_exhausted");return;
     }
     station_stop_={};residual_phase_=ResidualPhase::Parking;
     residual_phase_started_=get_clock()->now().seconds();
     // Map processing can be slower than the maximum gap between stop samples.
     // Reuse the action watchdog only while parking, in the same callback group.
     if(residual_nav_watchdog_)residual_nav_watchdog_->cancel();
     residual_nav_watchdog_=create_wall_timer(StationStopWindow::poll_period,[this,dispatch]{
       if(residual_phase_==ResidualPhase::Parking && residual_dispatch_==dispatch)
         serviceActiveResidual();
     });
     RCLCPP_INFO(get_logger(),"Station stop pending dual check dispatch=%d",dispatch);
     return;
   }
 }
 if(status!=action_msgs::msg::GoalStatus::STATUS_SUCCEEDED){finishResidualAttempt(SpatialOutcome::NavigationFailed);return;}
 const auto actual=getCurrentPose();
 if(!actual || std::hypot(actual->position.x-residual_option_->destination().x,actual->position.y-residual_option_->destination().y)>surface_goal_config_.goal_tolerance ||
    !measuredClearanceRestored(true)){finishResidualAttempt(SpatialOutcome::LocalizationInvalid);return;}
 if(residual_option_->prefix){finishResidualAttempt(SpatialOutcome::Ready,"prefix_reached");return;}
 RCLCPP_INFO(get_logger(),"Residual arrived region=%lu review=%d cell=%d leg=%u awaiting_scan=1",
   residual_region_,residual_option_->ingress_review,residual_option_->cell,
   residual_commitment_?residual_commitment_->reached+1:1);
 residual_option_->arrived=true;residual_option_->pose.x=actual->position.x;residual_option_->pose.y=actual->position.y;
 try {
  const auto stance=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
  residual_option_->pose.z=stance.transform.translation.z;
 } catch(const tf2::TransformException &) {
  // The planned feet height remains a better reference than body-centre Z.
 }
 residual_option_->pose.yaw=residualYaw(actual->orientation);
 residual_arrived_at_=get_clock()->now().seconds();
 residual_scan_after_=get_clock()->now().nanoseconds();residual_input_scans_.clear();residual_evicted_through_=-1;residual_phase_=ResidualPhase::AwaitBaseline;
 // Do not retain a full source tree while waiting for observation.
 {std::lock_guard<std::mutex> lock(surface_map_mutex_);residual_arrival_generation_=paired_floor_map_?paired_floor_map_->version.octomap_generation:0;}
}
void FrontierExplorerNode::beginResidualNav2Check(const SpatialAttempt & option,uint64_t region,const AuditMapEvidence & evidence) {
 residual_audit_stability_.reset();
 entrance_search_requested_=true;
 residual_option_=option;residual_region_=region;residual_option_evidence_=evidence;
 residual_phase_=ResidualPhase::CheckingPath;residual_phase_started_=get_clock()->now().seconds();const auto token=++residual_token_;
 if(!residual_compute_client_->action_server_is_ready()){finishResidualAttempt(SpatialOutcome::NavigationFailed);return;}
 ResidualCompute::Goal goal;goal.goal.header.frame_id=params_.global_frame;goal.goal.header.stamp=get_clock()->now();
 const auto & dest=option.destination();
 goal.goal.pose.position.x=dest.x;goal.goal.pose.position.y=dest.y;goal.goal.pose.position.z=dest.z;
 goal.goal.pose.orientation.z=std::sin(dest.yaw*.5);goal.goal.pose.orientation.w=std::cos(dest.yaw*.5);
 // Same flat-floor plugin selected by config/navigate_go2_recovery.xml.
 // The production server has multiple plugins and cannot infer an empty ID.
 goal.planner_id="Floor3D";goal.use_start=false;
 dispatch_ticks_=wait_transitions_=0;dispatch_counts_.clear();
 residual_requested_goal_=goal.goal;residual_wait_reason_="await_path_result";
 rclcpp_action::Client<ResidualCompute>::SendGoalOptions callbacks;
 callbacks.goal_response_callback=[this,token](auto handle) {
  if(token!=residual_token_ || runtime_state_!=RuntimeState::RUNNING || random_stair_mode_) {
   if(handle){residual_compute_client_->async_cancel_goal(handle);}
   return;
  }
  residual_compute_handle_=handle;if(!handle)finishResidualAttempt(SpatialOutcome::NavigationFailed);
 };
 callbacks.result_callback=[this,token](const auto & result) {
  if(token!=residual_token_ || runtime_state_!=RuntimeState::RUNNING || random_stair_mode_) {
   RCLCPP_INFO(get_logger(),"Residual Floor3D result discarded token=%lu current=%lu reason=token_or_runtime_changed",token,residual_token_);
   return;
  }
  residual_compute_handle_.reset();
  if(!residual_option_ || result.code!=rclcpp_action::ResultCode::SUCCEEDED || !result.result || result.result->path.poses.empty()) {
   finishResidualAttempt(SpatialOutcome::NavigationFailed,"planner_action_failed");return;
  }
  residual_path_=result.result->path;
  RCLCPP_INFO(get_logger(),"Residual Floor3D returned token=%lu region=%lu path_poses=%zu",token,residual_region_,residual_path_->poses.size());
  dispatchResidualPath();
 };
 try{residual_compute_client_->async_send_goal(goal,callbacks);}catch(const std::exception &){finishResidualAttempt(SpatialOutcome::NavigationFailed,"planner_request_failed");}
}
void FrontierExplorerNode::traceDispatch(const char * reason) {
 const double elapsed=get_clock()->now().seconds()-residual_phase_started_;
 if(std::string_view(reason)!=residual_wait_reason_)++wait_transitions_;
 const unsigned count=++dispatch_counts_[reason];
 RCLCPP_INFO(get_logger(),"Dispatch tick token=%lu tick=%u budget=%.3f elapsed=%.6f previous=%s state=%s count=%u changes=%u",
   residual_token_,++dispatch_ticks_,residual_audit_budget_,elapsed,residual_wait_reason_,reason,count,wait_transitions_);
 residual_wait_reason_=reason;
}

void FrontierExplorerNode::dispatchResidualPath() {
 if(residual_phase_!=ResidualPhase::CheckingPath || !residual_option_)return;
 if(!residual_path_){traceDispatch("await_path_result");return;}
 const auto sample_token=residual_token_;const int sample_cell=residual_option_->cell;
 const auto began=std::chrono::steady_clock::now();
 double early=NAN,before=NAN,after=NAN,stamp=NAN,age_s=NAN,ingress_ms=0.;
 const char * state="rejected";
 auto report=[&](void*) {
   RCLCPP_INFO(get_logger(),"Dispatch sample token=%lu cell=%d early=%.9f before=%.9f after=%.9f stamp=%.9f age=%+.9f ingress_ms=%.3f total_ms=%.3f",
    sample_token,sample_cell,early,before,after,stamp,age_s,ingress_ms,
    std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count());
   if(sample_token==residual_token_)traceDispatch(state);
 };
 std::unique_ptr<void,decltype(report)> trace(this,report);
 auto reject=[this](const char * reason){finishResidualAttempt(SpatialOutcome::StaleMap,reason);};
 if(active_residual_epoch_!=residual_context_ || runtime_state_!=RuntimeState::RUNNING || random_stair_mode_) {
  reject("path_epoch_changed");return;
 }
 if(core_->goal_in_progress){reject("navigation_owner_changed");return;}
 std::shared_ptr<const PairedFloorMap> pair;std::shared_ptr<const octomap::OcTree> live;
 nav_msgs::msg::OccupancyGrid::ConstSharedPtr hint;
 double live_time;
 uint64_t live_digest,beam_sequence;
 {
  std::lock_guard<std::mutex> lock(surface_map_mutex_);
  pair=paired_floor_map_;live=surface_map_;hint=surface_hint_map_;
  live_time=surface_map_time_s_;live_digest=surface_map_source_digest_;beam_sequence=surface_map_sequence_;
 }
 if(!pair || !hint || !live || floorDigest(*hint)!=pair->version.floor_digest) {
  state="paired_map_pending";return;
 }
 const double now=get_clock()->now().seconds();early=now;
 const double age=now-rclcpp::Time(pair->floor->header.stamp).seconds();
 if(age<-.1 || age>1.5){state="floor_slice_age";return;}
 if(live_time<0 || now-live_time<-.1 || now-live_time>3.) {
  state="live_octomap_age";return;
 }
 if(const auto reason=spatialVersionFailure(residual_option_evidence_,*pair)){reject(reason);return;}
 const auto actual=getCurrentPose();
 if(!actual){state="localization_unavailable";return;}
 if(std::hypot(actual->position.x-residual_option_evidence_.start_x,actual->position.y-residual_option_evidence_.start_y)>.3) {
  reject("measured_start_moved");return;
 }
 if(residual_option_->ingress_review) {
   const auto review=floor_termination_.reviews().find(residual_option_->ingress_review);
   if(review==floor_termination_.reviews().end() ||
      reviewInputs(*pair,review->second,floorIngressModel(surface_goal_config_)).identity!=review_inputs_.identity) {
     reject("review_identity_changed");return;
   }
 }
 const auto planned=residual_option_evidence_.version;
 const auto region=active_residual_.regions.find(residual_region_);
 if(region==active_residual_.regions.end()){reject("entrance_region_retired");return;}
 if(!residual_option_->ingress_review && (planned.octomap_generation!=pair->version.octomap_generation ||
    planned.floor_map_generation!=pair->version.floor_map_generation)) {
  const auto started=std::chrono::steady_clock::now();
  const auto ingress=inspectFloorIngress(*pair,{actual->position.x,actual->position.y},floorIngressModel(surface_goal_config_),
    std::chrono::steady_clock::now()+std::chrono::milliseconds(600));
  ingress_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
  if(ingress.excludes(region->second.region.cells)){reject("entrance_ruled_out_on_latest_pair");return;}
 }
 const auto & goal=residual_requested_goal_;
 const auto & path=*residual_path_;
 const ResidualPose target{goal.pose.position.x,goal.pose.position.y,goal.pose.position.z,residual_option_->destination().yaw};
 OccupancyGrid2d grid(pair->floor);
 if(!bodyFootprintInsideFloor(grid,target,surface_goal_config_,params_.exploration_boundary_polygon)) {
  reject("target_outside_exploration_boundary");return;
 }
 const auto & endpoint=path.poses.back().pose;
 const ResidualPose terminal{endpoint.position.x,endpoint.position.y,endpoint.position.z,residualYaw(endpoint.orientation)};
 const auto terminated_endpoint=[&](const ResidualPose & value) {
  int x,y;
  return grid.worldToMapNoThrow(value.x,value.y,x,y) && floor_termination_.excluded(y*grid.getSizeX()+x);
 };
 if(terminated_endpoint(target) || terminated_endpoint(terminal)) {
  reject("observation_endpoint_already_terminated");return;
 }
 if(path.header.frame_id!=params_.global_frame ||
    std::hypot(terminal.x-target.x,terminal.y-target.y)>surface_goal_config_.goal_tolerance) {
  finishResidualAttempt(SpatialOutcome::NavigationFailed,"planner_endpoint_mismatch");return;
 }
 if(!bodyFootprintInsideFloor(grid,terminal,surface_goal_config_,params_.exploration_boundary_polygon)) {
  reject("returned_endpoint_outside_exploration_boundary");return;
 }
 if(!core_->map || !core_->costmap){state="connected_costmap_pending";return;}
 ConnectedDispatch connected(*core_->costmap,*core_->map,core_->local_costmap,*actual,params_.global_frame,
  0.,params_.occ_threshold,params_.exploration_boundary_polygon,params_.exploration_boundary_margin_m);
 const bool projection_stance=!knownFreeBodyFootprint(grid,target,surface_goal_config_,params_.exploration_boundary_polygon) ||
   !knownFreeBodyFootprint(grid,terminal,surface_goal_config_,params_.exploration_boundary_polygon);
 bool projection_transit=projection_stance || !connected.failure.empty() ||
   !connected.choose({target.x,target.y},1e-6,1e-6);
 for(const auto & p:path.poses) {
  int x,y;
  if(!grid.worldToMapNoThrow(p.pose.position.x,p.pose.position.y,x,y)) {
   reject("route_outside_floor_grid");return;
  }
  projection_transit|=grid.getCost(x,y)!=0;
 }
 if(projection_transit) {
  // A merged lethal cell could come from a live layer on top of a static
  // hit. Only the launch-proven static/inflation configuration permits
  // interpreting overlap as a projection; the live 3D scan still vetoes.
  if(!get_parameter("projection_costmaps_static_only").as_bool()) {
   reject("projection_costmap_provenance_unknown");return;
  }
  const auto fresh=[&](const OccupancyGrid2d & m) {
   const double age=now-rclcpp::Time(m.map().header.stamp).seconds();
   return age>=-.1 && age<=3.;
  };
  if(!core_->local_costmap || floorDigest(core_->map->map())!=pair->version.floor_digest ||
     !fresh(*core_->costmap) || !fresh(*core_->local_costmap)) {
   state="projection_costmap_evidence_pending";return;
  }
 }
 // Always recheck the returned geometry, including the real start connector.
 // Even a source-identical snapshot does not describe a planner's chosen path.
 using namespace go2_surface_3d_planner;
 auto config=surface_goal_config_;config.continuous_floor_region.clear();
 // Static projection exceptions require observed body-volume clearance on
 // both maps in addition to the original support and collision checks.
 if(projection_transit)config.require_known_clearance=true;
 VisibilitySensor sensor;
 ResidualPose start;
 try {
  before=get_clock()->now().seconds();
  const auto feet=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
  const auto queried=get_clock()->now();
  after=queried.seconds();
  const rclcpp::Time foot_stamp(feet.header.stamp);
  stamp=foot_stamp.seconds();
  const auto age_ns=queried.nanoseconds()-foot_stamp.nanoseconds();
  age_s=age_ns*1e-9;
  if(!dispatchTfFresh(age_ns)){state="observation_tf_stale";return;}
  const auto mount=tf_buffer_->lookupTransform("base_footprint",visibility_sensor_frame_,tf2::TimePointZero);
  start={feet.transform.translation.x,feet.transform.translation.y,feet.transform.translation.z,
    residualYaw(feet.transform.rotation)};
  config.support_reference_height=actual->position.z-start.z;
  sensor.x=mount.transform.translation.x;sensor.y=mount.transform.translation.y;sensor.z=mount.transform.translation.z;
  sensor.qx=mount.transform.rotation.x;sensor.qy=mount.transform.rotation.y;
  sensor.qz=mount.transform.rotation.z;sensor.qw=mount.transform.rotation.w;
  sensor.min_pitch=visibility_min_pitch_*M_PI/180.;sensor.max_pitch=visibility_max_pitch_*M_PI/180.;
 }catch(const tf2::TransformException &){state="observation_tf_unavailable";return;}

 std::vector<SurfacePoint> points{start};
 points.reserve(path.poses.size()+1);
 for(const auto & p:path.poses)points.push_back({
   p.pose.position.x,p.pose.position.y,p.pose.position.z,residualYaw(p.pose.orientation)});
 if(!boundary_return_path(start,points,params_.exploration_boundary_polygon,
   params_.exploration_boundary_margin_m)) {
  reject("route_exploration_boundary");return;
 }
 config.search_deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
 const auto hard=narrowTransitMargin(config);
 auto log_failure=[&](const SurfacePathFailure & failure,const char * stage) {
  const auto & from=failure.from;const auto & to=failure.to;
  const auto & m=failure.motion;
  RCLCPP_WARN(get_logger(),"Residual dispatch check token=%lu planned=%lu current=%lu stage=%s segment=%zu sample=%d xyz=(%.5f,%.5f,%.5f) first_sample=%s gap=%.6f probes=%d center=%d",
    residual_token_,planned.octomap_generation,pair->version.octomap_generation,stage,failure.segment,
    m.sample,m.point.x,m.point.y,m.point.z,motionFailureName(m.first_failure),m.gap,m.probes,int(m.center));
  RCLCPP_WARN(get_logger(),
    "Residual path check token=%lu stage=%s source=%s segment=%zu from=(%.3f,%.3f,%.3f,%.3f) to=(%.3f,%.3f,%.3f,%.3f) margin=%.3f narrow_enabled=%d narrow_margin=%.3f min_sampled_gap=%.4f complete_gap=%d reason=%s paired=(%lu,%lu,%lu,%ld) live=(%lu,%.6f)",
    residual_token_,stage,failure.map_index==0?"paired":"live",failure.segment,
    from.x,from.y,from.z,from.yaw,to.x,to.y,to.z,to.yaw,failure.margin,int(hard.has_value()),
    hard.value_or(config.clearance_margin),
    std::isfinite(failure.motion.minimum_gap)?failure.motion.minimum_gap:std::numeric_limits<double>::quiet_NaN(),
    int(failure.motion.complete_gap),motionFailureName(failure.motion.failure),pair->version.octomap_generation,
    pair->version.floor_map_generation,pair->version.source_digest,pair->source_stamp_ns,live_digest,live_time);
 };
 std::vector<SurfacePathMap> maps;
 try {
  if(residual_option_->ingress_review && !residual_option_->prefix)
    for(int cell:residual_option_->visible_cells)if(cell>=0 && size_t(cell)<pair->floor->data.size())
      traceReviewBeams(get_logger(),"dispatch",residual_option_->cell,cell,terminal,sensor,*pair,*live,beam_sequence,config);
  for(const auto * tree:{pair->tree.get(),live.get()}) {
   auto current=config;
   const ResidualPose body{actual->position.x,actual->position.y,actual->position.z,residualYaw(actual->orientation)};
   if(!configureSupportPlane(current,*tree,body)) {
    log_failure({maps.size(),0,points[0],points[1],MotionCheck{MotionFailure::Support},config.clearance_margin},"origin");
    reject("start_support_unverified");return;
   }
   // The observation stop retains the nominal standstill margin even if
   // the route travels through a narrow gap.
   auto stop_config=current;
   if(projection_stance)stop_config.infer_flat_support=false;
   SurfaceGraph graph(*tree,stop_config);
   if(!graph.isWalkableSurface(terminal)) {
    log_failure({maps.size(),points.size()-2,terminal,terminal,graph.inspectMotion(terminal,terminal),
      config.clearance_margin},"observation_stance");
    reject("returned_endpoint_support_or_clearance_changed");return;
   }
   bool visible=residual_option_->prefix.has_value();
   if(!visible)for(int cell:residual_option_->visible_cells) {
    if(std::chrono::steady_clock::now()>=config.search_deadline)throw SurfaceSearchTimeout();
    if(cell<0 || size_t(cell)>=pair->floor->data.size() || floor_termination_.contains(cell) ||
       (!residual_option_->ingress_review && !residual_option_->projection_only && pair->floor->data[cell]>=0))continue;
    const auto position=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
    if(residual_option_->ingress_review?ingressReviewRay(*tree,terminal,grid,cell,sensor,config):
       hasObservationRay(*tree,terminal,position,pair->floor->info.origin.position.z,sensor)){visible=true;break;}
   }
   if(!visible){reject("observation_visibility_changed");return;}
   maps.push_back({tree,std::move(current)});
   if(pair->tree.get()==live.get())break;
  }
 }catch(const SurfaceSearchTimeout &) {
  log_failure({maps.size(),0,start,terminal,MotionCheck{MotionFailure::Timeout},config.clearance_margin},"observation_precheck");
  reject("spatial_revalidation_timeout");return;
 }
 const auto verified=verifySurfacePath(maps,points);
 if(verified.nominal_failure)log_failure(*verified.nominal_failure,"nominal_transit");
 if(verified.narrow_failure)log_failure(*verified.narrow_failure,"narrow_transit");
 if(!verified.effective_margin) {
  const auto & failure=verified.narrow_failure?verified.narrow_failure:verified.nominal_failure;
  reject(failure && failure->motion.failure==MotionFailure::Timeout?
    "spatial_revalidation_timeout":"route_swept_volume_changed");
  return;
 }
 if(projection_transit || *verified.effective_margin<config.clearance_margin) {
  auto return_maps=maps;
  for(auto & entry:return_maps) {
   entry.config.clearance_margin=*verified.effective_margin;
   entry.config.narrow_clearance_margin=0.;
  }
  std::vector<SurfacePoint> reverse(points.rbegin(),points.rend());
  const auto returned=verifySurfacePath(return_maps,reverse);
  if(!returned.effective_margin) {
   if(returned.nominal_failure)log_failure(*returned.nominal_failure,"return_transit");
   finishResidualAttempt(SpatialOutcome::MapInsufficient,"return_sweep_unverified");return;
  }
 }
 if(projection_transit) {
  auto projection_config=config;projection_config.clearance_margin=*verified.effective_margin;
  ConnectedDispatch::Conflict conflict;
  if(!ConnectedDispatch::projectionTransitCurrent(grid,*core_->costmap,*core_->local_costmap,
     params_.global_frame,points,projection_config,true,&conflict)) {
   RCLCPP_WARN(get_logger(),"Residual projection token=%lu reason=%s local=%d cell=(%d,%d) xy=(%.3f,%.3f) cost=%d floor=%d",
     residual_token_,conflict.reason,int(conflict.local),conflict.x,conflict.y,conflict.wx,conflict.wy,conflict.cost,conflict.observed);
   reject(conflict.reason);return;
  }
  RCLCPP_INFO(get_logger(),"Residual transit verified with attributed static projection token=%lu",residual_token_);
 }
 if(residual_commitment_ && residual_commitment_->handoff_pending){
   auto & c=*residual_commitment_;
   const auto & v=c.parked_view;
   const double gain=prefix_origin_distance_-std::hypot(start.x-v.pose.x,start.y-v.pose.y);
   const bool still=std::hypot(start.x-c.parked_pose.x,start.y-c.parked_pose.y)<=.02 &&
     std::abs(std::remainder(start.yaw-c.parked_pose.yaw,2*M_PI))<=.05;
   if(!v.prefix || c.region!=residual_region_ || c.reject(*residual_option_) ||
      !ResidualCommitment::handoffAllowed(std::hypot(start.x-v.prefix->x,start.y-v.prefix->y),
        still,gain,verified.effective_margin.has_value())){
      reject("prefix_handoff_invalid");return;
   }
   c.handoff_pending=false;++c.reached;
   RCLCPP_INFO(get_logger(),"Prefix handoff verified region=%lu gain=%.4f measured_yaw=%.5f margin=%.3f",
     c.region,gain,start.yaw,*verified.effective_margin);
 }
 prefix_origin_distance_=std::hypot(start.x-residual_option_->pose.x,start.y-residual_option_->pose.y);
 state="verified";
 RCLCPP_INFO(get_logger(),
   "Residual route and terminal revalidated token=%lu region=%lu path_poses=%zu margin=%.3f narrow=%d snapshots=%zu paired=(%lu,%lu,%lu) live=%lu requested=(%.3f,%.3f,%.3f) terminal=(%.3f,%.3f,%.3f)",
   residual_token_,residual_region_,path.poses.size(),*verified.effective_margin,int(*verified.effective_margin<config.clearance_margin),maps.size(),pair->version.octomap_generation,
   pair->version.floor_map_generation,pair->version.source_digest,live_digest,target.x,target.y,target.z,
   terminal.x,terminal.y,terminal.z);
 RCLCPP_INFO(get_logger(),"Residual leg region=%lu review=%d cell=%d leg=%u remaining=%.3f final=%d",
   residual_region_,residual_option_->ingress_review,residual_option_->cell,
   residual_commitment_?residual_commitment_->reached+1:1,
   residual_option_->prefix?residual_option_->remaining_arc:0.,int(!residual_option_->prefix));
 RCLCPP_INFO(get_logger(),"Residual dispatch region=%lu review=%d prefix=%d goal=(%.2f,%.2f) observation=(%.2f,%.2f)",
   residual_region_,residual_option_->ingress_review,int(bool(residual_option_->prefix)),
   target.x,target.y,residual_option_->pose.x,residual_option_->pose.y);
 residual_option_->nav_checked=true;residual_phase_=ResidualPhase::Navigating;residual_dispatch_=core_->current_dispatch_id+1;
 station_blocked_.reset();path_blocked_.reset();
 residual_nav_started_=get_clock()->now().seconds();
 residual_nav_watchdog_=create_wall_timer(std::chrono::seconds(1),[this] {
  if(residual_phase_==ResidualPhase::Navigating)serviceActiveResidual();
 });
 if(!core_->send_pose_goal(goal,"residual_observation",std::nullopt,{},"Sending lidar spatial residual observation") &&
    residual_phase_==ResidualPhase::Navigating)finishResidualAttempt(SpatialOutcome::NavigationFailed,"navigation_dispatch_rejected");
}
bool FrontierExplorerNode::residualScanAtTarget(int64_t stamp) {
 const auto input=residual_input_scans_.find(stamp);
 if(input==residual_input_scans_.end() || !residual_option_ || input->second.frame.empty()) {
  residual_scan_gate_=stamp<=residual_evicted_through_?"cache_evicted":"missing_exact_cloud";return false;
 }
 // Check TF when the fused snapshot arrives, not only when the input packet
 // arrives: TF and scan callbacks can be delivered in either order.
 try {
  const rclcpp::Time time(stamp,get_clock()->get_clock_type());
  (void)tf_buffer_->lookupTransform(params_.global_frame,input->second.frame,time);
  const auto body=tf_buffer_->lookupTransform(params_.global_frame,params_.robot_base_frame,time);
  const bool at_target=std::hypot(body.transform.translation.x-residual_option_->pose.x,
   body.transform.translation.y-residual_option_->pose.y)<=.15;
  residual_scan_gate_=at_target?"matched_cloud":"cloud_pose_displaced";
  return at_target;
 }catch(const tf2::TransformException &){residual_scan_gate_="tf_unavailable";return false;}
}
void FrontierExplorerNode::serviceActiveResidual() {
 const double now=get_clock()->now().seconds();
 if(active_clock_>now)++residual_context_;
 if(active_clock_>now || active_residual_epoch_!=residual_context_) {
  releaseResidualCommitment("context_changed");
  residual_cancel_retry_at_=now;
  if(residual_phase_==ResidualPhase::Navigating)cancelResidualNavigation(SpatialOutcome::StaleMap,"active_epoch_or_clock_changed");
  else if(residual_phase_!=ResidualPhase::Idle)finishResidualAttempt(SpatialOutcome::StaleMap,"active_epoch_or_clock_changed");
  floor_space_source_.reset();floor_space_exclusions_.reset();
  entrance_search_requested_=false;
  residual_input_scans_.clear();residual_evicted_through_=-1;
  if(active_clock_>now)active_residual_.clear();
  else active_residual_.refreshContext(); // sync() still fences a changed map scope.
  residual_waiting_evidence_=residual_localization_missing_=false;
  if(pending_residual_plan_){pending_residual_plan_.reset();ingress_review_worker_=0;}
  inventory_retry_after_={};inventory_audit_requested_=false;inventory_selection_key_.reset();inventory_selection_={};
  active_layout_digest_=0;active_sync_octomap_=active_sync_floor_=0;residual_audit_stability_.reset();
 }
 active_clock_=now;active_residual_epoch_=residual_context_;
 if(residual_phase_==ResidualPhase::Parking){
  const auto reject=[&](const char * why){finishResidualAttempt(SpatialOutcome::NavigationFailed,why);};
  if(now-residual_phase_started_>3.){reject("station_not_settled");return;}
  const bool session=!managed_floor_sessions_ || (!floor_session_paused_ && !floor_session_fenced_ &&
    !floor_clock_rewound_.load() && floor_session_.phase==msg::FloorSession::ACTIVE && floor_session_.generation &&
    std::chrono::duration<double>(std::chrono::steady_clock::now()-floor_session_seen_).count()<floor_session_lease_s_);
  if(!session || !core_ || core_->goal_in_progress || !residual_option_ || residual_option_->prefix ||
     residual_localization_missing_ || residual_cancel_outcome_ || runtime_state_!=RuntimeState::RUNNING ||
     random_stair_mode_ || !floor_cleanup_mode_ || ingress_record_fault_){reject("station_stop_preempted");return;}
  std::shared_ptr<const PairedFloorMap> pair;std::shared_ptr<const octomap::OcTree> live;
  double live_time;
  {std::lock_guard<std::mutex> lock(surface_map_mutex_);
   pair=paired_floor_map_;live=surface_map_;live_time=surface_map_time_s_;}
  const auto review=floor_termination_.reviews().find(residual_option_->ingress_review);
  if(!pair || !pair->tree || !live || now-live_time>3. || now-live_time<-.1 ||
     now-rclcpp::Time(pair->floor->header.stamp).seconds()>1.5 ||
     now-rclcpp::Time(pair->floor->header.stamp).seconds()<-.1 ||
     !residualExecutionCurrent(residual_option_evidence_,*pair) ||
     review==floor_termination_.reviews().end() || review->second.covered() ||
     reviewInputs(*pair,review->second,floorIngressModel(surface_goal_config_)).identity!=review_inputs_.identity){
    reject("station_stop_stale");return;
  }
  try{
    const auto pose=getCurrentPose();
    const auto feet=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
    const auto stamp=rclcpp::Time(feet.header.stamp);
    if(!pose || !dispatchTfFresh(get_clock()->now().nanoseconds()-stamp.nanoseconds())){
      reject("station_stop_localization");return;
    }
    const auto & p=pose->position;
    const go2_surface_3d_planner::SurfacePoint body{p.x,p.y,p.z,residualYaw(pose->orientation)};
    const auto safe=[&](const auto & tree){
      return measuredFloorHandoffStance(*tree,surface_goal_config_,body,feet.transform.translation.z,
        params_.exploration_boundary_polygon,params_.exploration_boundary_margin_m);
    };
    const bool paired=safe(pair->tree),current=safe(live);
    if(!paired || !current){reject("station_stop_unsafe");return;}
    if(!station_stop_.sample(stamp.seconds(),p.x,p.y,p.z,body.yaw,true,true,paired,current))return;
    {std::lock_guard<std::mutex> lock(surface_map_mutex_);
     if(pair!=paired_floor_map_ || live!=surface_map_)return;}
    if(!dispatchTfFresh(get_clock()->now().nanoseconds()-stamp.nanoseconds())){reject("station_stop_tf_age");return;}
    finishResidualAttempt(SpatialOutcome::NavigationFailed,"station_execution_blocked");
  }catch(const tf2::TransformException &){reject("station_stop_tf");}
  return;
 }
 auto log_schedule=[&](const char * reason) {
  size_t pending=0,entrances=0;
  for(const auto & [id,region]:active_residual_.regions) {
   (void)id;
   if(region.transition || region.verified_enclosed || region.region.observation_proof ||
      region.region.state=="verified_inaccessible")continue;
   ++pending;entrances+=region.frontier.size();
  }
  RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),30000,
    "Residual scheduling reason=%s pending_regions=%zu pending_entrance_cells=%zu requested=%d worker=%d nav_active=%d phase=%d",
    reason,pending,entrances,int(entrance_search_requested_),int(active_plan_future_.valid()),
    int(core_ && core_->goal_in_progress),int(residual_phase_));
 };
 if(residual_phase_==ResidualPhase::Navigating) {
  std::shared_ptr<const PairedFloorMap> current;
  {std::lock_guard<std::mutex> lock(surface_map_mutex_);current=paired_floor_map_;}
  if(residual_cancel_outcome_)cancelResidualNavigation(*residual_cancel_outcome_);
  else if(random_stair_mode_ || !current || !residualExecutionCurrent(residual_option_evidence_,*current))
   cancelResidualNavigation(SpatialOutcome::StaleMap,"navigation_floor_context_changed");
  else if(now-residual_nav_started_>=params_.floor_cleanup_budget_s)
   cancelResidualNavigation(SpatialOutcome::Timeout,"navigation_timeout");
  return;
 }
 if(residual_commitment_ && residual_phase_==ResidualPhase::Idle) {
  if(ingress_record_fault_ || !floor_cleanup_mode_ || runtime_state_!=RuntimeState::RUNNING || random_stair_mode_)
    releaseResidualCommitment("inactive_context");
  else if(now-residual_commitment_->arrived_at>=params_.floor_cleanup_budget_s)
    releaseResidualCommitment("continuation_wait_budget");
 }
 if(ingress_record_fault_ || !core_ || (residual_phase_==ResidualPhase::Idle && !floor_cleanup_mode_) || runtime_state_!=RuntimeState::RUNNING || random_stair_mode_)return;
 // Timeout accounting must not depend on fresh map/TF availability; otherwise
 // a stopped sensor could leave ownership permanently busy before its guard.
 if(residual_phase_==ResidualPhase::CheckingPath && now-residual_phase_started_>=residual_audit_budget_) {
  if(residual_compute_handle_)residual_compute_client_->async_cancel_goal(residual_compute_handle_);
  RCLCPP_INFO(get_logger(),"Dispatch timeout token=%lu budget=%.3f elapsed=%.6f ticks=%u last=%s",residual_token_,residual_audit_budget_,now-residual_phase_started_,dispatch_ticks_,residual_wait_reason_);
  finishResidualAttempt(SpatialOutcome::Timeout,residual_wait_reason_);return;
 }
 if((residual_phase_==ResidualPhase::AwaitBaseline || residual_phase_==ResidualPhase::Observing) &&
    now-residual_phase_started_>=params_.floor_cleanup_budget_s){finishResidualAttempt(SpatialOutcome::Timeout);return;}

 std::shared_ptr<const PairedFloorMap> pair;std::shared_ptr<const octomap::OcTree> live;
 double live_stamp;uint64_t live_sequence,live_digest;
 nav_msgs::msg::OccupancyGrid::ConstSharedPtr hint,transition;
 {
  std::lock_guard<std::mutex> lock(surface_map_mutex_);
  pair=paired_floor_map_;live=surface_map_;hint=surface_hint_map_;transition=transition_mask_;live_stamp=surface_map_time_s_;
  live_sequence=surface_map_sequence_;live_digest=surface_map_source_digest_;
 }
 if(!pair || !hint || floorDigest(*hint)!=pair->version.floor_digest ||
    now-rclcpp::Time(pair->floor->header.stamp).seconds()>1.5 || now-rclcpp::Time(pair->floor->header.stamp).seconds()<-.1) {
  if(residual_phase_==ResidualPhase::CheckingPath)traceDispatch("paired_map_pending");
  // Release the completed worker even if the sensor stays offline. Keep at
  // most one compact result, fenced by the usual epoch and evidence checks.
  if(active_plan_future_.valid() &&
     active_plan_future_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
   try{pending_residual_plan_=active_plan_future_.get();}
   catch(const std::exception & e){
    ingress_review_worker_=0;releaseResidualCommitment("worker_exception");
    RCLCPP_ERROR(get_logger(),"Active residual worker failed: %s",e.what());
   }
  }
  RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,"Active residual waiting for fresh source-paired map; uncertainty retained");return;
 }
 const auto pose=getCurrentPose();if(!pose){
  if(residual_phase_==ResidualPhase::CheckingPath)traceDispatch("localization_unavailable");
  releaseResidualCommitment("pose_unavailable");
  residual_localization_missing_=true;
  log_schedule("robot_pose_unavailable");
  active_observation_window_.pause(now);
  if(residual_phase_!=ResidualPhase::Idle && now-residual_phase_started_>=params_.floor_cleanup_budget_s)finishResidualAttempt(SpatialOutcome::LocalizationInvalid);
  return;
 }
 if(residual_localization_missing_) {
  residual_localization_missing_=false;
  if(active_residual_.localizationRecovered())entrance_search_requested_=true;
 }
 if(residual_phase_==ResidualPhase::CheckingPath) {
  dispatchResidualPath();return;
 }
 if(residual_phase_==ResidualPhase::AwaitBaseline || residual_phase_==ResidualPhase::Observing) {
  if(floorSchemaDigest(*pair->floor)!=residual_option_evidence_.schema ||
     (residual_phase_==ResidualPhase::Observing && std::abs(residual_unknown_window_.resolution-pair->tree->getResolution())>1e-9)) {
   finishResidualAttempt(SpatialOutcome::StaleMap,"observation_schema_or_voxel_resolution_changed");return;
  }
  if(!residual_option_){finishResidualAttempt(SpatialOutcome::LocalizationInvalid);return;}
  if(now-residual_phase_started_>=params_.floor_cleanup_budget_s){finishResidualAttempt(SpatialOutcome::Timeout);return;}
  if(std::hypot(pose->position.x-residual_option_->pose.x,pose->position.y-residual_option_->pose.y)>.15) {
   finishResidualAttempt(SpatialOutcome::LocalizationInvalid);return;
  }
  auto region=active_residual_.regions.find(residual_region_);if(region==active_residual_.regions.end()){finishResidualAttempt(SpatialOutcome::StaleMap,"observation_region_missing");return;}
  if(residual_phase_==ResidualPhase::AwaitBaseline) {
   if(params_.post_goal_settle_enabled && now-residual_arrived_at_<params_.post_goal_min_settle)return;
   residual_scan_gate_="stamp_before_settle";
   const auto settled_after=residual_scan_after_+int64_t((params_.post_goal_settle_enabled?params_.post_goal_min_settle:0.)*1e9);
   if(pair->source_stamp_ns<=settled_after || !residualScanAtTarget(pair->source_stamp_ns) ||
      pair->version.octomap_generation<=residual_arrival_generation_) {
    RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,
      "Residual awaiting baseline token=%lu region=%lu source_ns=%ld cutoff_ns=%ld cloud_cached=%d generation=%lu required_after=%lu scan_gate=%s",
      residual_token_,residual_region_,pair->source_stamp_ns,settled_after,
      int(residual_input_scans_.count(pair->source_stamp_ns)),pair->version.octomap_generation,
      residual_arrival_generation_,residual_scan_gate_);
    return;
   }
   if(residual_option_->ingress_review) {
    auto review=floor_termination_.reviews().find(residual_option_->ingress_review);
    auto & scan=residual_input_scans_.at(pair->source_stamp_ns);
    if(review==floor_termination_.reviews().end()) {
     finishResidualAttempt(SpatialOutcome::StaleMap,"review_retired");return;
    }
    const auto stamp=pair->source_stamp_ns;
    const bool received=projectIngressScan(scan,stamp,*pair);
    if(scan.covered && scan.rays && stamp>empty_review_.last && live && now-live_stamp>=-.1 && now-live_stamp<=1.5) {
      const auto & r=review->second;
      try {
        const auto tf=tf_buffer_->lookupTransform(params_.global_frame,scan.frame,
          rclcpp::Time(stamp,get_clock()->get_clock_type()));
        const auto & t=tf.transform.translation;const auto & q=tf.transform.rotation;
        VisibilitySensor sensor{};
        sensor.x=sensor.y=sensor.z=0;
        sensor.qx=q.x;sensor.qy=q.y;sensor.qz=q.z;sensor.qw=q.w;
        sensor.min_pitch=visibility_min_pitch_*M_PI/180.;sensor.max_pitch=visibility_max_pitch_*M_PI/180.;
        const ResidualPose origin{t.x,t.y,t.z,0.};
        const OccupancyGrid2d grid(pair->floor);
        std::optional<octomap::point3d> hit;
        for(int cell:r.entrances)if(!r.observed.count(cell))
          traceReviewBeams(get_logger(),"arrival",residual_option_->cell,cell,origin,sensor,*pair,*live,live_sequence,surface_goal_config_);
        std::vector<int> predicted;
        for(int cell:r.entrances)if(!r.observed.count(cell) &&
          ingressReviewRay(*pair->tree,origin,grid,cell,sensor,surface_goal_config_,&hit) &&
          ingressReviewRay(*live,origin,grid,cell,sensor,surface_goal_config_,&hit))
          predicted.push_back(cell);
        const auto stop=received?nullptr:empty_review_.observe(stamp,!predicted.empty());
        RCLCPP_INFO(get_logger(),"StationScan id=%d cell=%d stamp=%ld pair=%lu live=%lu planned=%s predicted=%s received=%s first_occ=(%.3f,%.3f,%.3f) rays=%zu filtered=%zu outside_band=%zu outside_grid=%zu empty=%u",
          review->first,residual_option_->cell,stamp,pair->version.octomap_generation,live_sequence,
          reviewCells(residual_option_->visible_cells).c_str(),reviewCells(predicted).c_str(),
          reviewCells(*scan.covered).c_str(),hit?hit->x():NAN,hit?hit->y():NAN,hit?hit->z():NAN,
          scan.rays,scan.filtered,scan.outside_band,scan.outside_grid,empty_review_.empty);
        if(stop){
          auto & misses=missed_stations_[review->first];
          auto & sight=misses.views[residual_option_->cell];
          sight={};sight.sensor=sensor;
          sight.generation=pair->version.octomap_generation;sight.stamp=pair->source_stamp_ns;
          sight.origin=octomap::point3d(t.x,t.y,t.z);
          sight.targets=residual_option_->visible_cells;
          sight.previous=sight.evidence=sight.digest(*pair,floorIngressModel(surface_goal_config_),&sight.baseline);
          RCLCPP_INFO(get_logger(),"StationMiss id=%d cell=%d evidence=%lu reason=%s elapsed=%.3f",
            review->first,residual_option_->cell,sight.evidence,stop,now-residual_arrived_at_);
          finishResidualAttempt(SpatialOutcome::ObservedNoGain,stop);return;
        }
      }catch(const tf2::TransformException &){return;}
    }
    if(!received) {
     RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,
       "Review awaiting scan id=%d stamp=%ld remaining=%zu withheld=%s",
       residual_option_->ingress_review,pair->source_stamp_ns,
       review->second.entrances.size()-review->second.observed.size(),residual_scan_gate_);
     return;
    }
    recordReviewCoverage(review->second,*scan.covered,pair->source_stamp_ns);
    residual_option_->fresh_cloud=true;
    finishResidualAttempt(SpatialOutcome::ObservedNoGain,"paired_ingress_review_scan");
    return;
   }
   // The fused arrival snapshot may already resolve the requested entry.
   // It supplies current geometry, but cannot attribute pre-baseline gain
   // to this observation. Ask Frontier to re-evaluate the new map.
   const auto & targets=residual_option_->visible_cells;
   if(!residual_option_->projection_only && !targets.empty() &&
      std::all_of(targets.begin(),targets.end(),[&](int cell) {
     return cell>=0 && size_t(cell)<pair->floor->data.size() && pair->floor->data[cell]>=0;
   })) {
    residual_option_->fresh_cloud=true;
    finishResidualAttempt(SpatialOutcome::EntranceUpdated,"entrance_cells_known_before_observation_baseline");
    return;
   }
   auto deadline=std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(residual_audit_budget_));
   // Record the ray footprint at the measured arrival, separate from the
   // actually fused Unknown->Known changes credited by measureVoxelGain.
   try {
    const auto feet=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
    const auto mount=tf_buffer_->lookupTransform("base_footprint",visibility_sensor_frame_,tf2::TimePointZero);
    VisibilitySensor sensor;
    sensor.x=mount.transform.translation.x;sensor.y=mount.transform.translation.y;sensor.z=mount.transform.translation.z;
    sensor.qx=mount.transform.rotation.x;sensor.qy=mount.transform.rotation.y;
    sensor.qz=mount.transform.rotation.z;sensor.qw=mount.transform.rotation.w;
    sensor.min_pitch=visibility_min_pitch_*M_PI/180.;sensor.max_pitch=visibility_max_pitch_*M_PI/180.;
    ResidualPose view{pose->position.x,pose->position.y,feet.transform.translation.z,residual_option_->pose.yaw};
    OccupancyGrid2d grid(pair->floor);
    auto & cells=residual_option_->visible_cells;
    cells.erase(std::remove_if(cells.begin(),cells.end(),[&](int cell) {
      return cell<0 || size_t(cell)>=pair->floor->data.size() ||
        (!residual_option_->projection_only && pair->floor->data[cell]>=0) ||
        !hasObservationRay(*pair->tree,view,grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX()),pair->floor->info.origin.position.z,sensor);
    }),cells.end());
    const auto measured_sensor=tf_buffer_->lookupTransform(params_.global_frame,visibility_sensor_frame_,
      rclcpp::Time(pair->source_stamp_ns,get_clock()->get_clock_type()));
    geometry_msgs::msg::Pose sensor_pose;
    sensor_pose.position.x=measured_sensor.transform.translation.x;
    sensor_pose.position.y=measured_sensor.transform.translation.y;
    sensor_pose.position.z=measured_sensor.transform.translation.z;
    sensor_pose.orientation=measured_sensor.transform.rotation;
    residual_option_->measured_sensor_pose=sensor_pose;
    residual_option_->observed_geometry=observationGeometryDigest(*pair,*residual_option_,
      surface_goal_config_.support_probe_depth,std::max({.8,surface_goal_config_.body_height,sensor.z}));
   }catch(const tf2::TransformException &){residual_option_->observed_geometry=0;}
   auto observed_entrances=region->second.region;
   observed_entrances.cells=residual_option_->visible_cells;
   residual_unknown_window_=captureUnknownVoxels(*pair,observed_entrances,surface_goal_config_.support_probe_depth,
     std::max(surface_goal_config_.body_height,.8),deadline,params_.geometry_max_points);
   active_observation_window_.clear();active_observation_window_.boundary=params_.exploration_boundary_polygon;
   active_observation_window_.boundary_margin=params_.exploration_boundary_margin_m;
   active_observation_window_.no_gain_wait_s=params_.region_no_gain_wait_s;
   active_observation_window_.no_gain_budget_s=params_.region_no_gain_budget_s;
   OccupancyGrid2d observation_grid(*pair->floor);std::optional<std::pair<double,double>> reference;
   for(int cell:region->second.frontier)if(residual_option_->projection_only ||
     observation_grid.getCost(cell%pair->floor->info.width,cell/pair->floor->info.width)<0) {
    reference=observation_grid.mapToWorld(cell%pair->floor->info.width,cell/pair->floor->info.width);break;
   }
   if(!reference || !(residual_option_->projection_only?
      active_observation_window_.startSpatial(observation_grid,*reference,now):
      active_observation_window_.start(observation_grid,*reference,now))) {
    finishResidualAttempt(SpatialOutcome::StaleMap,"observation_baseline_region_changed");return;
   }
   active_observation_window_.arrived(OccupancyGrid2d(*pair->floor),{pose->position.x,pose->position.y},now,residual_option_->pose.yaw);
   residual_arrived_at_=now;residual_arrival_generation_=pair->version.octomap_generation;
   residual_scan_after_=get_clock()->now().nanoseconds();residual_last_fused_=pair->source_stamp_ns;
   residual_input_scans_.clear();residual_evicted_through_=-1;
   residual_phase_=ResidualPhase::Observing;return;
  }
  if(pair->source_stamp_ns==residual_last_fused_)return; // repeated slice or source
  residual_scan_gate_="source_stamp_out_of_order";
  if(pair->source_stamp_ns<=residual_scan_after_ || pair->source_stamp_ns<residual_last_fused_ ||
     !residualScanAtTarget(pair->source_stamp_ns) || pair->version.octomap_generation<=residual_arrival_generation_) {
   if(pair->source_stamp_ns>residual_scan_after_ && pair->source_stamp_ns>residual_last_fused_)
    residual_unmatched_map_=std::max(residual_unmatched_map_,pair->source_stamp_ns);
   active_observation_window_.pause(now);
   RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,
     "Residual waiting for post-arrival fusion token=%lu region=%lu source_ns=%ld cutoff_ns=%ld last_fused_ns=%ld generation=%lu required_after=%lu scan_gate=%s",
     residual_token_,residual_region_,pair->source_stamp_ns,residual_scan_after_,residual_last_fused_,
     pair->version.octomap_generation,residual_arrival_generation_,residual_scan_gate_);
   return;
  }
  if(residual_unmatched_map_ && residual_unmatched_map_<pair->source_stamp_ns) {
   // A newer match does not retroactively prove which scan contributed
   // changes in an unmatched cumulative snapshot. Reestablish the baseline.
   residual_phase_=ResidualPhase::AwaitBaseline;
   residual_unmatched_map_=0;residual_arrived_at_=now;
   residual_scan_after_=get_clock()->now().nanoseconds();
   residual_arrival_generation_=pair->version.octomap_generation;
   residual_input_scans_.clear();residual_evicted_through_=-1;return;
  }
  residual_unmatched_map_=0;
  residual_last_fused_=pair->source_stamp_ns;
  residual_arrival_generation_=pair->version.octomap_generation;
  residual_input_scans_.erase(residual_input_scans_.begin(),residual_input_scans_.upper_bound(residual_last_fused_));
  residual_option_->fresh_cloud=true;
  const auto gain=measureVoxelGain(residual_unknown_window_,*pair->tree);
  auto decision=active_observation_window_.poll(OccupancyGrid2d(*pair->floor),{pose->position.x,pose->position.y},now,gain.gained(),false);
  if(decision==RegionObservationTask::Decision::Waiting)return;
  residual_option_->free_voxels=gain.free_voxels;residual_option_->occupied_voxels=gain.occupied_voxels;
  residual_option_->free_area=gain.free_area;residual_option_->occupied_area=gain.occupied_area;
  residual_option_->union_area=gain.union_area;residual_option_->volume=gain.volume;
  finishResidualAttempt(gain.gained()?SpatialOutcome::ObservedGain:residual_unknown_window_.complete?SpatialOutcome::ObservedNoGain:SpatialOutcome::Timeout);return;
 }
 if(core_->goal_in_progress){log_schedule("navigation_active");return;}
 // A background search owns no motion. Give pending ordinary validation
 // the first chance to dispatch, including a cached positive result.
 if(surface_goal_future_.valid()){log_schedule("frontier_worker_running");return;}
 if(random_future_.valid() || symmetry_future_.valid()){log_schedule("recovery_planner_active");return;}
 if(!floor_space_source_ || !floorSpaceEvidenceCurrent(*floor_space_source_,*pair)) {
  floor_space_exclusions_.reset();floor_space_source_=pair;
 }
 const OccupancyGrid2d grid(pair->floor);
 const auto start=std::make_pair(pose->position.x,pose->position.y);
 const auto ingress_model=floorIngressModel(surface_goal_config_);
 auto layout_key=pair->version.floor_digest;
 uint64_t transition_hash=0;
 if(transition && floorSchemaDigest(*transition)==floorSchemaDigest(*pair->floor)) {
  const auto age=now-rclcpp::Time(transition->header.stamp).seconds();
  if(age>=-.1 && age<=10.)transition_hash=floorDigest(*transition);
 }
 if(!transition_hash)transition.reset();
 mapHashMix(layout_key,transition_hash);
 int robot_x,robot_y;
 if(!grid.worldToMapNoThrow(start.first,start.second,robot_x,robot_y)){log_schedule("robot_outside_floor_grid");return;}
 // The coarse seed controls global reachability. For a crop only
 // the finest seed read by the local classifier matters.
 auto local_key=floorSchemaDigest(*pair->floor);
 // Changes anywhere may require discovery of new tasks. They never veto
 // an existing row whose own inputs are unchanged.
 const auto discovery_key=layout_key;
 mapHashMix(layout_key,robot_x);mapHashMix(layout_key,robot_y);
 mapHashMix(layout_key,pair->version.source_digest);
 const auto & scope=pair->version.scope;
 for(const auto & id:{scope.task,scope.session,scope.producer}) {
  for(unsigned char c:id)mapHashMix(layout_key,c);
  mapHashMix(layout_key,0);
 }
 mapHashMix(layout_key,scope.session_generation);
 std::vector<int> proofs(pair->floor->data.size());
 for(size_t cell=0;cell<proofs.size();++cell) {
  proofs[cell]=floor_termination_.contains(cell)?-1:floor_termination_.reviewOf(cell);
  if(proofs[cell]) {
   mapHashMix(layout_key,cell);mapHashMix(layout_key,proofs[cell]);
  }
 }
 const bool verified_spatial_start=grid.getCost(robot_x,robot_y)!=0 && measuredClearanceRestored(true);
 mapHashMix(layout_key,verified_spatial_start);
 mapHashMix(local_key,verified_spatial_start);
 auto use=[&](const FloorInventory & item) {
  return inventoryUse(item,*pair,ingress_model,start,residual_context_,layout_key,local_key);
 };
 bool installed=false;
 if(floor_inventory_future_.valid() &&
    floor_inventory_future_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
  try {
   auto result=floor_inventory_future_.get();
   if(result.epoch==residual_context_) {
    const auto completed=use(result);
    const bool stale=completed==InventoryUse::Miss;
    // The worker examined a real, immutable source. It may contribute
    // a historical sample, never a current witness or a handoff. Preserve
    // the original three generations / ten seconds / gap checks.
    const bool sampled=result.layout.complete && result.layout.projection_complete &&
      monotonicallyCompatible(result.source,pair->version) && result.stamp<=pair->source_stamp;
    inventory_retry_after_=std::chrono::steady_clock::now()+
      (stale || result.discovery_key!=discovery_key ?
        std::chrono::seconds(1):std::chrono::seconds(3));
    if(sampled && !stale && completed>=use(floor_inventory_)) {
      floor_inventory_=std::move(result);
      inventory_selection_key_.reset();
      installed=true;
    }else {
      RCLCPP_INFO(get_logger(),"Inventory rejected scope_or_order=%d complete=%d",int(stale),int(sampled));
    }
   }
  }catch(const std::exception & e) {
   RCLCPP_ERROR(get_logger(),"Floor inventory worker failed: %s",e.what());
  }
 }
 const auto binding=use(floor_inventory_);
 const bool verified_inventory=binding==InventoryUse::Exact;
 if(binding==InventoryUse::Runtime && inventory_selection_key_!=layout_key) {
   inventory_selection_=selectInventoryRegions(floor_inventory_,*pair,ingress_model,start,
     params_.exploration_boundary_polygon,params_.exploration_boundary_margin_m,transition.get(),proofs);
   for(const auto & entry:inventory_selection_.changes) {
     const auto & change=entry.second;
     RCLCPP_INFO(get_logger(),"Inventory pending_refresh region=%lu source_gen=%lu current_gen=%lu cell=%d field=%s",
       entry.first,floor_inventory_.source.octomap_generation,pair->version.octomap_generation,change.cell,change.field);
   }
   inventory_selection_key_=layout_key;
   // One compact row per new binding, never per cell or timer tick.
   if(!floor_termination_.reviews().empty()) {
     std::string ids;
     for(const auto & entry:floor_termination_.reviews()){
       const auto id=entry.first;
       const auto & accepted=inventory_selection_.layout.work;
       const auto reason=inventory_selection_.pending_reviews.find(id);
       const bool present=std::any_of(accepted.begin(),accepted.end(),
         [id](const auto & row){return row.proof==id;});
       ids+=" "+std::to_string(id)+"="+(present?"eligible":
         reason!=inventory_selection_.pending_reviews.end()?reason->second:"row_missing");
     }
     RCLCPP_INFO(get_logger(),"Review binding gen=%lu source=%lu%s",
       pair->version.octomap_generation,floor_inventory_.source.octomap_generation,ids.c_str());
   }
 }
 const auto & rows=verified_inventory?floor_inventory_.layout:inventory_selection_.layout;
 const bool refresh=binding==InventoryUse::Runtime &&
    (inventory_selection_.pending || floor_inventory_.discovery_key!=discovery_key);
 const bool have_inventory=verified_inventory || (binding==InventoryUse::Runtime &&
    (!rows.work.empty() || !refresh));
 if(installed) {
   RCLCPP_INFO(get_logger(),"Inventory result built=%lu current=%lu regional_total=%zu accepted=%zu refresh=%zu exact=%d",
     floor_inventory_.key,layout_key,floor_inventory_.layout.work.size(),rows.work.size(),
     floor_inventory_.layout.work.size()-rows.work.size(),int(verified_inventory));
 }
 if(have_inventory) {
  if(!verified_inventory && floor_inventory_.runtime_version.octomap_generation!=pair->version.octomap_generation)
   RCLCPP_DEBUG(get_logger(),"Runtime inventory reuse source=%lu current=%lu",
     floor_inventory_.source.octomap_generation,pair->version.octomap_generation);
  // Preserve the immutable source for audit and historical observations.
  floor_inventory_.runtime_version=pair->version;
 }
 if(verified_inventory)inventory_audit_requested_=false;
 else {
  residual_audit_stability_.reset();
  if(!floor_inventory_future_.valid() && (!have_inventory || refresh || inventory_audit_requested_) &&
      std::chrono::steady_clock::now()>=inventory_retry_after_) {
   inventory_audit_requested_=false;
   const auto boundary=params_.exploration_boundary_polygon;
   const auto margin=params_.exploration_boundary_margin_m;
   const auto config=surface_goal_config_;
   const auto logger=get_logger();
   const auto epoch=residual_context_;
   auto refinements=floor_inventory_.epoch==epoch?floor_inventory_.refinements:FloorInventoryRefinements{};
   floor_inventory_future_=std::async(std::launch::async,
     [pair,start,config,boundary,margin,transition,proofs,refinements=std::move(refinements),
      verified_spatial_start,logger,layout_key,local_key,discovery_key,epoch] {
       auto result=buildFloorInventory(*pair,start,config,boundary,margin,transition.get(),proofs,
         verified_spatial_start,logger,std::chrono::seconds(5),refinements);
       result.witness=pair;result.key=layout_key;result.epoch=epoch;
       result.discovery_key=discovery_key;result.runtime_key=local_key;result.runtime_version=result.source;
       return result;
     });
  }
 }
 // A rejected row cannot dispatch even if a worker from its previous
 // binding has just finished. Keep no old path or observation candidate.
 if(residual_commitment_ && binding!=InventoryUse::Miss) {
   auto & c=*residual_commitment_;
   const int id=c.view.ingress_review;
   const auto & reviews=floor_termination_.reviews();
   const auto review=reviews.find(id);
   const auto row=std::find_if(rows.work.begin(),rows.work.end(),
     [&](const auto & w){return w.region.id==c.region && w.proof==id;});
   const bool terminal=id && review!=reviews.end() && (review->second.covered() ||
     std::none_of(review->second.cells.begin(),review->second.cells.end(),
       [&](int i){return proofs.at(i)==id && pair->floor->data.at(i)<0;}));
   const bool pending=!verified_inventory && inventory_selection_.changes.count(c.region)
      && (!id || review!=reviews.end());
   const bool waiting=c.pending_refresh;
   using State=ResidualCommitment::Binding;
   const auto state=c.bind(row!=rows.work.end(),pending,terminal,installed);
   if(state!=State::Ready) {
     // Drain later, never wait for a future on the executor thread.
     if(active_plan_future_.valid() || pending_residual_plan_)discard_residual_worker_=true;
     if(state==State::Pending) {
       if(!waiting || installed)RCLCPP_INFO(get_logger(),"Residual pending_refresh region=%lu review=%d rounds=%u",
         c.region,id,c.refresh_misses);
       return;
     }
     releaseResidualCommitment(state==State::Expired?"refresh_limit":state==State::Terminal?"terminal":"retired");
     return;
   }
   if(waiting)RCLCPP_INFO(get_logger(),"Residual refresh_resumed region=%lu review=%d gen=%lu",
      c.region,id,pair->version.octomap_generation);
 }
 // A pending refresh must not starve work validated on this pair.
 if(!have_inventory) {
  log_schedule("floor_inventory_pending");
  return;
 }
 auto active_key=floor_inventory_.key;
 mapHashMix(active_key,static_cast<uint64_t>(binding));
 if(!verified_inventory)mapHashMix(active_key,inventory_selection_.digest);
 const bool settling=std::any_of(rows.work.begin(),rows.work.end(),
   [](const auto & w){return !w.proof && w.region.state=="verified_inaccessible";});
 const bool layout_changed=active_layout_digest_!=active_key ||
   (settling && active_sync_octomap_!=pair->version.octomap_generation);
 if(layout_changed) {
  active_layout_=rows;
  if(!floor_termination_dir_.empty() && terminationTaskId(pair->version.scope.task)) {
   std::set<uint64_t> observed;
   for(auto & work:active_layout_.work) {
    if(work.proof!=0 || work.region.state!="verified_inaccessible")continue;
    auto witness_key=work.region.id;
    const auto geometry=floor_inventory_.witness_keys.find(work.region.id);
    if(geometry==floor_inventory_.witness_keys.end())continue;
    mapHashMix(witness_key,geometry->second);
    observed.insert(witness_key);
    work.region.state="awaiting_ingress";
    if(!floor_termination_.observe(witness_key,pair->version.octomap_generation,pair->source_stamp) ||
       !live || !pairedSourceCaughtUp(*pair,live.get()))continue;
    // A runtime binding may only nominate the original, fully examined
    // source as provisional evidence. Final proof replays the current pair.
    const auto & source=verified_inventory?pair:floor_inventory_.witness;
    if(!source)continue;
    ProvisionalIngress review;
    review.cells=work.region.cells;
    review.entrances=ingressReviewEntrances(grid,review.cells);
    review.source_digest=source->version.source_digest;
    review.source_generation=source->version.octomap_generation;
    if(review.entrances.empty())continue;
    const FloorTerminationRecord witness{source,ingress_model,floor_inventory_.origin,review.cells,review.entrances,
      review.source_digest,0};
    review.witness=terminationRecordName(witness);
    try {
     const auto path=floor_termination_dir_/review.witness;
     if(!writeFloorTermination(floor_termination_dir_,witness) &&
        !readFloorTermination(path,pair->version.scope.task,floorSchemaDigest(*pair->floor),ingress_model,true))
      throw std::runtime_error("cannot persist provisional physical witness");
    }catch(const std::exception & e) {
     ingress_record_fault_=true;
     RCLCPP_ERROR(get_logger(),"Cannot persist provisional ingress %lu: %s",work.region.id,e.what());
     return;
    }
    work.proof=floor_termination_.provision(std::move(review));
    if(work.proof) {
     if(!saveIngressReviewProgress())return;
     work.region.state="provisional_inaccessible";
     RCLCPP_INFO(get_logger(),"Provisional ingress region=%lu review=%d cells=%zu area=%.3f source=%lu",
       work.region.id,work.proof,work.region.cells.size(),work.region.area,pair->version.source_digest);
    }
   }
   floor_termination_.retainObservations(observed);
  }
  // A missing persistence destination must not turn a candidate proof
  // directly into a final certificate.
  for(auto & w:active_layout_.work)if(!w.proof && w.region.state=="verified_inaccessible")
    w.region.state="awaiting_ingress";
  active_layout_digest_=active_key;
 }
 double sensor_offset=0,sensor_height=0;
 try{const auto mount=tf_buffer_->lookupTransform("base_footprint",visibility_sensor_frame_,tf2::TimePointZero);sensor_offset=std::hypot(mount.transform.translation.x,mount.transform.translation.y);sensor_height=mount.transform.translation.z;}
 catch(const tf2::TransformException &){log_schedule("sensor_mount_unavailable");return;}
 const double padding=sensor_offset+surface_goal_config_.snap_radius+surface_goal_config_.collision_radius+std::abs(surface_goal_config_.cylinder_offset)+pair->floor->info.resolution;
 if(layout_changed || active_sync_floor_!=pair->version.floor_map_generation ||
    active_sync_octomap_!=pair->version.octomap_generation) {
  const auto revision=active_residual_.revision;
  active_residual_.sync(active_layout_,*pair,params_.exploration_boundary_polygon,params_.exploration_boundary_margin_m,padding,
    -std::max(2*surface_goal_config_.support_probe_depth,3*pair->tree->getResolution()),
    std::max(surface_goal_config_.body_height,sensor_height)+2*surface_goal_config_.max_step_height+3*pair->tree->getResolution());
  if(active_residual_.revision!=revision) {
   residual_audit_stability_.reset();
   if(residual_waiting_evidence_)entrance_search_requested_=true;
  }
  active_sync_octomap_=pair->version.octomap_generation;active_sync_floor_=pair->version.floor_map_generation;
  publishFloorSpaceExclusions(active_layout_,active_residual_.regions,pair->floor->data.size());
 }
 if(pending_residual_plan_ || active_plan_future_.valid()) {
  if(!pending_residual_plan_ && active_plan_future_.wait_for(std::chrono::seconds(0))!=std::future_status::ready){log_schedule("residual_worker_running");return;}
  SpatialPlan result;
  const int review_worker=std::exchange(ingress_review_worker_,0);
  try{
   if(pending_residual_plan_){
    result=std::move(*pending_residual_plan_);
    pending_residual_plan_.reset();
   }else result=active_plan_future_.get();
  }catch(const std::exception & e){releaseResidualCommitment("worker_exception");RCLCPP_ERROR(get_logger(),"Active residual worker failed: %s",e.what());return;}
  if(std::exchange(discard_residual_worker_,false)) {
    auto it=floor_termination_.reviews().find(review_worker);
    if(result.epoch==random_epoch_ && it!=floor_termination_.reviews().end() && it->second.attempts) {
      --it->second.attempts;saveIngressReviewProgress();
    }
    return;
  }
  RCLCPP_INFO(get_logger(),"Search source=residual review=%d region=%lu gen=%lu current=%lu x=%.4f y=%.4f selected=%d empty=%zu timeout=%zu %s",
    review_worker,result.region.region.id,result.evidence.version.octomap_generation,
    pair->version.octomap_generation,result.evidence.start_x,result.evidence.start_y,
    int(bool(result.selected)),result.rejection.no_path,result.rejection.route_timeout,
    result.search.summary().c_str());
  if(result.view_failure) {
    const auto review=floor_termination_.reviews().find(review_worker);
    const auto actual=review==floor_termination_.reviews().end()?std::string("retired"):reviewCells(review->second.observed);
    RCLCPP_INFO(get_logger(),"Review prefilter id=%d cell=%d source=%lu current=%lu reason=%s planned=%s predicted=%s covered=%s",
      review_worker,result.view_cell,result.evidence.version.octomap_generation,pair->version.octomap_generation,
      result.view_failure,reviewCells(result.planned_visible).c_str(),reviewCells(result.predicted_visible).c_str(),actual.c_str());
  }
  for(const auto & t:result.deadlines)
   RCLCPP_INFO(get_logger(),"Residual timeout review=%d region=%lu cell=%d source=%lu current=%lu live_seq=%lu stage=%s ms=%.3f reverse=%zu forward=%zu",
     review_worker,result.region.region.id,t.cell,result.evidence.version.octomap_generation,
     pair->version.octomap_generation,live_sequence,t.stage,t.ms,t.reverse,t.forward);
  if(result.epoch==random_epoch_) {
    if(result.selected)nominal_probe_.failed_at=-1;
    else if(result.search.failed_narrow_from_start)
      nominal_probe_.failed(get_clock()->now().seconds(),result.evidence.start_x,result.evidence.start_y);
  }
  if(result.continuing) {
   // A safety preemption can happen while the async worker still owns its copy.
   // Never let a late result reacquire a released commitment.
   const char * reason=nullptr;
   if(!residual_commitment_ || !residual_commitment_->matches(result.region.region.id,review_worker))
     reason="commitment_lost";
   else if(review_worker && (!floor_termination_.reviews().count(review_worker) ||
       reviewInputs(*pair,floor_termination_.reviews().at(review_worker),ingress_model).identity!=review_inputs_.identity))
     reason="review_core_changed";
   else if(!result.selected)
     reason=result.rejection.route_timeout || !result.complete_input?"continuation_timeout":
       result.rejection.no_path?"continuation_no_path":result.view_failure?result.view_failure:"view_unavailable";
   else reason=residual_commitment_->reject(*result.selected);
   if(reason) {
    const bool retryable=!result.selected && std::string_view(reason)!="review_core_changed" &&
      result.epoch==random_epoch_ &&
      !spatialVersionFailure(result.evidence,*pair) && !result.region.frontier.empty() &&
      std::hypot(start.first-result.evidence.start_x,start.second-result.evidence.start_y)<=.3;
    const bool retained=retryable && retryResidualLeg(result.region.region.id,review_worker,reason,
      pair->version.octomap_generation);
    if(!retained)releaseResidualCommitment(reason);
    RCLCPP_INFO(get_logger(),"Residual continuation rejected region=%lu review=%d reason=%s retained=%d",
      result.region.region.id,review_worker,reason,int(retained));
    if(review_worker) {
     auto r=floor_termination_.reviews().find(review_worker);
     if(r!=floor_termination_.reviews().end() && result.epoch==random_epoch_) {
      // An interrupted continuation is not a completed physical approach.
      if(r->second.attempts)
        --r->second.attempts;
      saveIngressReviewProgress();
     }
    }
    return;
   }
  }
  const auto worker_epoch=result.epoch;
  // Session resets revoke the commitment above. A random search revision
  // alone (e.g. a moved validation anchor) may leave its row unchanged.
  if(worker_epoch!=random_epoch_ && residual_commitment_ && result.selected &&
     runtime_state_==RuntimeState::RUNNING && !random_stair_mode_ &&
     active_residual_epoch_==residual_context_ && !spatialVersionFailure(result.evidence,*pair)) {
    const auto id=result.region.region.id;
    std::vector<int> remaining;
    bool same=false;
    if(review_worker) {
      auto r=floor_termination_.reviews().find(review_worker);
      if(r!=floor_termination_.reviews().end() && !r->second.covered()){
        const auto & v=r->second;
        same=reviewInputs(*pair,v,ingress_model).identity==review_inputs_.identity &&
          std::any_of(v.cells.begin(),v.cells.end(),[&](int i){
            return proofs.at(i)==review_worker && pair->floor->data.at(i)<0;
          });
        std::set_difference(v.entrances.begin(),v.entrances.end(),v.observed.begin(),v.observed.end(),
          std::back_inserter(remaining));
      }
    }else{
      const auto r=active_residual_.regions.find(id);
      if(r!=active_residual_.regions.end() && !r->second.resolved()){
        same=r->second.region.cells==result.region.region.cells &&
          r->second.input_hash==result.region.input_hash;
        remaining=r->second.frontier;
      }
    }
    if(residual_commitment_->rebindCandidate(id,review_worker,result.region.frontier,remaining,
        same,*result.selected,random_epoch_,result.epoch))
      RCLCPP_INFO(get_logger(),"Residual epoch_rebind region=%lu review=%d old=%lu current=%lu stage=pending_validation",
        id,review_worker,worker_epoch,result.epoch);
  }
  if(result.continuing && result.selected && residual_commitment_ && residual_commitment_->alternate &&
     result.epoch==random_epoch_ && !spatialVersionFailure(result.evidence,*pair)) {
    auto & lock=*residual_commitment_;
    const int old=lock.view.cell;
    if(!lock.adoptAlternate(*result.selected)){
      releaseResidualCommitment("alternate_invalid");
      return;
    }
    RCLCPP_INFO(get_logger(),"Residual alternate selected region=%lu review=%d old=%d new=%d replacement=%u",
      result.region.region.id,review_worker,old,lock.view.cell,lock.replacements);
  }
  if(review_worker) {
   auto review=floor_termination_.reviews().find(review_worker);
   if(review==floor_termination_.reviews().end()){releaseResidualCommitment("review_retired");return;}
   // A changed map while planning a review is not a failed observation.
   // The next dispatch must still pass the current route and stance checks.
   const char * reason=result.epoch!=random_epoch_?"epoch_changed":spatialVersionFailure(result.evidence,*pair);
   if(!reason) {
     const auto current=reviewInputs(*pair,review->second,ingress_model);
     if(current.identity!=review_inputs_.identity ||
        (!result.selected && current.columns!=review_inputs_.columns)) {
       reason="review_core_changed";
       review_cursors_.erase(review_worker);review_remaining_.erase(review_worker);
     }
   }
   bool route_rejected=false;
   if(!reason && result.selected) {
     const auto & option=*result.selected;
     ReviewTrace trace;
     trace.planned=result.evidence.version.octomap_generation;
     trace.current=pair->version.octomap_generation;trace.live_sequence=live_sequence;
     const auto started=std::chrono::steady_clock::now();
     if(!live || live_stamp<0 || now-live_stamp>3. || now-live_stamp<-.1)reason="live_age";
     else if(core_->goal_in_progress || std::hypot(start.first-result.evidence.start_x,
              start.second-result.evidence.start_y)>.3)reason="origin_changed";
     else if(floor_termination_.excluded(option.cell))reason="retired_endpoint";
     else try {
       const auto feet=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
       const auto mount=tf_buffer_->lookupTransform("base_footprint",visibility_sensor_frame_,tf2::TimePointZero);
       const double age=now-rclcpp::Time(feet.header.stamp).seconds();
       if(age<-.1 || age>.5)reason="feet_age";
       else {
         VisibilitySensor sensor;
         const auto & t=mount.transform.translation;const auto & q=mount.transform.rotation;
         sensor.x=t.x;sensor.y=t.y;sensor.z=t.z;
         sensor.qx=q.x;sensor.qy=q.y;sensor.qz=q.z;sensor.qw=q.w;
         sensor.min_pitch=visibility_min_pitch_*M_PI/180.;sensor.max_pitch=visibility_max_pitch_*M_PI/180.;
         const auto & f=feet.transform.translation;
         auto cfg=surface_goal_config_;
         cfg.search_deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
         reason=recheckReviewRoute(*pair,*live,
           {start.first,start.second,pose->position.z,residualYaw(pose->orientation)},
           {f.x,f.y,f.z,residualYaw(feet.transform.rotation)},option,result.selected_path,
           cfg,sensor,params_.exploration_boundary_polygon,params_.exploration_boundary_margin_m,&trace);
         route_rejected=reason!=nullptr;
         if(reason)RCLCPP_INFO(get_logger(),"Review veto id=%d cell=%d yaw=%.6f planned=%s reason=%s",
           review_worker,option.cell,option.pose.yaw,reviewCells(option.visible_cells).c_str(),reason);
       }
     } catch(const tf2::TransformException &){reason="tf_unavailable";}
     const auto & m=trace.motion;
     RCLCPP_INFO(get_logger(),"Review recheck id=%d source=%lu current=%lu result=%s live_seq=%lu live_digest=%lu live_stamp=%.6f phase=%s map=%zu segment=%d sample=%d xyz=(%.5f,%.5f,%.5f) first_sample=%s gap=%.6f min_gap=%.6f margin=%.3f probes=%d center=%d refreshed_origin=%d aligned_stop=%d ms=%.2f",
       review_worker,trace.planned,trace.current,reason?reason:"accepted",trace.live_sequence,
       live_digest,live_stamp,trace.phase,trace.map,trace.segment,m.sample,m.point.x,m.point.y,m.point.z,
       go2_surface_3d_planner::motionFailureName(m.first_failure),m.gap,m.minimum_gap,trace.margin,
       m.probes,int(m.center),int(trace.refreshed_origin),int(trace.aligned_stop),
       std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count());
     if(reason && trace.segment>=0 && m.sample<0)
       RCLCPP_INFO(get_logger(),"Review edge precheck id=%d segment=%d from=(%.6f,%.6f,%.6f) to=(%.6f,%.6f,%.6f) dz=%.6f sampled=0",
         review_worker,trace.segment,trace.from.x,trace.from.y,trace.from.z,
         trace.to.x,trace.to.y,trace.to.z,trace.to.z-trace.from.z);
   }
   if(reason) {
     const bool handled=route_rejected && result.selected &&
       handleStationVeto(result.region.region.id,review_worker,result.selected->cell,reason);
     if(!handled && (!route_rejected || !result.continuing ||
        !retryResidualLeg(result.region.region.id,review_worker,reason,pair->version.octomap_generation)))
       releaseResidualCommitment(reason);
     RCLCPP_INFO(get_logger(),"Review returned id=%d gen=%lu reason=%s",review_worker,
       pair->version.octomap_generation,reason);
     if(review->second.attempts)--review->second.attempts;
     saveIngressReviewProgress();
     return;
   }
   if(result.rank_ms>0.)
     RCLCPP_INFO(get_logger(),"Review ranking id=%d pool=%zu supported=%zu positive=%zu rank_ms=%.2f stance_ms=%.2f route_ms=%.2f",
       review_worker,result.region.order?result.region.order->size():size_t(0),result.ranked_stances,
       result.gain_stances,result.rank_ms,result.stance_ms,result.route_ms);
   if(result.region.order && !result.selected) {
     review_cursors_[review_worker]=result.region.cursor;
     // Each sample batch advances within the same finite lattice. Do
     // not spend a physical approach merely for yielding after a batch.
     if(!result.region.enumerated && result.complete_input && result.region.scan_remaining>0 &&
        result.region.cursor!=review_start_cursor_ && review->second.attempts) {
       RCLCPP_INFO(get_logger(),"Review yielded id=%d cursor=%d remaining=%d",review_worker,
         result.region.cursor,result.region.scan_remaining);
       --review->second.attempts;
       review_orders_[review_worker]={result.region.frontier,result.region.order};
       review_remaining_[review_worker]=result.region.scan_remaining;
       saveIngressReviewProgress();
       return;
     }
   }
   if(result.selected) {
    review_cursors_.erase(review_worker);
    const auto & option=*result.selected;
    const double yaw=residualYaw(pose->orientation);
    const bool at_view=std::hypot(pose->position.x-option.pose.x,pose->position.y-option.pose.y)<=.08 &&
      std::abs(std::remainder(yaw-option.pose.yaw,2*M_PI))<=.10;
    if(!option.prefix && at_view && measuredClearanceRestored(false)) {
     RCLCPP_INFO(get_logger(),"Residual arrived region=%lu review=%d cell=%d at_view=1 awaiting_scan=1",
       result.region.region.id,review_worker,option.cell);
     residual_option_=option;
     residual_option_->arrived=true;
     residual_option_->pose.x=pose->position.x;
     residual_option_->pose.y=pose->position.y;
     residual_option_->pose.yaw=yaw;
     residual_region_=result.region.region.id;
     residual_option_evidence_=result.evidence;
     residual_phase_started_=residual_arrived_at_=now;
     residual_scan_after_=get_clock()->now().nanoseconds();
     residual_arrival_generation_=pair->version.octomap_generation;
     residual_input_scans_.clear();residual_evicted_through_=-1;

     ++residual_token_;
     residual_phase_=ResidualPhase::AwaitBaseline;
    }else beginResidualNav2Check(option,result.region.region.id,result.evidence);
   }else {
    if(residual_commitment_ && residual_commitment_->region_only)
      releaseResidualCommitment(result.complete_input && result.region.enumerated?
        "no_remaining_stance":"station_search_incomplete");
    if(review->second.attempts>=3) {
    review->second.blocked=true;
    saveIngressReviewProgress();
    RCLCPP_WARN(get_logger(),"Ingress review %d lacks a reachable observation stance at current evidence",review_worker);
    }
   }
   return;
  }
  const auto * cause=result.epoch!=random_epoch_?"worker_epoch_changed":spatialVersionFailure(result.evidence,*pair);
  if(!cause && std::hypot(pose->position.x-result.evidence.start_x,pose->position.y-result.evidence.start_y)>.3)
   cause="worker_start_moved";
  if(!cause && active_residual_.rotateSearch(result.region)) {
   RCLCPP_DEBUG(get_logger(),"Residual cursor preserved region=%lu next=%d",
    result.region.region.id,result.region.cursor);
  }
  bool route_changed=false;
  if(!cause && result.region.route_dependency && result.region.route_height_band) {
   const auto & route=*result.region.route_dependency;
   const auto [low,high]=*result.region.route_height_band;
   route_changed=route.octomap_hash!=observedVolumeDigest(*pair->tree,route,low,high);
   // Updated route geometry invalidates searches and failure history. A
   // positive viewpoint can still request a fresh Floor3D path. Dispatch
   // checks that returned path and its observation stance on both live maps.
   if(route_changed && !result.selected) {
    // Accept only unchanged local evidence, never a stale route decision.
    const auto local=active_residual_.regions.find(result.region.region.id);
    if(local!=active_residual_.regions.end() &&
       local->second.dependency_hash==result.region.dependency_hash && result.region.order) {
     ActiveResidualBook::invalidateRoutes(result.region);
     route_changed=false;
    }else cause="worker_route_geometry_changed";
   }
  }
  if(cause) {
   releaseResidualCommitment(cause);
   RCLCPP_INFO(get_logger(),"Residual worker discarded region=%lu reason=%s selected=%d dependencies=%zu plan=(%lu,%lu) current=(%lu,%lu)",
    result.region.region.id,cause,int(result.selected.has_value()),result.evidence.dependencies.size(),
    result.evidence.version.octomap_generation,result.evidence.version.floor_map_generation,
    pair->version.octomap_generation,pair->version.floor_map_generation);
   return;
  }
  auto id=result.region.region.id;const auto evidence=result.evidence;const auto selected=result.selected;
  // Historical retries must not keep inflating a new worker's time budget.
  const bool timed=!result.complete_input || result.elapsed>=residual_audit_budget_;
  residual_audit_budget_=timed?std::min(60.,residual_audit_budget_*2):5.;
  const auto & rejected=result.rejection;
  RCLCPP_INFO(get_logger(),
    "Residual entrance worker region=%lu entrances=%zu state=%s selected=%d seconds=%.3f stance_ms=%.2f route_ms=%.2f footprint=%zu support=%zu collision=%zu clearance=%zu height=%zu stance=%zu origin_support=%zu sweep_edges=%zu no_path=%zu route_timeout=%zu exhausted=%d",
    id,result.region.frontier.size(),result.region.classification(params_.floor_cleanup_budget_s).c_str(),
    int(selected.has_value()),result.elapsed,result.stance_ms,result.route_ms,rejected.footprint,rejected.support,rejected.collision,rejected.clearance,
    rejected.height,rejected.stance,rejected.origin_support,rejected.sweeps,rejected.no_path,rejected.route_timeout,
    int(result.region.stance_exhausted));
  const auto current=active_residual_.regions.find(id);
  if(current==active_residual_.regions.end()){releaseResidualCommitment("region_retired");return;}
  // A route-only change may advance the revision while an unfinished
  // local pass is running. Keep stance progress, discard route decisions.
  if(!selected && current->second.dependency_hash!=result.region.dependency_hash &&
     current->second.input_hash==result.region.input_hash &&
     current->second.frontier==result.region.frontier && result.region.order &&
     !current->second.resolved() && !current->second.enumerated) {
    ActiveResidualBook::invalidateRoutes(result.region);
    result.region.dependency_hash=current->second.dependency_hash;
    route_changed=false;
  }
  const bool unchanged=current->second.dependency_hash==result.region.dependency_hash;
  RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),10000,
    "Residual progress region=%lu next=%d remaining=%d rejected=%zu attempts=%zu applied=%d",
    id,result.region.cursor,result.region.scan_remaining,result.region.rejected.size(),result.region.attempts.size(),
    int(unchanged && !route_changed));
  if(unchanged && !route_changed)active_residual_.apply(std::move(result));
  if(route_changed)RCLCPP_INFO(get_logger(),
    "Residual viewpoint requesting a fresh route after map geometry changed region=%lu",id);
  // A positive option can cross an unrelated map update only if dispatch
  // revalidates the measured route and the current entrance geometry.
  if(selected && current->second.schedulable(params_.floor_cleanup_budget_s) &&
     std::includes(current->second.frontier.begin(),current->second.frontier.end(),
       selected->visible_cells.begin(),selected->visible_cells.end()))
   beginResidualNav2Check(*selected,id,evidence);
  else releaseResidualCommitment("entrance_no_longer_eligible");
  // Bind navigation to actual dependencies, not a bare generation-only record.
  if(residual_phase_!=ResidualPhase::Idle)return;
 }
 active_residual_.releaseVisitedCooldown(now);
 active_residual_.recoverBudgets(now,params_.floor_cleanup_budget_s,active_observation_window_.cooldown_s);
 if(active_residual_.changedOrigin(pose->position.x,pose->position.y,params_.floor_cleanup_budget_s))
  entrance_search_requested_=true;
 residual_waiting_evidence_=active_residual_.waitingForEvidence(params_.floor_cleanup_budget_s);
 if(residual_waiting_evidence_) {
  log_schedule("waiting_for_material_geometry_or_new_observation_pose");
 }
 const bool eligible=std::any_of(active_residual_.regions.begin(),active_residual_.regions.end(),
   [&](const auto & entry){return entry.second.schedulable(params_.floor_cleanup_budget_s);});
 // Recheck ownership before bypassing normal fair rotation.
 if(residual_commitment_) {
  const auto id=residual_commitment_->region;
  const int review=residual_commitment_->view.ingress_review;
  const auto r=active_residual_.regions.find(id);
  const auto & reviews=floor_termination_.reviews();
  if(r==active_residual_.regions.end() || r->second.resolved() ||
     (!review && !r->second.schedulable(params_.floor_cleanup_budget_s)))
    releaseResidualCommitment(r==active_residual_.regions.end()?"retired":r->second.resolved()?"terminal":"region_ineligible");
  else if(review && (!reviews.count(review) || reviews.at(review).blocked ||
      reviews.at(review).covered() || reviews.at(review).attempts>=3 ||
      r->second.region.cells.empty() || floor_termination_.reviewOf(r->second.region.cells.front())!=review))
    releaseResidualCommitment("review_no_longer_eligible");
  else entrance_search_requested_=true;
 }
 if(preferIngressReview(eligible && entrance_search_requested_)) {
  ingress_review_requested_=true;
  if(residual_commitment_ && residual_commitment_->replans)
   RCLCPP_INFO(get_logger(),"Residual retry input review=%d region=%lu pair=%lu live_seq=%lu stamp=%.6f",
    residual_commitment_->view.ingress_review,residual_commitment_->region,pair->version.octomap_generation,
    live_sequence,live_stamp);
  if(serviceIngressReview(pair,live,*pose)){review_yield_=true;return;}
  if(residual_commitment_){log_schedule("waiting_for_committed_review");return;}
 }
 review_yield_=false;
 if(eligible && !entrance_search_requested_) {
  residual_audit_stability_.reset();
  log_schedule("awaiting_frontier_fallback");
  return;
 }
 if(auto id=residual_commitment_?std::optional<uint64_t>(residual_commitment_->region):
      active_residual_.next(params_.floor_cleanup_budget_s)) {
  residual_audit_stability_.reset();
  auto config=surface_goal_config_;VisibilitySensor sensor;
  try {
   auto feet=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
   if(now-rclcpp::Time(feet.header.stamp).seconds()>.5){log_schedule("feet_transform_stale");return;}
   config.support_reference_height=pose->position.z-feet.transform.translation.z;
   auto mount=tf_buffer_->lookupTransform("base_footprint",visibility_sensor_frame_,tf2::TimePointZero);
   sensor.x=mount.transform.translation.x;sensor.y=mount.transform.translation.y;sensor.z=mount.transform.translation.z;
   sensor.qx=mount.transform.rotation.x;sensor.qy=mount.transform.rotation.y;sensor.qz=mount.transform.rotation.z;sensor.qw=mount.transform.rotation.w;
   sensor.min_pitch=visibility_min_pitch_*M_PI/180.;sensor.max_pitch=visibility_max_pitch_*M_PI/180.;
  }catch(const tf2::TransformException &){log_schedule("observation_transform_unavailable");return;}
  auto region=active_residual_.regions.at(*id);resumeResidualPrefix(region);const auto epoch=random_epoch_;const double budget=residual_audit_budget_;
  const ResidualPose body{pose->position.x,pose->position.y,pose->position.z,residualYaw(pose->orientation)};
  const auto boundary=params_.exploration_boundary_polygon;const double margin=params_.exploration_boundary_margin_m;
  const unsigned batch=params_.floor_cleanup_min_attempts;
  const double cooldown=active_observation_window_.cooldown_s;
  auto recent=active_residual_.completedVisits(now,cooldown);
  auto safe_history=visited_open_.candidates(body);
  auto terminated=floor_termination_.cells();
  for(size_t cell=0;cell<terminated.size();++cell)terminated[cell]=floor_termination_.excluded(cell);
  RCLCPP_INFO(get_logger(),"Residual worker launched region=%lu epoch=%lu map=%lu",*id,epoch,pair->version.octomap_generation);
  auto retry_map=residual_commitment_ && residual_commitment_->replans?live:nullptr;
  if(retry_map)RCLCPP_INFO(get_logger(),"Residual retry input review=0 region=%lu pair=%lu live_seq=%lu stamp=%.6f",
    *id,pair->version.octomap_generation,live_sequence,live_stamp);
  active_plan_future_=std::async(std::launch::async,[pair,retry_map,region,body,config,sensor,boundary,margin,budget,batch,epoch,recent=std::move(recent),cooldown,safe_history=std::move(safe_history),terminated=std::move(terminated)] {
   return planSpatialRegion(*pair,region,body,config,sensor,boundary,margin,budget,batch,batch,epoch,recent,cooldown,
     safe_history,terminated,retry_map.get());
  });return;
 }
 if(!verified_inventory) {
  if(!floor_inventory_future_.valid())
    inventory_audit_requested_=active_residual_.audit(params_.floor_cleanup_budget_s,start,ingress_model).handoff();
  log_schedule("awaiting_current_inventory");return;
 }

 log_schedule("no_eligible_observation_audit");
 auto result=active_residual_.audit(params_.floor_cleanup_budget_s,start,ingress_model);
 result.complete&=active_layout_.projection_complete;
 if(result.transition>0.)result.transition_hash=transition_hash;
 sealResidualAudit(result,*pair,params_.exploration_boundary_polygon,params_.exploration_boundary_margin_m,padding);
 result.epoch=residual_context_;
 considerResidualCompletion(result,*pair,live.get(),now);
 RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),10000, "Active residual assessment %s: projection_pending=%zu %s",completionStatusName(result.status()),
   result.projection_pending,result.records().c_str());
}

bool FrontierExplorerNode::projectIngressScan(ObservationScan & sample,int64_t stamp,const PairedFloorMap & pair)
{
 if(!sample.cloud || stamp!=pair.source_stamp_ns ||
    rclcpp::Time(sample.cloud->header.stamp).nanoseconds()!=stamp) {
   residual_scan_gate_="missing_exact_cloud";return false;
 }
 if(sample.covered) {
   residual_scan_gate_=sample.covered->empty()?"empty_intersection":"matched_cloud";
   return !sample.covered->empty();
 }
 const auto & cloud=*sample.cloud;
 const OccupancyGrid2d grid(pair.floor);
 const int width=grid.getSizeX();
 const double floor=pair.floor->info.origin.position.z;
 const double low=floor+surface_goal_config_.body_bottom,high=floor+surface_goal_config_.body_height;
 const auto & targets=residual_option_->visible_cells;
 try {
  const auto transform=tf_buffer_->lookupTransform(params_.global_frame,cloud.header.frame_id,
    rclcpp::Time(stamp,get_clock()->get_clock_type()));
  tf2::Transform sensor;tf2::fromMsg(transform.transform,sensor);
  const auto & t=sensor.getOrigin();
  const octomap::point3d origin(t.x(),t.y(),t.z());
  std::set<int> covered;
  auto mark=[&](const octomap::point3d & point) {
   if(point.z()<low || point.z()>high){++sample.outside_band;return;}
   int x,y;
   if(!grid.worldToMapNoThrow(point.x(),point.y(),x,y)){++sample.outside_grid;return;}
   const int cell=y*width+x;
   if(std::binary_search(targets.begin(),targets.end(),cell))covered.insert(cell);
  };
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
  octomap::KeyRay ray;
  for(size_t i=0;x!=x.end() && i<params_.geometry_max_points;++x,++y,++z,++i) {
   if(!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)){++sample.filtered;continue;}
   const auto p=sensor*tf2::Vector3(*x,*y,*z);
   const octomap::point3d end(p.x(),p.y(),p.z());
   const auto delta=end-origin;
   if(delta.norm()<.1){++sample.filtered;continue;}
   ++sample.rays;
   const auto truncated=delta.norm()>4.?origin+delta*(4./delta.norm()):end;
   mark(truncated);
   if(pair.tree->computeRayKeys(origin,truncated,ray))
    for(const auto & key:ray)mark(pair.tree->keyToCoord(key));
   if(covered.size()==targets.size())break;
  }
  sample.covered.emplace(covered.begin(),covered.end());
  residual_scan_gate_=covered.empty()?"empty_intersection":"matched_cloud";
  return !covered.empty();
 }catch(const tf2::TransformException &){residual_scan_gate_="tf_unavailable";}
 catch(const std::exception & e){
   residual_scan_gate_="projection_error";
   RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Review projection failed stamp=%ld %s",stamp,e.what());
 }
 return false;
}

bool FrontierExplorerNode::serviceIngressReview(const std::shared_ptr<const PairedFloorMap> & pair,
 const std::shared_ptr<const octomap::OcTree> & live,const geometry_msgs::msg::Pose & pose)
{
 if(!ingress_review_requested_ || !active_layout_.projection_complete ||
    core_->goal_in_progress || surface_goal_future_.valid())return false;
 // The ordinary candidate queue is paused between committed legs. Waiting
 // for that same queue to drain here would deadlock the continuation.
 if(!residual_commitment_ && (!core_->pending_frontier_sequence.empty() ||
    (core_->callbacks.frontier_goal_validation_pending && core_->callbacks.frontier_goal_validation_pending())))
   return false;
 auto & reviews=floor_termination_.reviews();
 if(reviews.empty())return false;
 const OccupancyGrid2d grid(pair->floor);
 const auto start=std::make_pair(pose.position.x,pose.position.y);
 auto selected=reviews.end();
 double distance=std::numeric_limits<double>::infinity();
 // Preserve batch fairness and commitments. Discount small remaining workloads
 // within a scheduling round, bounded so distant tasks cannot dominate.
 auto cost=[](const ProvisionalIngress & review,double travel) {
   return travel+.5*std::log1p(review.entrances.size()-review.observed.size());
 };
 for(auto it=reviews.begin();it!=reviews.end();++it) {
  if(residual_commitment_ && residual_commitment_->view.ingress_review!=it->first)continue;
  if(std::none_of(it->second.cells.begin(),it->second.cells.end(),[&](int cell) {
     return pair->floor->data[cell]<0;
   })) {
   releaseResidualCommitment("unknown_cells_resolved");
   review_cursors_.erase(it->first);
   floor_termination_.release(it->first);
   saveIngressReviewProgress();
   active_layout_digest_=0;
   return true;
  }
  // A pending component cannot consume another component's review slot.
  if(!active_layout_.complete && std::none_of(active_layout_.work.begin(),active_layout_.work.end(),
     [&](const auto & work){return work.proof==it->first;}))continue;
  if(it->second.blocked) {
   // Park a failed review until local geometry, reachable approaches or
   // observation origin change. No final record participates in this loop.
   const auto region=std::find_if(active_residual_.regions.begin(),active_residual_.regions.end(),
     [&](const auto & item) {
      const auto & cells=item.second.region.cells;
      return !cells.empty() && floor_termination_.reviewOf(cells.front())==it->first;
     });
   if(region==active_residual_.regions.end())continue;
   auto digest=reviewGeometry(*pair,it->second,floorIngressModel(surface_goal_config_));
   mapHashMix(digest,region->second.input_hash);
   auto [entry,first]=review_wait_.try_emplace(it->first,digest,start);
   const auto & old=entry->second;
   if(first || (old.first==digest && std::hypot(start.first-old.second.first,start.second-old.second.second)<=.35))continue;
   review_wait_.erase(entry);
   review_cursors_.erase(it->first);review_remaining_.erase(it->first);
   it->second.blocked=false;
   it->second.attempts=0;
   it->second.tried.clear();
   if(!saveIngressReviewProgress())return true;
  }
  for(int cell:it->second.entrances) {
   const auto [x,y]=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
   const double next=std::hypot(x-start.first,y-start.second);
   if(selected==reviews.end() || (it->second.covered() && !selected->second.covered()) ||
      (it->second.covered()==selected->second.covered() &&
       std::make_tuple(review_batches_[it->first],it->second.attempts,cost(it->second,next))<
       std::make_tuple(review_batches_[selected->first],selected->second.attempts,cost(selected->second,distance)))) {
     distance=next;selected=it;
   }
  }
 }
 if(selected==reviews.end()) {
  residual_waiting_evidence_=true;
  RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),30000,"Floor handoff blocked: unresolved ingress reviews");
  return false;
 }
 const int id=selected->first;
 auto & review=selected->second;
 std::vector<int> unknown;
 for(int cell:review.cells)if(pair->floor->data[cell]<0)unknown.push_back(cell);
 if(review.covered()) {
  if(!live || !pairedSourceCaughtUp(*pair,live.get())) {
   RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,
     "Review certificate id=%d withheld=live_pair_mismatch",id);
   return false;
  }
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
  const auto model=floorIngressModel(surface_goal_config_);
  const auto ingress=inspectFloorIngress(*pair,start,model,deadline);
  if(ingress.excludes(unknown) || refinedFloorIngressExcludes(*pair,start,model,ingress,unknown,deadline)) {
   try {
    const FloorTerminationRecord record{pair,model,start,unknown,review.entrances,
      review.source_digest,review.last_scan,review.witness};
    if(!writeFloorTermination(floor_termination_dir_,record)) {
     review.blocked=true;
     saveIngressReviewProgress();
     RCLCPP_ERROR(get_logger(),"Cannot save final ingress review %d",id);
     return true;
    }
    floor_termination_.rememberFinal(terminationRecordName(record));
   }catch(const std::exception & e) {
    review.blocked=true;
    saveIngressReviewProgress();
    RCLCPP_ERROR(get_logger(),"Cannot save final ingress review %d: %s",id,e.what());
    return true;
   }
   floor_termination_.accept(unknown);
   RCLCPP_INFO(get_logger(),"Terminated residual review=%d cells=%zu area=%.3f source=%lu",
     id,unknown.size(),unknown.size()*std::pow(pair->floor->info.resolution,2),pair->version.source_digest);
  }else if(!ingress.complete || std::chrono::steady_clock::now()>=deadline) {
   review.blocked=true;
   saveIngressReviewProgress();
   RCLCPP_WARN(get_logger(),"Ingress review %d incomplete physical proof; handoff withheld reason=%s",id,
      !ingress.complete?"ingress_incomplete":"refinement_deadline");
   return true;
  }else {
   // Removing a physical exclusion permits normal route discovery. It
   // does not certify a path or turn an unverified region into completion.
   ingress_review_requested_=false;
   RCLCPP_INFO(get_logger(),"Ingress review %d reopened for normal path verification reason=physical_exclusion_not_proven",id);
  }
  floor_termination_.release(id);
  review_cursors_.erase(id);
  saveIngressReviewProgress();
  active_layout_digest_=0;
  residual_audit_stability_.reset();
  return true;
 }
 if(review.attempts>=3) {
  RCLCPP_WARN(get_logger(),"Ingress review %d exhausted approaches (%zu/%zu entrance cells freshly observed)",
    id,review.observed.size(),review.entrances.size());
  review.blocked=true;
  saveIngressReviewProgress();
  return true;
 }
 auto region=std::find_if(active_residual_.regions.begin(),active_residual_.regions.end(),[&](const auto & entry) {
   return (!residual_commitment_ || entry.first==residual_commitment_->region) &&
    !entry.second.region.cells.empty() && floor_termination_.reviewOf(entry.second.region.cells.front())==id;
 });
 if(region==active_residual_.regions.end()){
   releaseResidualCommitment("review_region_missing");
   RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Review id=%d reason=region_missing",id);
   return true;
 }
 auto config=surface_goal_config_;
 VisibilitySensor sensor;
 try {
  const auto feet=tf_buffer_->lookupTransform(params_.global_frame,"base_footprint",tf2::TimePointZero);
  const auto mount=tf_buffer_->lookupTransform("base_footprint",visibility_sensor_frame_,tf2::TimePointZero);
  const double age=get_clock()->now().seconds()-rclcpp::Time(feet.header.stamp).seconds();
  if(age<-.1 || age>.5)return true;
  config.support_reference_height=pose.position.z-feet.transform.translation.z;
  const auto & t=mount.transform.translation;
  const auto & q=mount.transform.rotation;
  sensor.x=t.x;sensor.y=t.y;sensor.z=t.z;
  sensor.qx=q.x;sensor.qy=q.y;sensor.qz=q.z;sensor.qw=q.w;
  sensor.min_pitch=visibility_min_pitch_*M_PI/180.;sensor.max_pitch=visibility_max_pitch_*M_PI/180.;
 }catch(const tf2::TransformException &){return true;}
 SpatialRegion task;
 task.region=region->second.region;
 task.region.state="unverified";
 task.ingress_review=id;resumeResidualPrefix(task);
 review_inputs_=reviewInputs(*pair,review,floorIngressModel(surface_goal_config_));
 if(review_cursor_inputs_[id]!=review_inputs_.columns) {
   review_cursors_.erase(id);review_remaining_.erase(id);
   review_cursor_inputs_[id]=review_inputs_.columns;
 }
 task.cursor=review_start_cursor_=review_cursors_[id];
 if(residual_commitment_ && residual_commitment_->matches(task.region.id,id))
   task.station_vetoes=residual_commitment_->station_vetoes;
 missed_stations_[id].refresh(*pair,floorIngressModel(surface_goal_config_),task.station_vetoes);
 if(review_remaining_.count(id))task.scan_remaining=review_remaining_.at(id);
 review_remaining_.erase(id);
 std::set_difference(review.entrances.begin(),review.entrances.end(),review.observed.begin(),
   review.observed.end(),std::back_inserter(task.frontier));
 if(task.scan_remaining>0) {
   auto previous=review_orders_.find(id);
   if(previous!=review_orders_.end() && previous->second.frontier==task.frontier)
     task.order=previous->second.cells;
   else {task.cursor=review_start_cursor_=0;task.scan_remaining=-1;}
 }
 review_orders_.erase(id);
 auto excluded=floor_termination_.cells();
 for(size_t cell=0;cell<excluded.size();++cell)excluded[cell]=floor_termination_.excluded(cell);
 // A visited view is not an obstacle. Inflating it in the transit grid
 // would isolate the measured start immediately after partial coverage.
 task.station_vetoes.insert(review.tried.begin(),review.tried.end());
 const ResidualPose body{pose.position.x,pose.position.y,pose.position.z,residualYaw(pose.orientation)};
 const auto boundary=params_.exploration_boundary_polygon;
 const double margin=params_.exploration_boundary_margin_m;
 const auto epoch=random_epoch_;
 ++review_batches_[id];
 ++review.attempts;
 if(!saveIngressReviewProgress())return true;
 ingress_review_worker_=id;
 auto retry_map=residual_commitment_ && residual_commitment_->replans?live:nullptr;
 active_plan_future_=std::async(std::launch::async,[pair,retry_map,task,body,config,sensor,boundary,margin,epoch,excluded] {
   return planSpatialRegion(*pair,task,body,config,sensor,boundary,margin,5.,4,1,epoch,{},0.,{},excluded,retry_map.get());
 });
 RCLCPP_INFO(get_logger(),"Starting ingress review %d attempt=%u remaining_entrances=%zu gen=%lu",
   id,review.attempts,task.frontier.size(),pair->version.octomap_generation);
 return true;
}
} // namespace frontier_exploration_ros2
