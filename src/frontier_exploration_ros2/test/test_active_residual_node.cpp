#include <gtest/gtest.h>
#include "frontier_exploration_ros2/frontier_explorer_node.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <thread>
namespace frontier_exploration_ros2 {
struct ActiveResidualNodeTestAccess {
 using Nav=nav2_msgs::action::NavigateToPose;using Compute=nav2_msgs::action::ComputePathToPose;
 static void pose(FrontierExplorerNode & n,double x,double y) {
  auto stamp=n.now();for(auto child:{n.params_.robot_base_frame,std::string("base_footprint")}) {
   geometry_msgs::msg::TransformStamped tf;tf.header.frame_id="map";tf.header.stamp=stamp;tf.child_frame_id=child;
   tf.transform.rotation.w=1;tf.transform.translation.x=x;tf.transform.translation.y=y;
   tf.transform.translation.z=child=="base_footprint"?0:.21;n.tf_buffer_->setTransform(tf,"fixture",false);
  }
  geometry_msgs::msg::TransformStamped sensor;sensor.header.frame_id="base_footprint";sensor.header.stamp=stamp;
  sensor.child_frame_id=n.visibility_sensor_frame_;sensor.transform.rotation.w=1;sensor.transform.translation.z=.2;n.tf_buffer_->setTransform(sensor,"fixture",true);
 }
 static void setup(FrontierExplorerNode & n) {
  auto p=std::make_shared<PairedFloorMap>();auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>();
  f->header.frame_id="map";f->header.stamp=n.now();f->info.width=50;f->info.height=30;f->info.resolution=.1;f->info.origin.orientation.w=1;f->data.assign(1500,0);
  f->data[15*50+35]=f->data[16*50+35]=-1;auto tree=std::make_shared<octomap::OcTree>(.1);
  for(int x=0;x<50;++x)for(int y=0;y<30;++y) {
   tree->updateNode(octomap::point3d((x+.5)*.1,(y+.5)*.1,-.05),true);
   for(int z=0;z<10;++z)if(f->data[y*50+x]>=0)tree->updateNode(octomap::point3d((x+.5)*.1,(y+.5)*.1,(z+.5)*.1),false);
  }
  p->floor=f;p->tree=tree;p->version={1,1,1,floorDigest(*f)};p->source_stamp=n.now().seconds();
  n.paired_floor_map_=p;n.surface_map_=tree;n.surface_hint_map_=f;n.surface_map_time_s_=p->source_stamp;
  n.core_->map=OccupancyGrid2d(*f);n.core_->costmap=OccupancyGrid2d(*f);n.core_->exploration_enabled=true;
  n.floor_cleanup_mode_=false;n.runtime_state_=FrontierExplorerNode::RuntimeState::RUNNING;
  n.active_residual_epoch_=n.random_epoch_;pose(n,.5,1.5);
  auto layout=extractResidualLayout(OccupancyGrid2d(*f),{.5,1.5},{},0,std::chrono::steady_clock::now()+std::chrono::seconds(5));
  n.active_residual_.sync(layout,*p,{},0,.56);
 }
 static bool ready(FrontierExplorerNode & n){return n.residual_compute_client_->action_server_is_ready() && n.navigate_to_pose_client_->action_server_is_ready();}
 static void begin(FrontierExplorerNode & n,double requested_height_offset=0.) {
  auto id=n.active_residual_.regions.begin()->first;VisibilitySensor s;s.z=.2;
  auto plan=planSpatialRegion(*n.paired_floor_map_,n.active_residual_.regions.at(id),{.5,1.5,.21,0},n.surface_goal_config_,s,{},0,5,4,4,n.random_epoch_);
  ASSERT_TRUE(plan.selected);auto selected=*plan.selected;selected.pose.z+=requested_height_offset;auto evidence=plan.evidence;ASSERT_TRUE(n.active_residual_.apply(std::move(plan)));
  n.floor_cleanup_mode_=true;n.beginResidualNav2Check(selected,id,evidence);
 }
 static void reviewRecheck(FrontierExplorerNode & n,bool obstacle) {
  auto pair=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  const auto model=floorIngressModel(n.surface_goal_config_);
  const auto id=n.active_residual_.regions.begin()->first;
  const auto & region=n.active_residual_.regions.at(id).region;
  n.floor_termination_.reset("test",floorSchemaDigest(*pair->floor),pair->floor->data.size());
  ProvisionalIngress review;
  review.cells=region.cells;
  review.entrances=ingressReviewEntrances(OccupancyGrid2d(pair->floor),review.cells);
  const int review_id=n.floor_termination_.provision(review);
  ASSERT_GT(review_id,0);
  auto evidence=beginMapEvidence(*pair,.5,1.5);
  sealDependency(evidence,{0,0,0,5.,3.,0,0},*pair);
  n.review_inputs_=reviewInputs(*pair,review,model);
  auto tree=std::make_shared<octomap::OcTree>(*pair->tree);
  tree->setNodeValue(octomap::point3d(3.85,1.75,.35),3.f);
  if(obstacle)tree->setNodeValue(octomap::point3d(1.25,1.55,.35),3.f);
  tree->updateInnerOccupancy();
  pair->tree=tree;++pair->version.octomap_generation;++pair->version.source_digest;
  EXPECT_EQ(reviewInputs(*pair,review,model).columns,n.review_inputs_.columns);
  EXPECT_NE(reviewGeometry(*pair,review,model),reviewGeometry(*n.paired_floor_map_,review,model));
  n.paired_floor_map_=pair;n.surface_map_=tree;n.surface_map_time_s_=n.now().seconds();
  SpatialAttempt option;option.pose={2.,1.5,0,0};option.cell=770;
  option.ingress_review=review_id;option.visible_cells={784};
  VisibilitySensor sensor;sensor.z=.2;
  const ResidualPose feet{.5,1.5,0,0};
  ASSERT_EQ(spatialVersionFailure(evidence,*pair),nullptr);
  const auto reason=recheckReviewRoute(*pair,*tree,{.5,1.5,.21,0},feet,option,
    {feet,option.pose},n.surface_goal_config_,sensor,{},0);
  if(obstacle){EXPECT_STREQ(reason,"segment_collision");return;}
  ASSERT_EQ(reason,nullptr);
  n.floor_cleanup_mode_=true;
  n.beginResidualNav2Check(option,id,evidence);
 }
 static void beginTransit(FrontierExplorerNode & n,double y,bool narrow,bool wall,bool live_obstacle=false) {
  auto pair=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  auto tree=std::make_shared<octomap::OcTree>(*pair->tree);
  if(wall) {
   for(double x=1.25;x<1.85;x+=.1)
    tree->setNodeValue(octomap::point3d(x,1.75,.35),tree->getClampingThresMaxLog());
  }
  tree->updateInnerOccupancy();pair->tree=tree;
  n.paired_floor_map_=pair;n.surface_map_=tree;n.surface_map_time_s_=n.now().seconds();
  if(live_obstacle) {
   auto live=std::make_shared<octomap::OcTree>(*tree);
   live->setNodeValue(octomap::point3d(2.05,1.45,.35),live->getClampingThresMaxLog());
   live->updateInnerOccupancy();n.surface_map_=live;
  }
  n.surface_goal_config_.clearance_margin=.04;
  n.surface_goal_config_.narrow_clearance_margin=narrow?.01:0.;
  pose(n,.5,y);
  SpatialAttempt attempt;attempt.pose={2.75,y,0.,0.};
  attempt.visible_cells={15*50+35,16*50+35};
  auto evidence=beginMapEvidence(*pair,.5,y);
  sealDependency(evidence,{0,0,0,5.,3.,0,0},*pair);
  n.floor_cleanup_mode_=true;
  n.beginResidualNav2Check(attempt,n.active_residual_.regions.begin()->first,evidence);
 }
 static void beginProjectedTransit(FrontierExplorerNode & n,bool dynamic_obstacle,bool static_only=true) {
  n.set_parameter(rclcpp::Parameter("projection_costmaps_static_only",static_only));
  auto pair=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*pair->floor);
  for(int y=0;y<int(floor->info.height);++y)floor->data[y*50+15]=100;
  floor->header.stamp=n.now();pair->floor=floor;pair->version.floor_digest=floorDigest(*floor);
  n.paired_floor_map_=pair;n.surface_hint_map_=floor;n.surface_map_time_s_=n.now().seconds();
  auto cost=std::make_shared<nav_msgs::msg::OccupancyGrid>(*floor);
  if(dynamic_obstacle)cost->data[15*50+19]=100;
  n.core_->map=OccupancyGrid2d(*floor);n.core_->costmap=OccupancyGrid2d(*floor);
  n.core_->local_costmap=OccupancyGrid2d(*cost);
  const auto id=n.active_residual_.regions.begin()->first;
  VisibilitySensor sensor;sensor.z=.2;
  auto plan=planSpatialRegion(*pair,n.active_residual_.regions.at(id),{.5,1.5,.21,0},
   n.surface_goal_config_,sensor,{},0,5,4,4,n.random_epoch_);
  ASSERT_TRUE(plan.selected);
  const auto option=*plan.selected;
  ASSERT_GT(option.pose.x,1.6);
  const auto evidence=plan.evidence;ASSERT_TRUE(n.active_residual_.apply(std::move(plan)));
  n.floor_cleanup_mode_=true;n.beginResidualNav2Check(option,id,evidence);
 }
 static int phase(FrontierExplorerNode & n){return int(n.residual_phase_);}
 static SpatialOutcome outcome(FrontierExplorerNode & n) {
  EXPECT_FALSE(n.active_residual_.history.empty());
  return n.active_residual_.history.empty()?SpatialOutcome::Ready:n.active_residual_.history.back().attempt.outcome;
 }
 static size_t noGainCount(FrontierExplorerNode & n) {
  size_t count=0;for(auto & r:n.active_residual_.regions)for(auto & a:r.second.attempts)count+=a.second.outcome==SpatialOutcome::ObservedNoGain;return count;
 }
 static SpatialAttempt observed(FrontierExplorerNode & n) {
  for(auto & r:n.active_residual_.regions)for(auto & a:r.second.attempts)if(a.second.arrived)return a.second;
  return {};
 }
 static SpatialAttempt lastVisit(FrontierExplorerNode & n) {
  EXPECT_FALSE(n.active_residual_.history.empty());
  return n.active_residual_.history.empty()?SpatialAttempt{}:n.active_residual_.history.back().attempt;
 }
 static void map(FrontierExplorerNode & n,bool gain=false,int64_t source=-1) {
  auto p=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);f->header.stamp=n.now();p->floor=f;
  if(gain && !n.residual_unknown_window_.keys.empty()) {
   auto tree=std::make_shared<octomap::OcTree>(*p->tree);tree->updateNode(n.residual_unknown_window_.keys.front(),false);p->tree=tree;n.surface_map_=tree;
  }
  ++p->version.octomap_generation;++p->version.floor_map_generation;p->source_stamp_ns=source<0?n.now().nanoseconds():source;p->source_stamp=p->source_stamp_ns*1e-9;
  // This fixture publishes the unchanged live tree as well as its latest slice.
  n.paired_floor_map_=p;n.surface_hint_map_=f;n.surface_map_time_s_=p->source_stamp;
 }
 static void updatePlannedEntrance(FrontierExplorerNode & n,int64_t source) {
  map(n,false,source);
  auto p=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
  ASSERT_FALSE(n.residual_option_->visible_cells.empty());
  auto tree=std::make_shared<octomap::OcTree>(*p->tree);
  for(int cell:n.residual_option_->visible_cells) {
   floor->data.at(cell)=0;
   const auto [x,y]=OccupancyGrid2d(floor).mapToWorld(cell%floor->info.width,cell/floor->info.width);
   for(int z=0;z<8;++z)tree->updateNode(octomap::point3d(x,y,.05+.1*z),false);
  }
  p->floor=floor;p->tree=tree;p->version.floor_digest=floorDigest(*floor);
  n.paired_floor_map_=p;n.surface_hint_map_=floor;n.surface_map_=tree;
 }
 static void addPendingEntrance(FrontierExplorerNode & n) {
  auto p=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
  floor->data[24*50+32]=-1;
  p->floor=floor;p->version.floor_digest=floorDigest(*floor);
  ++p->version.floor_map_generation;
  n.paired_floor_map_=p;n.surface_hint_map_=floor;
 }
 static bool entranceRequested(const FrontierExplorerNode & n){return n.entrance_search_requested_;}
 static void service(FrontierExplorerNode & n){n.serviceActiveResidual();}
 static int64_t lidar(FrontierExplorerNode & n,bool malformed=false) {
  auto msg=std::make_shared<sensor_msgs::msg::PointCloud2>();msg->header.frame_id="map";msg->header.stamp=n.tf_buffer_->lookupTransform("map",n.params_.robot_base_frame,tf2::TimePointZero).header.stamp;
  if(!malformed) {
   sensor_msgs::PointCloud2Modifier modifier(*msg);modifier.setPointCloud2FieldsByString(1,"xyz");modifier.resize(1);
   sensor_msgs::PointCloud2Iterator<float> x(*msg,"x"),y(*msg,"y"),z(*msg,"z");*x=1;*y=1;*z=.2;
  }else{msg->width=1;msg->height=1;}
  n.residualCloudCallback(msg);const auto stamp=rclcpp::Time(msg->header.stamp).nanoseconds();
  return n.residual_input_scans_.count(stamp)?stamp:-1;
 }
 static int emptyFrontier(FrontierExplorerNode & n) {
  auto recoveries=std::make_shared<int>(0);
  n.core_->callbacks.frontier_search=[](const auto &,const auto &,const auto &,const auto &,double,bool){return FrontierSearchResult{};};
  n.core_->callbacks.frontier_goal_validation_pending=[](){return false;};n.core_->callbacks.floor_cleanup_data_ready=[](){return true;};
  n.core_->callbacks.request_random_recovery=[recoveries](const auto &,bool)->std::optional<geometry_msgs::msg::PoseStamped>{++*recoveries;return {};};
  n.core_->try_send_next_goal();return *recoveries;
 }
 static void changeObservationSchema(FrontierExplorerNode & n,bool resolution) {
  auto p=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  if(resolution){p->tree=std::make_shared<octomap::OcTree>(.2);n.surface_map_=p->tree;}
  else{auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);f->info.origin.position.z=3.;p->floor=f;n.surface_hint_map_=f;}
  ++p->version.octomap_generation;++p->version.floor_map_generation;p->version.floor_digest=floorDigest(*p->floor);n.paired_floor_map_=p;
 }
 static void completeFloor(FrontierExplorerNode & n) {
  auto p=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
  auto tree=std::make_shared<octomap::OcTree>(*p->tree);
  for(int cell=0;cell<int(f->data.size());++cell)if(f->data[cell]<0)for(int z=0;z<10;++z)tree->updateNode(octomap::point3d((cell%50+.5)*.1,(cell/50+.5)*.1,(z+.5)*.1),false);
  f->data.assign(f->data.size(),0);f->header.stamp=n.now();p->floor=f;p->tree=tree;p->version.floor_digest=floorDigest(*f);
  ++p->version.octomap_generation;++p->version.floor_map_generation;p->source_stamp=n.now().seconds();
  n.paired_floor_map_=p;n.surface_map_=tree;n.surface_hint_map_=f;n.core_->map=OccupancyGrid2d(*f);n.core_->costmap=OccupancyGrid2d(*f);
  n.floor_cleanup_mode_=true;
 }
 static msg::FloorSession enableManagedCompletion(FrontierExplorerNode & n) {
  n.managed_floor_sessions_=true;
  auto & session=n.floor_session_;
  session.task_id=newSessionIdentity();session.floor_session_id=newSessionIdentity();
  n.explorer_instance_=newSessionIdentity();session.explorer_instance=n.explorer_instance_;session.map_producer=newSessionIdentity();
  session.generation=1;session.phase=session.ACTIVE;session.started_at=n.now();session.heartbeat=session.started_at;
  n.floor_completion_v5_pub_=n.create_publisher<msg::FloorCompletion>(
    "/explore/floor_completion",rclcpp::QoS(1).reliable().transient_local());
  auto pair=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  pair->version.scope={session.task_id,session.floor_session_id,session.map_producer,session.generation};
  n.paired_floor_map_=pair;
  return session;
 }
 static bool cleanup(FrontierExplorerNode & n){return n.floor_cleanup_mode_;}
 static void changeOffRouteVoxel(FrontierExplorerNode & n) {
  auto tree=std::make_shared<octomap::OcTree>(*n.surface_map_);
  tree->updateNode(octomap::point3d(.55,.45,.35),true);
  n.surface_map_=tree;
 }
 static void occupyUpperFloor(FrontierExplorerNode & n) {
  auto tree=std::make_shared<octomap::OcTree>(*n.surface_map_);
  tree->updateNode(octomap::point3d(.6,1.5,3.),true);
  n.surface_map_=tree;
 }
 static void unpairHint(FrontierExplorerNode & n) {
  auto hint=std::make_shared<nav_msgs::msg::OccupancyGrid>(*n.surface_hint_map_);
  hint->data.front()=-1;n.surface_hint_map_=hint;
 }
 static bool pathAwaitingDispatch(FrontierExplorerNode & n){return n.residual_path_.has_value();}
 static void occupyLiveRoute(FrontierExplorerNode & n) {
  auto tree=std::make_shared<octomap::OcTree>(*n.surface_map_);
  tree->updateNode(octomap::point3d(.6,1.5,.35),true);
  n.surface_map_=tree;
 }
 static void replayBeforeArrival(FrontierExplorerNode & n) {
  const auto stamp=n.residual_scan_after_-1;
  n.residual_input_scans_[stamp].frame="map";map(n,false,stamp);
 }
 static void expireNavigation(FrontierExplorerNode & n) {
  n.residual_nav_started_=n.now().seconds()-n.params_.floor_cleanup_budget_s-1;
 }
 static bool cancelPending(FrontierExplorerNode & n){return n.residual_cancel_outcome_.has_value();}
 static int dispatch(FrontierExplorerNode & n){return n.residual_dispatch_;}
 static void lateResult(FrontierExplorerNode & n,int id){n.activeResidualNavigationResult(id,4);}
 static int64_t fused(FrontierExplorerNode & n){return n.residual_last_fused_;}
 static void staleMap(FrontierExplorerNode & n,bool expire) {
  auto p=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
  f->header.stamp=rclcpp::Time(n.now().nanoseconds()-5000000000LL);p->floor=f;n.paired_floor_map_=p;n.surface_hint_map_=f;n.floor_cleanup_mode_=true;
  if(expire)n.residual_phase_started_=n.now().seconds()-n.params_.floor_cleanup_budget_s-1;
 }
 static bool ownsMotion(FrontierExplorerNode & n) {
  n.floor_cleanup_mode_=true;
  return n.core_->callbacks.residual_task_pending();
 }
 static void finishedWorker(FrontierExplorerNode & n){n.active_plan_future_=std::async(std::launch::async,[]{return SpatialPlan{};});}
 static bool workerValid(FrontierExplorerNode & n){return n.active_plan_future_.valid();}
 static void stop(FrontierExplorerNode & n){n.requestStopExplorationRuntime(false,"test stop");}
 static void allVetoed(FrontierExplorerNode & n) {
   SpatialAttempt v;v.ingress_review=7;
   n.residual_commitment_=ResidualCommitment{31,v,0,0.};
   n.residual_commitment_->region_only=true;
   EXPECT_FALSE(n.handleStationVeto(32,7,11,"visibility"));
   for(int k=0;k<4;++k) {
     ASSERT_TRUE(n.residual_commitment_);
     ASSERT_TRUE(n.handleStationVeto(31,7,11+k,"visibility"));
   }
   EXPECT_FALSE(n.residual_commitment_);
   EXPECT_FALSE(n.preferIngressReview(true));
 }
 static void reviewEntrance(FrontierExplorerNode & n,bool open,bool covered,bool multi=false,bool veto=false,bool blocked=false,bool restart=false) {
  struct ReviewDirectory {
   std::filesystem::path path=std::filesystem::temp_directory_path()/("go2-review-"+newSessionIdentity());
   ~ReviewDirectory() {std::error_code error;std::filesystem::remove_all(path,error);}
  } directory;
  n.floor_termination_dir_=directory.path;
  auto original=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*original->floor);
  auto tree=std::make_shared<octomap::OcTree>(*original->tree);
  std::fill(floor->data.begin(),floor->data.end(),0);
  std::vector<int> cells;
  for(int y=8;y<=20;++y)for(int x=20;x<=32;++x) {
   const int cell=y*50+x;
   if(multi?(x==26 && y==14):(x>20 && x<32 && y>8 && y<20)) {
    floor->data[cell]=-1;
    cells.push_back(cell);
   }else {
    floor->data[cell]=100;
    for(int layer=0;layer<6;++layer)
     tree->setNodeValue(octomap::point3d((x+.5)*.1,(y+.5)*.1,(layer+.5)*.1),3.f);
   }
  }
  auto digest=[](const octomap::OcTree & octree) {
   octomap_msgs::msg::Octomap serialized;
   octomap_msgs::fullMapToMsg(octree,serialized);
   serialized.header.frame_id="map";
   return octomapDigest(serialized);
  };
  const auto model=floorIngressModel(n.surface_goal_config_);
  original->floor=floor;
  original->tree=tree;
  original->version.scope={"review-task","session","slice",1};
  original->version.floor_digest=floorDigest(*floor);
  original->version.source_digest=digest(*tree);
  original->source_stamp_ns=n.now().nanoseconds()-100000000;
  const auto schema=floorSchemaDigest(*floor);
  if(restart) {
   for(int i=0;i<20;++i)floor->data[50+i*2]=-1;
   original->version.floor_digest=floorDigest(*floor);
  }
  const auto entrances=ingressReviewEntrances(OccupancyGrid2d(floor),cells);
  ASSERT_TRUE(inspectFloorIngress(*original,{.5,1.5},model,
    std::chrono::steady_clock::now()+std::chrono::seconds(1)).excludes(cells));
  const FloorTerminationRecord witness{original,model,{.5,1.5},cells,entrances,
    original->version.source_digest,0};
  ASSERT_TRUE(writeFloorTermination(directory.path,witness));
  n.floor_termination_.reset("review-task",schema,floor->data.size());
  ProvisionalIngress review;
  review.cells=cells;
  review.entrances=entrances;
  review.source_digest=original->version.source_digest;
  review.source_generation=original->version.octomap_generation;
  review.witness=terminationRecordName(witness);
  review.attempts=covered?1:3;
  auto current=std::make_shared<PairedFloorMap>(*original);
  ++current->version.octomap_generation;
  ++current->version.floor_map_generation;
  current->source_stamp_ns=n.now().nanoseconds();
  if(covered && !multi) {
   review.recordScan(entrances);
   review.last_scan=current->source_stamp_ns;
  }
  if(open) {
   auto changed_floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*floor);
   auto changed_tree=std::make_shared<octomap::OcTree>(*tree);
   for(int y=11;y<=17;++y) {
    changed_floor->data[y*50+20]=0;
    for(int layer=0;layer<6;++layer)
     changed_tree->setNodeValue(octomap::point3d(2.05,(y+.5)*.1,(layer+.5)*.1),-2.f);
   }
   current->floor=changed_floor;
   current->tree=changed_tree;
   current->version.floor_digest=floorDigest(*changed_floor);
   current->version.source_digest=digest(*changed_tree);
  }
  const int review_id=n.floor_termination_.provision(std::move(review));
  ASSERT_GT(review_id,0);
  if(multi) {
   ASSERT_EQ(entrances.size(),4u);
   ReviewMisses missed;
   auto & sight=missed.views[9];sight.origin={.5f,1.5f,.32f};sight.targets={entrances.front()};
   auto copy=*current;auto local=std::make_shared<octomap::OcTree>(*copy.tree);copy.tree=local;
   sight.evidence=sight.digest(copy,model);
   auto changed=n.floor_termination_.reviews().at(review_id);
   changed.recordScan({entrances.back()});
   ++copy.version.octomap_generation;
   std::set<int> vetoed;
   missed.refresh(copy,model,vetoed);EXPECT_TRUE(vetoed.count(9));
   auto * node=local->search(sight.origin);
   local->setNodeValue(sight.origin,node && local->isNodeOccupied(node)?-2.f:2.f);
   vetoed.clear();missed.refresh(copy,model,vetoed);EXPECT_TRUE(vetoed.count(9));
   n.active_residual_epoch_=n.residual_context_;
   n.paired_floor_map_=current;
   n.active_layout_.projection_complete=n.active_layout_.complete=true;
   unsigned station=0;
   for(int cell:entrances) {
    ++station;
    if(station==3 && blocked) {
      const auto & r=n.floor_termination_.reviews().at(review_id);
      const auto tried=r.tried;
      ASSERT_EQ(r.observed.size(),2u);
      n.residual_phase_=FrontierExplorerNode::ResidualPhase::Parking;
      n.residual_region_=41;n.residual_option_.emplace();
      n.residual_option_->ingress_review=review_id;n.residual_option_->cell=17;
      n.finishResidualAttempt(SpatialOutcome::NavigationFailed,"station_execution_blocked");
      ASSERT_TRUE(n.residual_commitment_);
      EXPECT_EQ(n.residual_commitment_->station_vetoes.count(17),1u);
      EXPECT_EQ(n.residual_commitment_->execution_vetoes,1u);
      EXPECT_EQ(r.tried,tried);EXPECT_EQ(r.observed.size(),2u);
    }
    if(station==2 && veto) {
      pose(n,.5,1.5);
      n.residual_phase_=FrontierExplorerNode::ResidualPhase::AwaitBaseline;
      n.residual_option_.emplace();n.residual_option_->arrived=true;
      n.residual_option_->ingress_review=review_id;n.residual_option_->cell=16;
      n.finishResidualAttempt(SpatialOutcome::ObservedNoGain,"visibility_lost");
      ASSERT_TRUE(n.residual_commitment_);EXPECT_TRUE(n.residual_commitment_->region_only);
      EXPECT_FALSE(n.floor_termination_.reviews().at(review_id).tried.count(16));
      n.residual_phase_=FrontierExplorerNode::ResidualPhase::CheckingPath;
      n.residual_region_=41;n.residual_option_.emplace();
      n.residual_option_->ingress_review=review_id;n.residual_option_->cell=17;
      n.finishResidualAttempt(SpatialOutcome::Timeout,"observation_tf_stale");
      ASSERT_TRUE(n.residual_commitment_);
      EXPECT_EQ(n.residual_commitment_->dispatch_retries,1u);
      EXPECT_EQ(n.floor_termination_.reviews().at(review_id).observed.size(),1u);
      EXPECT_FALSE(n.floor_termination_.reviews().at(review_id).tried.count(17));
      ASSERT_TRUE(n.floor_termination_.saveReviews(directory.path,model));
      FloorTerminationMask restored;restored.reset("review-task",schema,floor->data.size());
      ASSERT_TRUE(restored.loadReviews(directory.path/(terminationFilePrefix("review-task",schema)+"reviews.cdr"),model));
      EXPECT_EQ(restored.reviews().begin()->second.tried,std::set<int>{1});
      EXPECT_EQ(restored.reviews().begin()->second.observed.size(),1u);
      const auto & r=n.floor_termination_.reviews().at(review_id);
      const auto tried=r.tried;const auto observed_before=r.observed;
      n.residual_phase_=FrontierExplorerNode::ResidualPhase::CheckingPath;
      n.residual_option_.emplace();n.residual_option_->ingress_review=review_id;n.residual_option_->cell=17;
      n.finishResidualAttempt(SpatialOutcome::StaleMap,"dynamic_costmap_conflict");
      ASSERT_TRUE(n.residual_commitment_);
      EXPECT_TRUE(n.preferIngressReview(true));
      EXPECT_EQ(n.residual_commitment_->station_vetoes.count(17),1u);
      EXPECT_FALSE(n.residual_commitment_->station_vetoes.count(station));
      EXPECT_EQ(tried,r.tried);EXPECT_EQ(observed_before,r.observed);
    }
    n.residual_phase_=FrontierExplorerNode::ResidualPhase::AwaitBaseline;
    n.residual_option_.emplace();auto & v=*n.residual_option_;
    v.ingress_review=review_id;v.arrived=true;v.visible_cells={cell};
    v.pose={.5,1.5,0.,0.};v.cell=station;
    n.residual_region_=41;
    n.residual_scan_after_=0;
    pose(n,.5,1.5);
    auto cloud=std::make_shared<sensor_msgs::msg::PointCloud2>();
    cloud->header.frame_id="late_sensor_"+std::to_string(station);
    cloud->header.stamp=n.tf_buffer_->lookupTransform("map",n.params_.robot_base_frame,tf2::TimePointZero).header.stamp;
    sensor_msgs::PointCloud2Modifier mod(*cloud);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(1);
    sensor_msgs::PointCloud2Iterator<float> x(*cloud,"x"),y(*cloud,"y"),z(*cloud,"z");
    *x=(cell%50+.5)*.1;*y=(cell/50+.5)*.1;*z=.25;
    const auto stamp=rclcpp::Time(cloud->header.stamp).nanoseconds();
    current->source_stamp_ns=stamp;
    n.residualCloudCallback(cloud);
    ASSERT_TRUE(n.residual_input_scans_.count(stamp));
    ASSERT_FALSE(n.residualScanAtTarget(stamp));
    EXPECT_STREQ(n.residual_scan_gate_,"tf_unavailable");
    geometry_msgs::msg::TransformStamped tf;tf.header.frame_id="map";tf.header.stamp=cloud->header.stamp;
    tf.child_frame_id=cloud->header.frame_id;tf.transform.rotation.w=1;
    n.tf_buffer_->setTransform(tf,"late",true);
    ASSERT_TRUE(n.residualScanAtTarget(stamp));
    auto & sample=n.residual_input_scans_.at(stamp);
    EXPECT_FALSE(n.projectIngressScan(sample,stamp+1,*current));
    ASSERT_TRUE(n.projectIngressScan(sample,stamp,*current));
    auto & pending=n.floor_termination_.reviews().at(review_id);
    n.recordReviewCoverage(pending,*sample.covered,stamp);
    EXPECT_EQ(pending.observed.size(),station);
    v.fresh_cloud=true;
    n.finishResidualAttempt(SpatialOutcome::ObservedNoGain,"paired_ingress_review_scan");
    if(station<4) {
     ASSERT_TRUE(n.residual_commitment_);EXPECT_TRUE(n.residual_commitment_->region_only);
     EXPECT_TRUE(n.preferIngressReview(true));// The no-gain stop consumes a station, but never counts as coverage.
     EXPECT_EQ(n.residual_commitment_->stations,station+unsigned(veto && station>=2));
    }else EXPECT_FALSE(n.residual_commitment_);
   }
   n.ingress_review_requested_=false;
  }
  n.active_residual_.regions.clear();
  geometry_msgs::msg::Pose measured;
  measured.position.x=.5;measured.position.y=1.5;measured.orientation.w=1.;
  EXPECT_FALSE(n.serviceIngressReview(current,current->tree,measured));
  EXPECT_FALSE(n.floor_termination_.contains(cells.front()));
  n.ingress_review_requested_=true;
  ASSERT_TRUE(n.serviceIngressReview(current,current->tree,measured));
  if(!covered) {
   ASSERT_EQ(n.floor_termination_.reviews().size(),1u);
   EXPECT_TRUE(n.floor_termination_.reviews().at(review_id).blocked);
  }else {
   EXPECT_TRUE(n.floor_termination_.reviews().empty());
  }
  EXPECT_EQ(n.floor_termination_.contains(cells.front()),covered && !open);
  EXPECT_EQ(current->floor->data[cells.front()],-1);
  const auto records=floorTerminationFiles({directory.path},"review-task",schema);
  ASSERT_EQ(records.size(),covered && !open?1u:0u);
  if(!records.empty()) {
   auto saved=readFloorTermination(records.front(),"review-task",schema,model);
   ASSERT_TRUE(saved);
   EXPECT_EQ(saved->cells,cells);
   EXPECT_TRUE(finalIngressSourceValid(*saved,{directory.path},"review-task",schema,model));
   if(restart) {
    for(int i=0;i<20;++i) {
     auto provisional=witness;provisional.cells={50+i*2};provisional.entrances={51+i*2};
     ASSERT_TRUE(writeFloorTermination(directory.path,provisional));
     ProvisionalIngress pending;
     pending.cells=provisional.cells;pending.entrances=provisional.entrances;
     pending.source_digest=original->version.source_digest;
     pending.source_generation=original->version.octomap_generation;
     pending.witness=terminationRecordName(provisional);
     ASSERT_GT(n.floor_termination_.provision(pending),0);
    }
    ASSERT_TRUE(n.floor_termination_.saveReviews(directory.path,model));
    n.floor_termination_=FloorTerminationMask{};
    n.restoreFloorTerminations(*current);
    ASSERT_FALSE(n.ingress_record_fault_);
    EXPECT_EQ(n.floor_termination_.reviews().size(),20u);
    EXPECT_EQ(n.floor_termination_.finalized().size(),1u);
    EXPECT_TRUE(n.floor_termination_.contains(cells.front()));
    EXPECT_EQ(n.floor_termination_.reviewOf(cells.front()),0);
   }
  }
 }
 static void pauseWithExistingProofs(FrontierExplorerNode & n) {
  const auto & floor=*n.paired_floor_map_->floor;
  n.floor_termination_.reset("pause-task",floorSchemaDigest(floor),floor.data.size());
  n.floor_termination_.accept({15*50+35});
  ProvisionalIngress review;
  review.cells={16*50+35};review.entrances={16*50+34};
  review.attempts=1;
  ASSERT_GT(n.floor_termination_.provision(std::move(review)),0);
  n.pauseFloorSession("test heartbeat loss");
 }
 static bool retainedProofs(const FrontierExplorerNode & n) {
  const auto id=n.floor_termination_.reviewOf(16*50+35);
  return n.floor_termination_.contains(15*50+35) && id>0 &&
    n.floor_termination_.reviews().at(id).attempts==1;
 }
 static void ordinaryPrefixLimit(FrontierExplorerNode & n) {
  const auto id=n.active_residual_.regions.begin()->first;
  n.floor_termination_.reset("ordinary",floorSchemaDigest(*n.paired_floor_map_->floor),1500);
  ProvisionalIngress other;other.cells={785};other.entrances={784};
  ASSERT_GT(n.floor_termination_.provision(other),0);
  ASSERT_TRUE(n.preferIngressReview(true));
  SpatialAttempt option;option.cell=777;option.pose={2.75,1.55,0,0};
  option.prefix=ResidualPose{1.,1.5,0,0};option.remaining_arc=20.;
  n.residual_region_=id;
  for(unsigned i=1;i<=ResidualCommitment::max_prefixes;++i) {
   option.remaining_arc-=.5;
   n.residual_option_=option;
   n.finishResidualAttempt(SpatialOutcome::Ready,"prefix_reached");
   if(i<ResidualCommitment::max_prefixes) {
    EXPECT_FALSE(n.preferIngressReview(true));
    auto region=n.active_residual_.regions.at(id);n.resumeResidualPrefix(region);
    ASSERT_TRUE(region.continuation);EXPECT_EQ(region.continuation->cell,777);
   }
  }
  EXPECT_FALSE(n.residual_commitment_);
  EXPECT_TRUE(n.preferIngressReview(true));
  EXPECT_TRUE(n.active_residual_.history.empty());
 }
 static void commitment(FrontierExplorerNode & n,bool obstacle) {
  struct Store {
   std::filesystem::path path=std::filesystem::temp_directory_path()/("review-chain-"+newSessionIdentity());
   ~Store(){std::error_code ec;std::filesystem::remove_all(path,ec);}
  } store;
  n.floor_termination_dir_=store.path;
  auto pair=std::make_shared<PairedFloorMap>(*n.paired_floor_map_);
  auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*pair->floor);
  f->data[228]=f->data[1228]=-1;pair->floor=f;pair->version.floor_digest=floorDigest(*f);
  n.paired_floor_map_=pair;n.surface_hint_map_=f;
  n.floor_termination_.reset("review-chain",floorSchemaDigest(*f),f->data.size());
  n.active_layout_.projection_complete=n.active_layout_.complete=true;
  n.active_residual_.regions.clear();
  for(int cell:{785,228,1228}) {
   ProvisionalIngress r;r.cells={cell};r.entrances={cell-1};r.witness="synthetic";
   int id=n.floor_termination_.provision(r);ASSERT_GT(id,0);
   auto & task=n.active_residual_.regions[id];
   task.region.id=id;task.region.cells=r.cells;task.frontier=r.entrances;
   task.region.state="provisional_inaccessible";
  }
  n.review_batches_[1]=5;n.review_yield_=true;n.ingress_review_requested_=true;
  SpatialAttempt view;view.cell=777;view.pose={2.75,1.55,0,0};view.ingress_review=1;
  view.prefix=ResidualPose{.55,1.55,0,0};view.remaining_arc=3.;view.visible_cells={784};
  view.retries=1;view.outcome=SpatialOutcome::Ready;
  n.residual_region_=1;n.residual_option_=view;
  n.finishResidualAttempt(SpatialOutcome::Ready,"prefix_reached");
  ASSERT_TRUE(n.residual_commitment_);
  // Another queued Frontier cannot drain while the commitment owns scheduling.
  n.core_->callbacks.frontier_goal_validation_pending=[] {return true;};
  auto stalled=view;stalled.remaining_arc=2.95;
  EXPECT_STREQ(n.residual_commitment_->reject(stalled),"arc_not_decreasing");
  geometry_msgs::msg::Pose body;body.position.x=.55;body.position.y=1.55;
  body.position.z=.21;body.orientation.w=1.;
  for(unsigned leg=2;leg<=4;++leg) {
   ASSERT_TRUE(n.preferIngressReview(true));
   pose(n,body.position.x,body.position.y);
   ASSERT_TRUE(n.serviceIngressReview(pair,pair->tree,body));
   ASSERT_EQ(n.ingress_review_worker_,1);
   ASSERT_TRUE(n.active_plan_future_.valid());
   auto result=n.active_plan_future_.get();n.ingress_review_worker_=0;
   ASSERT_TRUE(result.continuing);ASSERT_TRUE(result.selected);
   auto v=*result.selected;
   EXPECT_EQ(n.residual_commitment_->reject(v),nullptr);
   EXPECT_EQ(v.cell,view.cell);EXPECT_EQ(v.ingress_review,1);
   EXPECT_EQ(n.review_batches_[2]+n.review_batches_[3],0u);
   EXPECT_TRUE(n.floor_termination_.reviews().at(1).observed.empty());
   n.residual_option_=v;
   if(leg==2){ASSERT_TRUE(v.prefix);}
   if(obstacle) {
    auto blocked=std::make_shared<octomap::OcTree>(*pair->tree);
    const auto & stop=v.destination();
    blocked->setNodeValue(octomap::point3d(stop.x,stop.y,.35),3.f);
    blocked->updateInnerOccupancy();
    VisibilitySensor sensor;sensor.z=.2;
    const char * reason=recheckReviewRoute(*pair,*blocked,{.55,1.55,.21,0},{.55,1.55,0,0},
      v,result.selected_path,n.surface_goal_config_,sensor,{},0);
    ASSERT_NE(reason,nullptr);
    // Two replans then one same-region alternative. No speculative visit.
    n.residual_phase_=FrontierExplorerNode::ResidualPhase::CheckingPath;
    n.finishResidualAttempt(SpatialOutcome::StaleMap,"route_swept_volume_changed");
    ASSERT_TRUE(n.residual_commitment_);
    EXPECT_EQ(n.residual_commitment_->replans,1u);
    ASSERT_TRUE(n.retryResidualLeg(1,1,"continuation_timeout",2));
    ASSERT_TRUE(n.retryResidualLeg(1,1,"view_unavailable",3));
    ASSERT_TRUE(n.residual_commitment_->alternate);
    SpatialRegion retry=result.region;n.resumeResidualPrefix(retry);
    std::vector<uint8_t> blocked_cells(f->data.size(),1);
    auto none=planSpatialRegion(*pair,retry,{.55,1.55,.21,0},n.surface_goal_config_,sensor,
      {},0.,2.,4,1,1,{},0.,{},blocked_cells,blocked.get());
    EXPECT_FALSE(none.selected);
    EXPECT_FALSE(n.retryResidualLeg(1,1,"view_unavailable",4));
    n.releaseResidualCommitment("view_unavailable");
    EXPECT_FALSE(n.residual_commitment_);
    EXPECT_FALSE(n.preferIngressReview(true));
    EXPECT_FALSE(n.serviceIngressReview(pair,pair->tree,body));
    n.core_->callbacks.frontier_goal_validation_pending=[] {return false;};
    ASSERT_TRUE(n.serviceIngressReview(pair,pair->tree,body));
    ASSERT_TRUE(n.ingress_review_worker_==2 || n.ingress_review_worker_==3);
    ASSERT_TRUE(n.active_plan_future_.valid());n.active_plan_future_.get();
    EXPECT_TRUE(n.floor_termination_.reviews().at(1).observed.empty());
    return;
   }
   body.position.x=v.destination().x;body.position.y=v.destination().y;
   if(v.prefix) {
    n.finishResidualAttempt(SpatialOutcome::Ready,"prefix_reached");
    ASSERT_TRUE(n.residual_commitment_);EXPECT_EQ(n.residual_commitment_->reached,leg);
    continue;
   }
   ASSERT_GT(leg,2u);
   n.residual_option_->arrived=true;
   auto & review=n.floor_termination_.reviews().at(1);
   n.recordReviewCoverage(review,{784},n.now().nanoseconds());
   n.residual_option_->fresh_cloud=true;
   n.finishResidualAttempt(SpatialOutcome::ObservedNoGain,"paired_ingress_review_scan");
   EXPECT_TRUE(review.covered());EXPECT_EQ(review.observed.size(),1u);
   EXPECT_FALSE(n.residual_commitment_);EXPECT_FALSE(n.floor_termination_.contains(785));
   return;
  }
  FAIL()<<"continuation did not reach the original view";
 }
 static void disableTimersForFinalCheck(FrontierExplorerNode & n){n.floor_cleanup_mode_=false;}
};
class ActiveResidualNode:public ::testing::Test {
protected:
 using A=ActiveResidualNodeTestAccess;using Nav=A::Nav;using Compute=A::Compute;
 static void SetUpTestSuite(){int argc=0;rclcpp::init(argc,nullptr);}
 static void TearDownTestSuite(){rclcpp::shutdown();}
 void SetUp()override {
  n=std::make_shared<FrontierExplorerNode>(rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("floor_cleanup_enabled",true),rclcpp::Parameter("geometry_scoring_enabled",false)}));
  server=std::make_shared<rclcpp::Node>("active_residual_fake_nav2");A::setup(*n);
  compute=rclcpp_action::create_server<Compute>(server,"/compute_path_to_pose",
   [](auto,const auto &){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
   [](auto){return rclcpp_action::CancelResponse::ACCEPT;},[this](auto handle) {
    EXPECT_EQ(handle->get_goal()->planner_id,"Floor3D");
    auto result=std::make_shared<Compute::Result>();result->path.header.frame_id="map";
    geometry_msgs::msg::PoseStamped start;start.header=handle->get_goal()->goal.header;start.pose.position.x=x;start.pose.position.y=y;start.pose.orientation.w=1;
    result->path.poses={start,handle->get_goal()->goal};
    if(snap_returned_height)result->path.poses.back().pose.position.z=0.;
    if(plan_ok)handle->succeed(result);else handle->abort(result);
   });
  nav=rclcpp_action::create_server<Nav>(server,"/navigate_to_pose",
   [](auto,const auto &){return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
   [this](auto){++cancel_calls;return rclcpp_action::CancelResponse::ACCEPT;},[this](auto handle) {
    ++navigation_calls;
    if(hold_nav){held=handle;return;}
    if(move_actual){x=handle->get_goal()->pose.pose.position.x;y=handle->get_goal()->pose.pose.position.y;A::pose(*n,x,y);}
    auto result=std::make_shared<Nav::Result>();if(nav_ok)handle->succeed(result);else handle->abort(result);
   });
  executor.add_node(n);executor.add_node(server);wait([&]{return A::ready(*n);});
 }
 void TearDown()override{executor.remove_node(n);executor.remove_node(server);nav.reset();compute.reset();n.reset();server.reset();}
 void wait(std::function<bool()> condition) {
  auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(12);
  while(!condition() && std::chrono::steady_clock::now()<deadline){A::pose(*n,x,y);executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(5));}
  ASSERT_TRUE(condition());
 }
 void arrive(){A::begin(*n);wait([&]{return A::phase(*n)==3;});ASSERT_EQ(navigation_calls,1);}
 void baseline(){wait([&]{auto stamp=A::lidar(*n);if(stamp>0)A::map(*n,false,stamp);A::service(*n);return A::phase(*n)==4;});ASSERT_EQ(A::phase(*n),4);}
 std::shared_ptr<FrontierExplorerNode> n;std::shared_ptr<rclcpp::Node> server;
 rclcpp::executors::SingleThreadedExecutor executor;
 rclcpp_action::Server<Nav>::SharedPtr nav;rclcpp_action::Server<Compute>::SharedPtr compute;
 std::shared_ptr<rclcpp_action::ServerGoalHandle<Nav>> held;
 bool plan_ok=true,nav_ok=true,move_actual=true,hold_nav=false,snap_returned_height=false;int navigation_calls=0,cancel_calls=0;double x=.5,y=1.5;
};
TEST_F(ActiveResidualNode, ParkedExecutionVetoPreservesTwoEntrancesAndCertifiesOnce) {
 A::reviewEntrance(*n,false,true,true,false,true);
}
TEST(StationRetry, ParkedPrefixNeedsEveryHandoffGate) {
 EXPECT_TRUE(ResidualCommitment::handoffAllowed(.08,true,.35,true));
 EXPECT_FALSE(ResidualCommitment::handoffAllowed(.11,true,.35,true));
 EXPECT_FALSE(ResidualCommitment::handoffAllowed(.08,false,.35,true));
 EXPECT_FALSE(ResidualCommitment::handoffAllowed(.08,true,.15,true));
 EXPECT_FALSE(ResidualCommitment::handoffAllowed(.08,true,.35,false));
}
TEST(StationRetry, IndependentEmptyScansAndEvidenceChange) {
 EmptyReviewWindow fast,slow;
 EXPECT_FALSE(fast.observe(1,false));EXPECT_FALSE(fast.observe(1,false));
 EXPECT_FALSE(fast.observe(2,false));EXPECT_STREQ(fast.observe(3,false),"visibility_lost");
 for(int i=1;i<=8;i++)EXPECT_FALSE(slow.observe(i*1000000000LL,true));
 EXPECT_STREQ(slow.observe(11000000000LL,true),"empty_scan_limit");

}
TEST(StationRetry, DualStopRequiresMatchedHealthyIndependentSamples) {
 for(int missing=-1;missing<4;++missing){
   StationStopWindow w;
   auto tick=[&](double t,double x){return w.sample(t,x,0,0,0,missing!=0,missing!=1,missing!=2,missing!=3);};
   EXPECT_FALSE(tick(1.,0));EXPECT_FALSE(tick(1.4,0));EXPECT_FALSE(tick(1.8,.03));
   EXPECT_FALSE(tick(2.2,.03));EXPECT_FALSE(tick(2.2,.03));
   EXPECT_EQ(tick(2.5,.03),missing==-1);
 }
}
TEST(StationRetry, OcTreeFlipRequiresSustainedVisibleBeam) {
 auto tree=std::make_shared<octomap::OcTree>(.05);
 auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>();
 floor->info.width=14;floor->info.height=3;floor->info.resolution=.1;
 floor->info.origin.orientation.w=1.;floor->data.assign(42,0);
 PairedFloorMap pair;pair.floor=floor;pair.tree=tree;
 FloorIngressModel model{.21,.10,.15,.48,.12,.16};
 for(int x=0;x<25;++x)for(int y=2;y<5;++y)for(int z=0;z<12;++z)
   tree->setNodeValue(octomap::point3d(.025+.05*x,.025+.05*y,.025+.05*z),-2.f);
 auto wall=[&](bool occupied){
   for(int y=2;y<5;++y)for(int z=0;z<12;++z)
     tree->setNodeValue(octomap::point3d(.525,.025+.05*y,.025+.05*z),occupied?2.f:-2.f);
 };
 wall(true);
 ReviewMisses misses;auto & s=misses.views[1];
 s.origin={.125f,.15f,.315f};s.targets={24};s.evidence=s.digest(pair,model);
 auto excluded=[&](bool blocked){
   wall(blocked);++pair.version.octomap_generation;pair.source_stamp_ns+=500000000;
   std::set<int> cells;misses.refresh(pair,model,cells);return cells.count(1);
 };
 EXPECT_TRUE(excluded(false));EXPECT_TRUE(excluded(true));
 EXPECT_TRUE(excluded(false));EXPECT_TRUE(excluded(false));EXPECT_FALSE(excluded(false));
}
TEST(StationRetry, TransientClearMustNotEraseBlockedSight) {
 ReviewMisses::Sight s;
 EXPECT_FALSE(s.update(1,1000000000,true,true));
 EXPECT_FALSE(s.update(1,2000000000,true,true));
 EXPECT_FALSE(s.update(2,2100000000,false,false));
 EXPECT_EQ(s.streak,0u);
 EXPECT_FALSE(s.update(3,3000000000,true,false));
 EXPECT_FALSE(s.update(4,3400000000,true,true));
 EXPECT_FALSE(s.update(5,3900000000,true,true));
 EXPECT_TRUE(s.update(6,4400000000,true,true));
}
TEST(StationRetry, NoAdmissionOnUnsafeStopOrExhaustion) {
 ResidualCommitment c;
 EXPECT_FALSE(c.vetoExecution(17,false));
 EXPECT_TRUE(c.station_vetoes.empty());
 EXPECT_TRUE(c.vetoExecution(17,true));
 EXPECT_TRUE(c.vetoExecution(18,true));
 EXPECT_FALSE(c.vetoExecution(19,true));
}
TEST_F(ActiveResidualNode, RestartRestoresTwentyReviewsAndExcludesFinal) {
 A::reviewEntrance(*n,false,true,true,false,false,true);
}
TEST_F(ActiveResidualNode, PartialReviewReselectsAfterVetoAndCertifiesOnce) {
 A::reviewEntrance(*n,false,true,true,true);
}
TEST_F(ActiveResidualNode, AllSupplementaryStationsVetoedReleaseWithinBudget) {
 A::allVetoed(*n);
}
TEST_F(ActiveResidualNode, DelayedExactTfAndFourVisitsProduceOnePhysicalRecord) {
 A::reviewEntrance(*n,false,true,true);
}
TEST_F(ActiveResidualNode, EndReviewFinalizesOnlyWithCurrentCoverageAndPhysicalClosure) {
 A::reviewEntrance(*n,false,true);
}
TEST_F(ActiveResidualNode, EndReviewReopensRemovedBarrierForRouteSearch) {
 A::reviewEntrance(*n,true,true);
}
TEST_F(ActiveResidualNode, ExhaustedUnobservedReviewRemainsBlockedWithoutCertificate) {
 A::reviewEntrance(*n,false,false);
}
TEST_F(ActiveResidualNode, OrdinaryPrefixPreemptsReviewUntilLimitWithoutCoverage) {
 A::ordinaryPrefixLimit(*n);
}
TEST_F(ActiveResidualNode, CommitmentKeepsReviewAheadOfUnstartedAndOrdinaryTasks) {
 A::commitment(*n,false);
}
TEST_F(ActiveResidualNode, CommitmentReleasesAfterBoundedObstructionAndRotates) {
 A::commitment(*n,true);
}
TEST_F(ActiveResidualNode, ReviewDispatchRechecksCurrentRouteAfterPeripheralFlip) {
 A::reviewRecheck(*n,false);wait([&]{return navigation_calls==1;});
}
TEST_F(ActiveResidualNode, ReviewRecheckRejectsNewObstacleInSweep) {
 A::reviewRecheck(*n,true);EXPECT_EQ(navigation_calls,0);
}
TEST_F(ActiveResidualNode, RealNav2PlanThenNavigationArrivalAndVoxelGain) {
 arrive();baseline();A::pose(*n,x,y);const auto stamp=A::lidar(*n);ASSERT_GT(stamp,0);A::map(*n,true,stamp);A::service(*n);
 ASSERT_EQ(A::phase(*n),0);auto observed=A::observed(*n);EXPECT_TRUE(observed.nav_checked);EXPECT_TRUE(observed.fresh_cloud);
 EXPECT_EQ(observed.outcome,SpatialOutcome::ObservedGain);EXPECT_GT(observed.free_voxels,0u);A::disableTimersForFinalCheck(*n);
}
TEST_F(ActiveResidualNode, EntranceAlreadyKnownOnMatchedArrivalMapRechecksWithoutClaimingGain) {
 arrive();
 wait([&]{
  const auto stamp=A::lidar(*n);
  if(stamp>0)A::updatePlannedEntrance(*n,stamp);
  A::service(*n);
  return A::phase(*n)==0;
 });
 const auto observed=A::lastVisit(*n);
 EXPECT_EQ(observed.outcome,SpatialOutcome::EntranceUpdated);
 EXPECT_TRUE(observed.fresh_cloud);
 EXPECT_EQ(observed.free_voxels,0u);
 EXPECT_EQ(observed.occupied_voxels,0u);
 A::disableTimersForFinalCheck(*n);
}
TEST_F(ActiveResidualNode, UpdatedEntranceAllowsAnotherRegionAfterOrdinaryFallback)
{
 arrive();
 wait([&]{
  const auto stamp=A::lidar(*n);
  if(stamp>0)A::updatePlannedEntrance(*n,stamp);
  A::service(*n);
  return A::phase(*n)==0;
 });
 ASSERT_EQ(A::lastVisit(*n).outcome,SpatialOutcome::EntranceUpdated);
 EXPECT_FALSE(A::entranceRequested(*n));
 A::addPendingEntrance(*n);
 EXPECT_EQ(A::emptyFrontier(*n),0);
 ASSERT_TRUE(A::entranceRequested(*n));
 wait([&]{A::service(*n);return A::workerValid(*n);});
 EXPECT_EQ(navigation_calls,1);
}
TEST_F(ActiveResidualNode, Nav2FailureCannotBecomeNoRouteCompletion) {
 plan_ok=false;A::begin(*n);wait([&]{return A::phase(*n)==0;});EXPECT_EQ(navigation_calls,0);EXPECT_EQ(A::outcome(*n),SpatialOutcome::NavigationFailed);
}
TEST_F(ActiveResidualNode, ActionSuccessWithoutMeasuredMovementCannotObserve) {
 move_actual=false;A::begin(*n);wait([&]{return A::phase(*n)==0;});EXPECT_EQ(A::outcome(*n),SpatialOutcome::LocalizationInvalid);
}
TEST_F(ActiveResidualNode, NoFreshLidarKeepsObservationPending) {
 arrive();baseline();A::map(*n,true);A::service(*n);EXPECT_EQ(A::phase(*n),4);EXPECT_FALSE(A::observed(*n).fresh_cloud);
}
TEST_F(ActiveResidualNode, MapOlderThanPostArrivalCloudDoesNotCountGain) {
 arrive();baseline();A::pose(*n,x,y);auto stamp=A::lidar(*n);ASSERT_GT(stamp,0);A::map(*n,true,stamp-10000000);A::service(*n);EXPECT_EQ(A::phase(*n),4);
}
TEST_F(ActiveResidualNode, NoGainDoesNotFinishBeforeExistingObservationWindow) {
 arrive();baseline();const auto stamp=A::lidar(*n);if(stamp>0)A::map(*n,false,stamp);A::service(*n);EXPECT_EQ(A::phase(*n),4);
}
TEST_F(ActiveResidualNode, RealNoGainWindowContinuesToAnotherSpatialNavigationGoal) {
 arrive();baseline();const double first_x=x,first_y=y;
 auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(12);
 while(navigation_calls<2 && std::chrono::steady_clock::now()<deadline) {
  A::pose(*n,x,y);const auto stamp=A::lidar(*n);if(stamp>0)A::map(*n,false,stamp);A::service(*n);executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(30));
 }
 EXPECT_GE(A::noGainCount(*n),1u);EXPECT_GE(navigation_calls,2);EXPECT_GT(std::hypot(x-first_x,y-first_y),.35);
 A::disableTimersForFinalCheck(*n);
}
TEST_F(ActiveResidualNode, StopPreventsLatePlanFromLaunchingNavigation) {
 A::begin(*n);A::stop(*n);auto until=std::chrono::steady_clock::now()+std::chrono::milliseconds(150);
 while(std::chrono::steady_clock::now()<until){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(5));}
 EXPECT_EQ(navigation_calls,0);EXPECT_EQ(A::phase(*n),0);
}
TEST_F(ActiveResidualNode, BackgroundSearchDoesNotOwnMotionButCheckingPathDoes) {
 A::finishedWorker(*n);
 ASSERT_TRUE(A::workerValid(*n));
 EXPECT_FALSE(A::ownsMotion(*n));
 A::begin(*n);
 EXPECT_TRUE(A::ownsMotion(*n));
 A::stop(*n);
}
TEST_F(ActiveResidualNode, EmptyFrontierRequestsActiveObservationBeforeRandomRecovery) {
 EXPECT_EQ(A::emptyFrontier(*n),0);EXPECT_TRUE(A::cleanup(*n));
}
TEST_F(ActiveResidualNode, ResolvedUnknownsUseUnifiedStableCompletionPublisher) {
 std::vector<std::string> formal;
 std::vector<msg::FloorCompletion> typed;
 const auto qos=rclcpp::QoS(1).reliable().transient_local();
 auto sub=server->create_subscription<std_msgs::msg::String>("/explore/floor_completion_legacy",qos,
  [&](std_msgs::msg::String::ConstSharedPtr msg){formal.push_back(msg->data);});
 auto v5=server->create_subscription<msg::FloorCompletion>("/explore/floor_completion",qos,
  [&](msg::FloorCompletion::ConstSharedPtr msg){typed.push_back(*msg);});
 A::completeFloor(*n);const auto session=A::enableManagedCompletion(*n);
 auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(13);
 while((formal.empty() || typed.size()<2) && std::chrono::steady_clock::now()<deadline) {
  A::pose(*n,x,y);A::map(*n);A::service(*n);executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(50));
 }
 ASSERT_FALSE(formal.empty());auto parsed=parseVerifiedFloorCompletion(formal.back());ASSERT_TRUE(parsed);EXPECT_EQ(parsed->status,CompletionStatus::VERIFIED_COMPLETE);
 EXPECT_TRUE(completionMapEvidence(formal.back()));
 ASSERT_GE(typed.size(),2u);
 EXPECT_TRUE(completionIdentity(typed.back(),session,n->now().nanoseconds()));
 EXPECT_TRUE(verifyFloorCompletion(typed.back()));
 EXPECT_TRUE(completionMapEvidence(typed.back()));
 EXPECT_EQ(typed.front().report_id,typed.back().report_id);
 EXPECT_EQ(typed.front().sequence,typed.back().sequence);
 EXPECT_EQ(typed.front().dependencies,typed.back().dependencies);
 EXPECT_EQ(typed.front().start_x,typed.back().start_x);
 EXPECT_EQ(typed.front().start_y,typed.back().start_y);
 A::stop(*n);
 wait([&]{return typed.back().revoked;});
 EXPECT_EQ(typed.front().report_id,typed.back().report_id);
}
TEST_F(ActiveResidualNode, ChangedFloorSchemaDuringObservationRejectsOldWindow) {
 arrive();baseline();A::changeObservationSchema(*n,false);A::service(*n);EXPECT_EQ(A::phase(*n),0);EXPECT_EQ(A::observed(*n).outcome,SpatialOutcome::StaleMap);
}
TEST_F(ActiveResidualNode, ChangedOctomapResolutionCannotBecomeFalseNoGain) {
 arrive();baseline();A::changeObservationSchema(*n,true);A::service(*n);EXPECT_EQ(A::phase(*n),0);EXPECT_EQ(A::observed(*n).outcome,SpatialOutcome::StaleMap);
}
TEST_F(ActiveResidualNode, StopDrainsCompletedAsyncWorkWithoutRestart) {
 A::finishedWorker(*n);A::stop(*n);wait([&]{return !A::workerValid(*n);});EXPECT_EQ(A::phase(*n),0);
}
TEST_F(ActiveResidualNode, StaleMapCannotPreventObservationTimeoutFromReleasingOwnership) {
 arrive();baseline();A::staleMap(*n,true);A::service(*n);EXPECT_EQ(A::phase(*n),0);EXPECT_EQ(A::observed(*n).outcome,SpatialOutcome::Timeout);
}
TEST_F(ActiveResidualNode, StaleMapStillDrainsCompletedWorkerBuffers) {
 A::finishedWorker(*n);A::staleMap(*n,false);std::this_thread::sleep_for(std::chrono::milliseconds(10));A::service(*n);EXPECT_FALSE(A::workerValid(*n));
}
TEST_F(ActiveResidualNode, MalformedCloudCannotSupplyFreshObservationEvidence) {EXPECT_LT(A::lidar(*n,true),0);}
} // namespace frontier_exploration_ros2

namespace frontier_exploration_ros2 {
TEST_F(ActiveResidualNode, TimeoutRequestsCancelAndHoldsUntilTerminal) {
 hold_nav=true;A::begin(*n);wait([&]{return bool(held);});const auto old=A::dispatch(*n);
 A::expireNavigation(*n);A::service(*n);
 wait([&]{return held->is_canceling();});
 EXPECT_TRUE(A::cancelPending(*n));EXPECT_EQ(A::phase(*n),2);
 A::service(*n);EXPECT_EQ(navigation_calls,1);
 held->canceled(std::make_shared<Nav::Result>());wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(A::outcome(*n),SpatialOutcome::Timeout);
 A::lateResult(*n,old);EXPECT_EQ(A::phase(*n),0);
}
TEST_F(ActiveResidualNode, LateSuccessAfterTimeoutCannotBeginObservation) {
 hold_nav=true;A::begin(*n);wait([&]{return bool(held);});
 A::expireNavigation(*n);A::service(*n);
 // Simulate success racing ahead of the cancel request on the action server.
 held->succeed(std::make_shared<Nav::Result>());wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(A::outcome(*n),SpatialOutcome::Timeout);
}
TEST_F(ActiveResidualNode, FloorChangeCancelsNavigationAndWaitsForTerminal) {
 hold_nav=true;A::begin(*n);wait([&]{return bool(held);});
 A::changeObservationSchema(*n,false);A::service(*n);
 wait([&]{return held->is_canceling();});EXPECT_EQ(A::phase(*n),2);
 held->canceled(std::make_shared<Nav::Result>());wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(A::outcome(*n),SpatialOutcome::StaleMap);
}
TEST_F(ActiveResidualNode, StopCancelsExecutingResidualNavigation) {
 hold_nav=true;A::begin(*n);wait([&]{return bool(held);});A::stop(*n);
 wait([&]{return held->is_canceling();});EXPECT_TRUE(A::cancelPending(*n));
 held->canceled(std::make_shared<Nav::Result>());wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(navigation_calls,1);
}
TEST_F(ActiveResidualNode, SessionPauseCancelsOneNavigationAndRetainsTerminalAndProvisionalCells) {
 hold_nav=true;A::begin(*n);wait([&]{return bool(held);});
 const int old=A::dispatch(*n);
 A::pauseWithExistingProofs(*n);
 wait([&]{return held->is_canceling();});
 ASSERT_TRUE(A::retainedProofs(*n));
 EXPECT_EQ(navigation_calls,1);
 held->canceled(std::make_shared<Nav::Result>());
 wait([&]{return A::phase(*n)==0;});
 A::lateResult(*n,old);
 EXPECT_EQ(A::phase(*n),0);
 EXPECT_EQ(navigation_calls,1);
 EXPECT_TRUE(A::retainedProofs(*n));
}
TEST_F(ActiveResidualNode, DuplicateOctomapStampCannotCreditNewGain) {
 arrive();baseline();
 A::pose(*n,x,y);const auto stamp=A::lidar(*n);ASSERT_GT(stamp,0);
 A::map(*n,false,stamp);A::service(*n);EXPECT_EQ(A::fused(*n),stamp);
 A::map(*n,true,stamp);A::service(*n);EXPECT_EQ(A::phase(*n),4);
 EXPECT_EQ(A::fused(*n),stamp);
}
TEST_F(ActiveResidualNode, NewerUnmatchedOctomapCannotCreditGain) {
 arrive();baseline();A::pose(*n,x,y);const auto stamp=A::lidar(*n);ASSERT_GT(stamp,0);
 A::map(*n,true,stamp+1);A::service(*n);EXPECT_EQ(A::phase(*n),4);
 EXPECT_NE(A::fused(*n),stamp+1);
}
}

namespace frontier_exploration_ros2 {
TEST_F(ActiveResidualNode, ObstacleAddedDuringNav2PlanningRejectsOldCandidate) {
 A::begin(*n);A::occupyLiveRoute(*n);
 wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(navigation_calls,0);EXPECT_EQ(A::outcome(*n),SpatialOutcome::StaleMap);
}
TEST_F(ActiveResidualNode, PreArrivalSourceCannotEstablishBaseline) {
 arrive();A::replayBeforeArrival(*n);A::service(*n);EXPECT_EQ(A::phase(*n),3);
}
}

namespace frontier_exploration_ros2 {
TEST_F(ActiveResidualNode, AboveObservationVolumeDoesNotDiscardFloor3dResult) {
 A::begin(*n);A::occupyUpperFloor(*n);
 wait([&]{return A::phase(*n)==3;});
 EXPECT_EQ(navigation_calls,1);
}
TEST_F(ActiveResidualNode, ReturnedPathWaitsForSourcePairBeforeSendingNavigation) {
 A::begin(*n);A::unpairHint(*n);
 wait([&]{return A::pathAwaitingDispatch(*n);});
 EXPECT_EQ(navigation_calls,0);
 A::map(*n);A::service(*n);
 wait([&]{return A::phase(*n)==3;});
 EXPECT_EQ(navigation_calls,1);
}
}

namespace frontier_exploration_ros2 {
TEST_F(ActiveResidualNode, RevalidationUsesTheSupportedPlannerTerminal) {
 snap_returned_height=true;
 A::begin(*n,.027);
 A::changeOffRouteVoxel(*n);
 wait([&]{return A::phase(*n)==3;});
 EXPECT_EQ(navigation_calls,1);
}
}


namespace frontier_exploration_ros2 {
TEST_F(ActiveResidualNode, NominalTransitDispatchesNavigateToPose)
{
 A::beginTransit(*n,y,true,false);
 wait([&]{return A::phase(*n)==3;});
 EXPECT_EQ(navigation_calls,1);
}
TEST_F(ActiveResidualNode, NarrowTransitDispatchesNavigateToPoseWithSafeTerminal)
{
 y=1.47;
 A::beginTransit(*n,y,true,true);
 wait([&]{return A::phase(*n)==3;});
 EXPECT_EQ(navigation_calls,1);
}
TEST_F(ActiveResidualNode, SubCentimeterTransitDoesNotDispatch)
{
 y=1.485;
 A::beginTransit(*n,y,true,true);
 wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(navigation_calls,0);
 EXPECT_EQ(A::outcome(*n),SpatialOutcome::StaleMap);
}
TEST_F(ActiveResidualNode, DisabledNarrowTransitDoesNotDispatch)
{
 y=1.47;
 A::beginTransit(*n,y,false,true);
 wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(navigation_calls,0);
 EXPECT_EQ(A::outcome(*n),SpatialOutcome::StaleMap);
}
TEST_F(ActiveResidualNode, NarrowTransitCannotOverrideNewObstacleInLiveMap)
{
 y=1.47;
 A::beginTransit(*n,y,true,true,true);
 wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(navigation_calls,0);
 EXPECT_EQ(A::outcome(*n),SpatialOutcome::StaleMap);
}
}


namespace frontier_exploration_ros2 {
TEST_F(ActiveResidualNode, ProjectedBarrierDoesNotDiscardVerifiedSpatialRoute)
{
 A::beginProjectedTransit(*n,false);
 wait([&]{return A::phase(*n)==3;});
 EXPECT_EQ(navigation_calls,1);
}
TEST_F(ActiveResidualNode, ProjectedBarrierRequiresStaticCostmapProvenance)
{
 A::beginProjectedTransit(*n,false,false);
 wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(navigation_calls,0);
 EXPECT_EQ(A::outcome(*n),SpatialOutcome::StaleMap);
 EXPECT_EQ(A::lastVisit(*n).terminal_reason,"projection_costmap_provenance_unknown");
}
TEST_F(ActiveResidualNode, ProjectedBarrierCannotMaskUnattributedLocalObstacle)
{
 A::beginProjectedTransit(*n,true);
 wait([&]{return A::phase(*n)==0;});
 EXPECT_EQ(navigation_calls,0);
 EXPECT_EQ(A::lastVisit(*n).terminal_reason,"dynamic_costmap_conflict");
}
}

TEST(StationRetry, ParkingSamplesIndependentlyOfSlowMapTicks) {
 using frontier_exploration_ros2::StationStopWindow;
 StationStopWindow slow, parked, drifting;
 const double dt=std::chrono::duration<double>(StationStopWindow::poll_period).count()*.45;
 bool ready=false;
 for(double stamp=.1;stamp<3.;stamp+=.9)
   EXPECT_FALSE(slow.sample(stamp,0,0,0,0,true,true,true,true));
 for(double stamp=.1;stamp<3.;stamp+=dt){
   const bool ok=parked.sample(stamp,0,0,0,0,true,true,true,true);
   if(stamp<.7)EXPECT_FALSE(ok);
   ready|=ok;
   EXPECT_FALSE(drifting.sample(stamp,.04*stamp,0,0,0,true,true,true,true));
 }
 EXPECT_TRUE(ready);
}
