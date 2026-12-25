#include "frontier_exploration_ros2/active_residual.hpp"
#include "frontier_exploration_ros2/exploration_boundary.hpp"
#include "frontier_exploration_ros2/mapped_observation.hpp"
#include "frontier_exploration_ros2/symmetric_relocation.hpp"
namespace frontier_exploration_ros2 {
using namespace go2_surface_3d_planner;
namespace {
using Clock=std::chrono::steady_clock;
void budgetCheck(Clock::time_point deadline){if(Clock::now()>=deadline)throw SurfaceSearchTimeout();}
uint64_t voxelIdentity(const octomap::OcTreeKey & key) {
 return (uint64_t(key[0])<<32)|(uint64_t(key[1])<<16)|uint64_t(key[2]);
}
}
void ReviewMisses::refresh(const PairedFloorMap & pair,const FloorIngressModel & body,
 std::set<int> & excluded,const rclcpp::Logger * logger){
 const OccupancyGrid2d grid(pair.floor);
 SurfaceSearchConfig cfg;cfg.body_bottom=body.bottom;cfg.body_height=body.height;
 for(auto it=views.begin();it!=views.end();){
   auto & s=it->second;
   const auto gen=pair.version.octomap_generation;
   if(gen>s.generation && pair.source_stamp_ns>s.stamp){
     const auto current=s.digest(pair,body);
     const bool changed=current && current!=s.evidence;
     bool clear=false;
     if(changed){
       const ResidualPose pose{s.origin.x(),s.origin.y(),s.origin.z(),0.};
       for(int cell:s.targets)if(ingressReviewRay(*pair.tree,pose,grid,cell,s.sensor,cfg)){
         clear=true;break;
       }
     }
     if(logger && current!=s.previous){
       Sight::Samples now;s.digest(pair,body,&now);
       for(auto & [key,value]:s.baseline){
         auto found=now.find(key);
         if(found!=now.end() && found->second!=value){
           RCLCPP_INFO(*logger,"MissChange cell=%d gen=%lu key=(%d,%d,%d) old=%d new=%d clear=%d",
             it->first,gen,key[0],key[1],key[2],value,found->second,int(clear));break;
         }
       }
       s.baseline=std::move(now);
       RCLCPP_INFO(*logger,"MissDigest cell=%d gen=%lu baseline=%lu previous=%lu current=%lu clear=%d",
         it->first,gen,s.evidence,s.previous,current,int(clear));
     }
     s.previous=current;
     if(s.update(gen,pair.source_stamp_ns,changed,clear)){
       if(logger)RCLCPP_INFO(*logger,"MissRelease cell=%d gen=%lu streak=%u",it->first,gen,s.streak);
       it=views.erase(it);continue;
     }
   }
   excluded.insert(it->first);++it;
 }
}
octomap::point3d residualSensorOrigin(const ResidualPose & view,const VisibilitySensor & sensor)
{
 const double cy=std::cos(view.yaw),sy=std::sin(view.yaw);
 return {float(view.x+cy*sensor.x-sy*sensor.y),float(view.y+sy*sensor.x+cy*sensor.y),float(view.z+sensor.z)};
}
namespace {
// A direct-mapped read cache scoped to a single immutable planning tree.
// A collision only evicts a key. Unknown leaves are cached as unknown.
struct RayLeaves {
 struct Entry {uint64_t tag{};const octomap::OcTreeNode * node{};};
 std::vector<Entry> entries;
 const octomap::OcTreeNode * lookup(const octomap::OcTree & tree,const octomap::OcTreeKey & key) {
   if(entries.empty())entries.resize(65536);
   const uint64_t tag=1+voxelIdentity(key);
   auto & hit=entries[(tag*11400714819323198485ULL)>>48];
   if(hit.tag!=tag)hit={tag,tree.search(key)};
   return hit.node;
 }
};
ObservationRay traceRay(const octomap::OcTree & tree,const ResidualPose & view,
 const octomap::point3d & target,const VisibilitySensor & sensor,RayLeaves * cache)
{
 const double cy=std::cos(view.yaw),sy=std::sin(view.yaw);
 const auto origin=residualSensorOrigin(view,sensor);
 const auto direction=target-origin;
 if(direction.norm()<.1 || direction.norm()>4.)return {RayOpportunity::OutsideFov,{}};
 const double bx=cy*direction.x()+sy*direction.y(),by=-sy*direction.x()+cy*direction.y(),bz=direction.z();
 const double ux=-sensor.qx,uy=-sensor.qy,uz=-sensor.qz;
 const double cx=uy*bz-uz*by,cyp=uz*bx-ux*bz,cz=ux*by-uy*bx;
 const double lx=bx+2*(sensor.qw*cx+uy*cz-uz*cyp),ly=by+2*(sensor.qw*cyp+uz*cx-ux*cz);
 const double lz=bz+2*(sensor.qw*cz+ux*cyp-uy*cx);
 const double pitch=std::atan2(lz,std::hypot(lx,ly));
 if(pitch<sensor.min_pitch || pitch>sensor.max_pitch)return {RayOpportunity::OutsideFov,{}};
 // computeRayKeys resets its buffer. Avoid allocating it for every height/yaw.
 thread_local octomap::KeyRay ray;
 octomap::OcTreeKey end;
 if(!tree.coordToKeyChecked(target,end) || !tree.computeRayKeys(origin,target,ray))return {};
 for(const auto & key:ray) {
  const auto * node=cache?cache->lookup(tree,key):tree.search(key);
  if(!node)return {RayOpportunity::UnknownPrefix,key};
  if(tree.isNodeOccupied(node))return {RayOpportunity::Blocked,{},key};
 }
 const auto * node=tree.search(end);
 if(!node)return {RayOpportunity::Direct,end};
 if(tree.isNodeOccupied(node))return {RayOpportunity::Blocked,{},end};
 return {RayOpportunity::Unresolved,{}};
}
bool visibleEntrance(const octomap::OcTree & tree,const ResidualPose & view,const OccupancyGrid2d & grid,
 int cell,const VisibilitySensor & sensor,const SurfaceSearchConfig & body,
 std::optional<octomap::point3d> * blocker,RayLeaves * cache)
{
 const int width=grid.getSizeX();
 const auto [x,y]=grid.mapToWorld(cell%width,cell/width);
 const double floor=grid.map().info.origin.position.z;
 for(double fraction:{0.,.5,1.}) {
  const double z=floor+body.body_bottom+fraction*(body.body_height-body.body_bottom);
  const auto ray=traceRay(tree,view,{float(x),float(y),float(z)},sensor,cache);
  if(ray.opportunity==RayOpportunity::Unresolved)return true;
  const auto key=ray.first_occupied?ray.first_occupied:ray.first_unknown;
  if(!key)continue;
  const auto point=tree.keyToCoord(*key);
  if(blocker && !*blocker && ray.first_occupied)*blocker=point;
  if(point.z()<floor+body.body_bottom || point.z()>floor+body.body_height)continue;
  int mx,my;
  if(grid.worldToMapNoThrow(point.x(),point.y(),mx,my) && my*width+mx==cell)return true;
 }
 return false;
}
}
ObservationRay traceObservationRay(const octomap::OcTree & tree,const ResidualPose & view,
 const octomap::point3d & target,const VisibilitySensor & sensor)
{
 return traceRay(tree,view,target,sensor,nullptr);
}
bool ingressReviewRay(const octomap::OcTree & tree,const ResidualPose & view,const OccupancyGrid2d & grid,
 int cell,const VisibilitySensor & sensor,const SurfaceSearchConfig & body,
 std::optional<octomap::point3d> * blocker)
{
 return visibleEntrance(tree,view,grid,cell,sensor,body,blocker,nullptr);
}
bool hasObservationRay(const octomap::OcTree & tree,const ResidualPose & pose,std::pair<double,double> position,
 double floor,const VisibilitySensor & sensor)
{
 for(double h:{-.10,-.025,.02,.10,.20,.40,.60,.80}) {
  const auto ray=traceObservationRay(tree,pose,{float(position.first),float(position.second),float(floor+h)},sensor);
  if(!ray.first_unknown)continue;
  const auto point=tree.keyToCoord(*ray.first_unknown);
  if(ray.opportunity==RayOpportunity::Direct ||
     std::hypot(point.x()-position.first,point.y()-position.second)<=tree.getResolution())return true;
 }
 return false;
}
namespace {
bool validateBodyFootprint(const OccupancyGrid2d & grid,const ResidualPose & pose,
 const SurfaceSearchConfig & config,const ExplorationBoundaryPolygon & boundary, bool require_free) {
 const auto & info=grid.map().info;const double res=info.resolution,r=config.collision_radius+config.clearance_margin;
 for(double sign:{-1.,1.}) {
  const double cx=pose.x+sign*config.cylinder_offset*std::cos(pose.yaw),cy=pose.y+sign*config.cylinder_offset*std::sin(pose.yaw);
  const int low_x=std::floor((cx-r-info.origin.position.x)/res),high_x=std::floor((cx+r-info.origin.position.x)/res);
  const int low_y=std::floor((cy-r-info.origin.position.y)/res),high_y=std::floor((cy+r-info.origin.position.y)/res);
  if(low_x<0 || low_y<0 || high_x>=grid.getSizeX() || high_y>=grid.getSizeY())return false;
  for(int y=low_y;y<=high_y;++y)for(int x=low_x;x<=high_x;++x) {
   auto p=grid.mapToWorld(x,y);double dx=std::max(0.,std::abs(cx-p.first)-res*.5),dy=std::max(0.,std::abs(cy-p.second)-res*.5);
   if(std::hypot(dx,dy)>r)continue;
   if((require_free && grid.getCost(x,y)!=0) || !is_inside_exploration_boundary(p,boundary,0.))return false;
  }
 }return true;
}
}  // namespace

bool knownFreeBodyFootprint(const OccupancyGrid2d & grid,const ResidualPose & pose,
 const SurfaceSearchConfig & config,const ExplorationBoundaryPolygon & boundary) {
 return validateBodyFootprint(grid,pose,config,boundary,true);
}
bool bodyFootprintInsideFloor(const OccupancyGrid2d & grid,const ResidualPose & pose,
 const SurfaceSearchConfig & config,const ExplorationBoundaryPolygon & boundary) {
 return validateBodyFootprint(grid,pose,config,boundary,false);
}

UnknownVoxelWindow captureUnknownVoxels(const PairedFloorMap & pair,const ResidualRegion & region,
 double below,double above,Clock::time_point deadline,size_t limit) {
 UnknownVoxelWindow w;w.resolution=pair.tree->getResolution();std::set<std::tuple<unsigned,unsigned,unsigned>> seen;
 OccupancyGrid2d grid(*pair.floor);const double half=grid.map().info.resolution*.5,floor=pair.floor->info.origin.position.z;
 for(int cell:region.cells) {
  auto xy=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
  octomap::OcTreeKey lo,hi;
  if(!pair.tree->coordToKeyChecked(xy.first-half+1e-8,xy.second-half+1e-8,floor-below+1e-8,lo) ||
     !pair.tree->coordToKeyChecked(xy.first+half-1e-8,xy.second+half-1e-8,floor+above-1e-8,hi)){w.complete=false;continue;}
  for(unsigned x=lo[0];x<=hi[0];++x)for(unsigned y=lo[1];y<=hi[1];++y)for(unsigned z=lo[2];z<=hi[2];++z) {
   if(Clock::now()>=deadline || w.keys.size()>=limit){w.complete=false;return w;}
   octomap::OcTreeKey key(x,y,z);
   if(!pair.tree->search(key) && seen.insert({key[0],key[1],key[2]}).second)w.keys.push_back(key);
  }
 }return w;
}
VoxelGain measureVoxelGain(const UnknownVoxelWindow & before,const octomap::OcTree & after) {
 VoxelGain gain;if(std::abs(before.resolution-after.getResolution())>1e-9)return gain;
 std::set<std::pair<unsigned,unsigned>> free,occupied,all;
 for(const auto & key:before.keys)if(auto n=after.search(key)) {
  auto xy=std::make_pair(unsigned(key[0]),unsigned(key[1]));all.insert(xy);
  if(gain.changed_voxels.size()<513)gain.changed_voxels.push_back(voxelIdentity(key));
  mapHashMix(gain.changed_digest,voxelIdentity(key));mapHashMix(gain.changed_digest,after.isNodeOccupied(n));
  if(after.isNodeOccupied(n)){++gain.occupied_voxels;occupied.insert(xy);}else{++gain.free_voxels;free.insert(xy);}
 }
 double area=before.resolution*before.resolution;gain.free_area=free.size()*area;gain.occupied_area=occupied.size()*area;
 gain.union_area=all.size()*area;gain.volume=(gain.free_voxels+gain.occupied_voxels)*area*before.resolution;return gain;
}
bool observedClosedFence(const PairedFloorMap & pair,const ResidualRegion & region,
 const SurfaceSearchConfig & config,const VisibilitySensor & sensor,Clock::time_point deadline,
 std::optional<octomap::point3d> sensor_origin) {
 return observedClosedVolume(pair,region.cells,config.support_probe_depth,
   config.body_height,sensor.z,config.max_step_height,deadline,sensor_origin);
}

uint64_t observationGeometryDigest(const PairedFloorMap & pair,const SpatialAttempt & visit,
 double below,double above) {
 if(visit.visible_cells.empty())return 0;
 OccupancyGrid2d grid(pair.floor);
 const double floor=pair.floor->info.origin.position.z;
 MapDependency box{0,visit.pose.x,visit.pose.y,visit.pose.x,visit.pose.y,0,0};
 for(int cell:visit.visible_cells) {
  if(cell<0 || size_t(cell)>=pair.floor->data.size())return 0;
  auto [x,y]=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
  box.min_x=std::min(box.min_x,x);box.max_x=std::max(box.max_x,x);
  box.min_y=std::min(box.min_y,y);box.max_y=std::max(box.max_y,y);
 }
 const double pad=pair.floor->info.resolution+pair.tree->getResolution();
 box.min_x-=pad;box.max_x+=pad;box.min_y-=pad;box.max_y+=pad;
 return observedVolumeDigest(*pair.tree,box,floor-below,floor+above);
}
bool observationCoversCandidate(const PairedFloorMap & pair,const SpatialAttempt & visit,
 const SpatialAttempt & candidate,double below,double above) {
 return visit.arrived && visit.fresh_cloud && visit.observed_geometry &&
   (visit.outcome==SpatialOutcome::ObservedGain || visit.outcome==SpatialOutcome::ObservedNoGain) &&
   std::hypot(visit.pose.x-candidate.pose.x,visit.pose.y-candidate.pose.y)<=.35 &&
   std::abs(visit.pose.z-candidate.pose.z)<=pair.tree->getResolution() &&
   std::abs(std::remainder(visit.pose.yaw-candidate.pose.yaw,2*M_PI))<=M_PI/8 &&
   !candidate.visible_cells.empty() && !candidate.expected_voxels.empty() &&
   std::includes(visit.visible_cells.begin(),visit.visible_cells.end(),candidate.visible_cells.begin(),candidate.visible_cells.end()) &&
   std::includes(visit.expected_voxels.begin(),visit.expected_voxels.end(),
     candidate.expected_voxels.begin(),candidate.expected_voxels.end()) &&
   visit.observed_geometry==observationGeometryDigest(pair,visit,below,above);
}

const char * recheckReviewRoute(const PairedFloorMap & pair,const octomap::OcTree & live,
 const ResidualPose & body,const ResidualPose & feet,const SpatialAttempt & option,
 const std::vector<ResidualPose> & path,SurfaceSearchConfig config,const VisibilitySensor & sensor,
 const ExplorationBoundaryPolygon & boundary,double margin,ReviewTrace * trace)
{
 ReviewTrace local;
 auto & d=trace?*trace:local;
 d.current=pair.version.octomap_generation;
 d.margin=config.clearance_margin;
 if(path.empty() || !option.ingress_review)return "missing_review_route";
 const OccupancyGrid2d grid(pair.floor);
 const auto & stop=option.pose;
 if(!bodyFootprintInsideFloor(grid,stop,config,boundary) ||
    !boundary_return_path(feet,path,boundary,margin))return "boundary";
 const bool projected=option.cell<0 || size_t(option.cell)>=pair.floor->data.size() ||
   grid.getCost(option.cell%grid.getSizeX(),option.cell/grid.getSizeX())!=0 ||
   !knownFreeBodyFootprint(grid,stop,config,boundary);
 config.continuous_floor_region.clear();
 config.support_reference_height=body.z-feet.z;
 config.require_known_clearance|=projected;
 std::vector<SurfacePathMap> maps;
 auto failure=[&](const MotionCheck & m,bool stance)->const char * {
   d.motion=m;
   const bool start=d.segment==0;
   switch(m.failure) {
    case MotionFailure::Timeout:return "timeout";
    case MotionFailure::Turn:return start?"start_connect_turn":"segment_turn";
    case MotionFailure::Height:return start?"start_connect_height":"segment_height";
    case MotionFailure::Support:return stance?"stance_support":start?"start_connect_support":"segment_support";
    case MotionFailure::Collision:return stance?"stance_collision":start?"start_connect_collision":"segment_collision";
    default:return stance?"stance_clearance":start?"start_connect_clearance":"segment_clearance";
   }
 };
 // A fresh TF can replace the stale height of a coincident first pose only
 // on the same measured support. Recheck the entire resulting sweep on both maps.
 bool refresh=path.size()>1 && std::hypot(feet.x-path.front().x,feet.y-path.front().y)<1e-8 &&
   std::abs(feet.z-path.front().z)>1e-8;
 try {
  for(const octomap::OcTree * tree:{pair.tree.get(),&live}) {
   d.map=maps.size();d.phase="start_plane";d.motion.point=feet;
   auto cfg=config;
   if(!configureSupportPlane(cfg,*tree,body))return "start_connect_support";
   if(refresh) {
    auto snap=cfg;snap.snap_radius=0;
    if(auto hard=narrowTransitMargin(cfg))snap.clearance_margin=*hard;
    SurfaceGraph g(*tree,snap);
    const auto a=g.snapToSurface(feet),b=g.snapToSurface(path.front());
    refresh=a && b && std::abs(a->z-b->z)<1e-8 &&
      std::abs(feet.z-path.front().z)<=tree->getResolution()*.5 &&
      g.isWalkableSurface(feet) && g.isWalkableSurface(path.front());
   }
   auto stand=cfg;
   if(projected)stand.infer_flat_support=false;
   SurfaceGraph g(*tree,stand);
   d.phase="observation_stance";
   if(!g.isWalkableSurface(stop))return failure(g.inspectMotion(stop,stop),true);
   d.phase="prefix_stance";
   if(option.prefix && !g.isWalkableSurface(*option.prefix))
     return failure(g.inspectMotion(*option.prefix,*option.prefix),true);
   d.phase="visibility";d.motion.point=stop;
   bool visible=false;
   for(int i:option.visible_cells) {
    budgetCheck(config.search_deadline);
    if(i>=0 && size_t(i)<pair.floor->data.size() &&
       ingressReviewRay(*tree,stop,grid,i,sensor,cfg)){visible=true;break;}
   }
   if(!visible)return "visibility";
   maps.push_back({tree,std::move(cfg)});
   if(pair.tree.get()==&live)break;
  }
  std::vector<ResidualPose> points{feet};
  points.insert(points.end(),path.begin(),path.end());
  if(refresh){points[1].z=feet.z;d.refreshed_origin=true;}
  // The planner ends at the grid height while the observation pose is
  // continuous. Verify the actual final approach instead of appending a
  // fictitious in-place vertical move. Never change an intermediate edge.
  const auto & dest=option.destination();
  d.aligned_stop=!option.prefix && path.size()>1 &&
    std::hypot(points.back().x-dest.x,points.back().y-dest.y)<1e-8 &&
    std::abs(std::remainder(points.back().yaw-dest.yaw,2*M_PI))<1e-8 &&
    std::abs(points.back().z-dest.z)>1e-8 &&
    std::abs(points.back().z-dest.z)<=.5*config.z_resolution+1e-9;
  if(d.aligned_stop)points.back()=dest;
  else points.push_back(dest);
  d.phase="transit";
  const auto verified=verifySurfacePath(maps,points);
  if(!verified.effective_margin) {
    const auto & rejection=verified.narrow_failure?verified.narrow_failure:verified.nominal_failure;
    if(!rejection)return "inconsistent_maps";
    d.map=rejection->map_index;d.segment=int(rejection->segment);d.margin=rejection->margin;
    d.from=rejection->from;d.to=rejection->to;
    const auto reason=failure(rejection->motion,false);
    if(d.motion.sample<0)d.motion.point=d.from;
    return reason;
  }
  d.margin=*verified.effective_margin;
 }catch(const SurfaceSearchTimeout &){return "timeout";}
 return nullptr;
}

// The 2-D guide only proposes intermediate goals. Check each leg in 3-D,
// including the nominal standstill margin. Never count transit as coverage.
static std::vector<ResidualPose> residualPrefix(const PairedFloorMap & pair,const octomap::OcTree & tree,
 const OccupancyGrid2d & grid,const ResidualPose & start,SpatialAttempt & view,
 SurfaceSearchConfig config,const ExplorationBoundaryPolygon & boundary,double margin,
 const std::vector<uint8_t> & excluded,double prior,SpatialPlan & out) {
 const auto & info=pair.floor->info;
 const auto & p=info.origin.position;const auto & q=info.origin.orientation;
 ObservationGrid guide{int(info.width),int(info.height),info.resolution,p.x,p.y,
   std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),pair.floor->data};
 for(size_t i=0;i<std::min(excluded.size(),guide.cells.size());++i)
   if(excluded[i])guide.cells[i]=100;
 out.stage="guide_2d";
 const auto route=mappedObservationRoute(guide,start,view.pose,config.collision_radius+
   std::max(.01,config.narrow_clearance_margin),config.search_deadline,true);
 budgetCheck(config.search_deadline);
 out.stage="prefix_cut";
 if(route.size()<3)return {};
 std::vector<double> arc(route.size());
 for(size_t i=1;i<route.size();++i)
   arc[i]=arc[i-1]+std::hypot(route[i].x-route[i-1].x,route[i].y-route[i-1].y);
 // Keep local observation goals direct. Continue an established chain until
 // the last short leg, including when Euclidean distance hides a detour.
 if(arc.back()<=(std::isfinite(prior)?1.5:3.))return {};
 auto departure=config;
 if(config.narrow_clearance_margin>0)
   departure.clearance_margin=std::max(.01,config.narrow_clearance_margin);
 if(!SurfaceGraph(tree,departure).isWalkableSurface(start))return {};
 // Longer candidates only in observed straight corridors. Keep the last
 // half metre for the actual observation stance and validate every sweep.
 const double advance=std::min(1.8,arc.back()-.5);
 for(size_t i:mappedAdvanceTargets(route,guide,start,config.collision_radius,advance,true)) {
   const auto & a=route[i-1];const auto & b=route[std::min(i+1,route.size()-1)];
   ResidualPose mid{route[i].x,route[i].y,start.z,std::atan2(b.y-a.y,b.x-a.x)};
   const double left=arc.back()-arc[i];
   if(left+ResidualCommitment::minimum_progress>=prior || std::hypot(mid.x-start.x,mid.y-start.y)<.35 ||
      !is_inside_exploration_boundary({mid.x,mid.y},boundary,margin) ||
      !knownFreeBodyFootprint(grid,mid,config,boundary))continue;
   budgetCheck(config.search_deadline);
   SurfaceGraph graph(tree,config);
   auto stop=graph.snapToSurface(mid);
   if(!stop || !graph.isWalkableSurface(*stop))continue;
   std::vector<ResidualPose> path;
   try{path=graph.plan(start,*stop);}
   catch(const SurfaceSearchTimeout &){
     out.search.merge(graph.diagnostics());out.rejection.sweeps+=graph.rejectedSweeps();
     out.stage=graph.diagnostics().stage;throw;
   }
   out.search.merge(graph.diagnostics());out.rejection.sweeps+=graph.rejectedSweeps();
   if(path.empty() || !boundary_return_path(start,path,boundary,margin) ||
      !graph.isWalkableSurface(path.back()) ||
      std::hypot(path.back().x-mid.x,path.back().y-mid.y)>.10 ||
      std::hypot(path.back().x-start.x,path.back().y-start.y)<.35)continue;
   int x,y;
   if(!grid.worldToMapNoThrow(path.back().x,path.back().y,x,y) ||
      guide.cells[y*guide.width+x]!=0)continue;
   view.prefix=path.back();view.remaining_arc=left;return path;
 }
 return {};
}

SpatialPlan planSpatialRegion(const PairedFloorMap & pair,SpatialRegion region,const ResidualPose & body,
 SurfaceSearchConfig config,VisibilitySensor sensor,const ExplorationBoundaryPolygon & boundary,double margin,
 double budget,unsigned batch,unsigned retries,uint64_t epoch,const std::vector<SpatialAttempt> & recent,double visit_cooldown,
 const std::vector<ResidualPose> & safe_history,const std::vector<uint8_t> & terminated,
 const octomap::OcTree * planning_tree) {
 // Map-version evidence always belongs to the paired snapshot. Retry geometry
 // can be newer, so every positive result still needs the two-map dispatch gate.
 const auto & tree=planning_tree?*planning_tree:*pair.tree;
 config.continuous_floor_region.clear();
 SpatialPlan out;out.region=std::move(region);out.region.retry_limit=retries;out.epoch=epoch;out.region.route_origin=std::make_pair(body.x,body.y);
 const auto committed=std::move(out.region.continuation);
 const bool alternate=committed && out.region.alternate;
 out.region.alternate=false;
 const auto continuation=alternate?nullptr:committed;
 out.continuing=bool(committed);
 if(alternate) {
  out.region.enumerated=false;out.region.stance_exhausted=false;
  out.region.cursor=0;out.region.scan_remaining=-1;out.region.order.reset();
  out.region.attempts.erase(committed->cell);
 }
 out.region.evaluated_origins.insert({int64_t(std::floor(body.x/.35)),int64_t(std::floor(body.y/.35))});
 const auto begin=Clock::now();const auto deadline=begin+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(budget));
 config.search_deadline=deadline;OccupancyGrid2d grid(*pair.floor);const int width=grid.getSizeX();
 out.evidence=beginMapEvidence(pair,body.x,body.y,boundary,margin);
 const double floor_z=pair.floor->info.origin.position.z;
 const double feet_z=body.z-config.support_reference_height;
 const double voxel=pair.tree->getResolution();
 out.evidence.spatial_band=std::make_pair(
  std::min(feet_z,floor_z)-config.support_probe_depth-config.max_step_height-2*voxel,
  std::max(feet_z,floor_z)+std::max({.8,config.body_height,sensor.z})+config.max_step_height+2*voxel);
 const double padding=config.snap_radius+config.collision_radius+std::abs(config.cylinder_offset)+std::hypot(sensor.x,sensor.y)+grid.map().info.resolution;
 auto timeout=[&](int cell,Clock::time_point since,size_t reverse,size_t forward) {
   out.search.note(out.stage);
   out.deadlines.push_back({out.stage,std::chrono::duration<double,std::milli>(Clock::now()-since).count(),
     out.search.guide_nodes-reverse,out.search.forward_nodes-forward,cell});
 };
 const auto & frontier=out.region.frontier;
 if(out.region.region.state=="verified_inaccessible" || out.region.transition)return out;
 sealSpatialDependency(out.evidence,ActiveResidualBook::dependency(out.region.region,grid,padding),pair);
 sealSpatialDependency(out.evidence,{0,body.x-4.-padding,body.y-4.-padding,body.x+4.+padding,body.y+4.+padding,0,0},pair);
 if(frontier.empty()) {
  out.region.rejected.push_back({-1,SpatialOutcome::MapInsufficient});
  out.region.enumerated=true;
  out.elapsed=std::chrono::duration<double>(Clock::now()-begin).count();
  return out;
 }
 auto entrances=out.region.region;entrances.cells=frontier;
 auto region_box=ActiveResidualBook::dependency(entrances,grid,0.);
 region_box.min_x+=4.;region_box.min_y+=4.;region_box.max_x-=4.;region_box.max_y-=4.;
 try {
  if(!configureSupportPlane(config,tree,body)) {
   out.search.note("origin_plane",0);++out.rejection.origin_support;
   out.region.rejected.push_back({-1,SpatialOutcome::SupportUnverified});out.region.enumerated=true;out.complete_input=false;
   for(auto & a:out.region.attempts)if(a.second.outcome==SpatialOutcome::Ready || a.second.outcome==SpatialOutcome::Timeout)a.second.outcome=SpatialOutcome::SupportUnverified;
  } else {
   const ResidualPose origin{body.x,body.y,body.z-config.support_reference_height,body.yaw};
   out.search.start_gap=SurfaceGraph(tree,config).bodyClearanceAt(origin);
   unsigned tested=0;
   RayLeaves leaves;
   auto evaluate=[&](int cell,unsigned attempt) -> bool {
    out.stage="stance_filter";
    budgetCheck(deadline);
    if(out.region.station_vetoes.count(cell))return false;
    if(alternate && cell==committed->cell)return false;
    if(continuation) {
      out.view_cell=cell;out.planned_visible=continuation->visible_cells;
    }
    if(cell>=0 && size_t(cell)<terminated.size() && terminated[cell]) {
     if(continuation)out.view_failure=reviewViewFailure(true,{},&out.planned_visible);
     out.region.attempts.erase(cell);
     return false;
    }
    auto xy=grid.mapToWorld(cell%width,cell/width);SpatialAttempt option;option.cell=cell;option.ingress_review=out.region.ingress_review;option.retries=attempt;option.projection_only=out.region.projection_only;
    const auto target_cell=*std::min_element(frontier.begin(),frontier.end(),[&](int a,int b) {
     const auto p=grid.mapToWorld(a%width,a/width),q=grid.mapToWorld(b%width,b/width);
     return std::hypot(p.first-xy.first,p.second-xy.second)<std::hypot(q.first-xy.first,q.second-xy.second);
    });
    const auto target=grid.mapToWorld(target_cell%width,target_cell/width);
    const double preferred=std::atan2(target.second-xy.second,target.first-xy.first);
    bool supported=false,hidden=false,map_unknown=false,in_fov=false,route_rejected=false,stance_diagnosed=false;
    // Orientation bins select a safe navigation stance at ONE XY, following
    // the existing v4 audit. They never create separate in-place scan tasks.
    const bool projected=grid.getCost(cell%width,cell/width)!=0;
    const double offset=std::min(double(grid.map().info.resolution),voxel)*.25;
    const auto offsets=residualStanceOffsets(offset);
    for(const auto & [dx,dy]:offsets) {
    for(int k=0;k<=config.yaw_bins;++k) {
     out.stage="stance_filter";
     if(continuation && (dx!=0 || dy!=0 || k!=0))continue;
     budgetCheck(deadline);const int bin=(k+int(attempt-1)*std::max(1,config.yaw_bins/int(std::max(1u,retries))))%config.yaw_bins;
     const double yaw=(k==0 && attempt==1)?preferred:bin*2*M_PI/config.yaw_bins;
     option.pose=continuation?continuation->pose:ResidualPose{xy.first+dx,xy.second+dy,floor_z,yaw};
     if(!is_inside_exploration_boundary({option.pose.x,option.pose.y},boundary,margin) ||
        !bodyFootprintInsideFloor(grid,option.pose,config,boundary)){out.search.note("footprint");++out.rejection.footprint;continue;}
     const bool spatial_stance=projected || !knownFreeBodyFootprint(grid,option.pose,config,boundary);
     auto stance_config=config;stance_config.snap_radius=0;
     if(spatial_stance) {
      stance_config.infer_flat_support=false;
      stance_config.require_known_clearance=true;
     }
     const auto stance_started=Clock::now();
     SurfaceGraph graph(tree,stance_config);
     auto stance=graph.snapToSurface(option.pose);
     out.stance_ms+=std::chrono::duration<double,std::milli>(Clock::now()-stance_started).count();
     if(!stance) {
      // Explain one failed admissible heading per XY. These diagnostic
      // probes cannot accept endpoints rejected by the ordinary check.
      if(!stance_diagnosed) {
       out.search.note("stance_snap");stance_diagnosed=true;
       const auto supported_pose=graph.snapToSupportedSurface(option.pose);
       if(!supported_pose)++out.rejection.support;
       else if(std::abs(supported_pose->z-option.pose.z)>config.max_step_height)++out.rejection.height;
       else if(graph.bodyClearanceAt(*supported_pose)<0.)++out.rejection.collision;
       else if(!graph.diagnosePose(*supported_pose).clearance)++out.rejection.clearance;
       else ++out.rejection.stance;
      }
      continue;
     }
     supported=true;option.pose=*stance;option.visible_cells.clear();
     option.expected_voxels.clear();
     std::set<uint64_t> potential;
     const double floor=pair.floor->info.origin.position.z;
     for(int i:frontier) {
      budgetCheck(deadline);
      const auto [x,y]=grid.mapToWorld(i%width,i/width);
      if(option.ingress_review) {
       if(visibleEntrance(tree,*stance,grid,i,sensor,config,nullptr,&leaves))option.visible_cells.push_back(i);
       continue;
      }
      bool target_visible=false;
      for(double h:{-.10,-.025,.02,.10,.20,.40,.60,.80}) {
       const auto ray=traceObservationRay(tree,*stance,{float(x),float(y),float(floor+h)},sensor);
       if(ray.opportunity==RayOpportunity::OutsideFov)continue;
       in_fov=true;
       if(ray.opportunity==RayOpportunity::Blocked)hidden=true;
       else if(ray.first_unknown) {
        const auto first=tree.keyToCoord(*ray.first_unknown);
        int ix,iy;
        if(grid.worldToMapNoThrow(first.x(),first.y(),ix,iy) && ix==i%width && iy==i/width) {
         potential.insert(voxelIdentity(*ray.first_unknown));target_visible=true;
        }else map_unknown=true;  // Another unknown is the first potential opportunity.
       }else map_unknown=true;
      }
      if(target_visible)option.visible_cells.push_back(i);
     }
     if(auto why=reviewViewFailure(false,option.visible_cells,continuation?&continuation->visible_cells:nullptr)) {
       if(continuation) {
         out.view_failure=why;out.predicted_visible=option.visible_cells;
       }
       continue;
     }
     option.expected_voxels.assign(potential.begin(),potential.end());
     std::sort(option.visible_cells.begin(),option.visible_cells.end());
     const auto equivalent=!option.ingress_review && std::any_of(recent.begin(),recent.end(),[&](const auto & visit) {
       return observationCoversCandidate(pair,visit,option,config.support_probe_depth,
           std::max({.8,config.body_height,sensor.z}));
     });
     // A covered direction does not rule out a different ray at this XY.
     if(equivalent)continue;
     // Nearby observations can see different voxels around an occluder.
     // Suppress another attempt only after comparing the actual coverage.
     const auto redundant=!option.ingress_review && std::any_of(out.region.attempts.begin(),out.region.attempts.end(),
       [&](const auto & entry) {
        const auto & visit=entry.second;
        return entry.first!=cell && std::hypot(visit.pose.x-option.pose.x,visit.pose.y-option.pose.y)<=.35 &&
          std::abs(visit.pose.z-option.pose.z)<=voxel &&
          std::abs(std::remainder(visit.pose.yaw-option.pose.yaw,2*M_PI))<=M_PI/8 &&
          std::includes(visit.expected_voxels.begin(),visit.expected_voxels.end(),
            option.expected_voxels.begin(),option.expected_voxels.end()) &&
          (visit.outcome==SpatialOutcome::Ready ||
           observationCoversCandidate(pair,visit,option,config.support_probe_depth,
             std::max({.8,config.body_height,sensor.z})));
       });
     if(redundant)continue;
     option.region_bounds=region_box;
     auto route_config=config;route_config.search_deadline=std::min(deadline,Clock::now()+
       std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(std::min(4.,std::max(.5,budget/10.)))));
     const double route_padding=config.search_padding_xy+padding+config.goal_tolerance;
     MapDependency box{out.region.region.id,std::min(origin.x,stance->x)-route_padding,
       std::min(origin.y,stance->y)-route_padding,std::max(origin.x,stance->x)+route_padding,
       std::max(origin.y,stance->y)+route_padding,0,0};
     const double z_padding=config.search_padding_z+config.support_probe_depth+config.body_height+2*voxel;
     auto heights=std::make_pair(std::min(origin.z,stance->z)-z_padding,std::max(origin.z,stance->z)+z_padding);
     if(out.region.route_dependency && out.region.route_height_band) {
      const auto & prior=*out.region.route_dependency;
      box.min_x=std::min(box.min_x,prior.min_x);box.min_y=std::min(box.min_y,prior.min_y);
      box.max_x=std::max(box.max_x,prior.max_x);box.max_y=std::max(box.max_y,prior.max_y);
      heights.first=std::min(heights.first,out.region.route_height_band->first);
      heights.second=std::max(heights.second,out.region.route_height_band->second);
     }
     out.region.route_dependency=box;
     out.region.route_height_band=heights;
     const auto route_started=Clock::now();
     const auto reverse=out.search.guide_nodes,forward=out.search.forward_nodes;
     try {
      const auto search=[&]{
        SurfaceGraph planner(tree,route_config);
        auto collect=[&]{
          out.rejection.sweeps+=planner.rejectedSweeps();
          out.search.merge(planner.diagnostics());
        };
        try {
          auto path=planner.plan(origin,*stance);
          collect();
          return path;
        }catch(const SurfaceSearchTimeout &){collect();out.stage=planner.diagnostics().stage;throw;}
      };
      std::vector<ResidualPose> path;
      option.prefix.reset();option.remaining_arc=std::numeric_limits<double>::infinity();
      const double prior=committed?committed->remaining_arc:option.remaining_arc;
      // A nearby view across a barrier may require a long detour. For
      // reviews let the guide arc, not the chord, decide whether to stage.
      if(option.ingress_review || std::hypot(origin.x-stance->x,origin.y-stance->y)>1.5 ||
         std::isfinite(prior))
        path=residualPrefix(pair,tree,grid,origin,option,route_config,boundary,margin,terminated,prior,out);
      if(path.empty())path=search();
      // Preserve v4's existing coarse-to-fine route verification, including
      // its full body/swept-motion checks and the same bounded route deadline.
      if(path.empty() && route_config.xy_resolution>tree.getResolution()*.5) {
       route_config.xy_resolution=tree.getResolution()*.5;
       path=search();
      }
      out.route_ms+=std::chrono::duration<double,std::milli>(Clock::now()-route_started).count();
      if(path.empty()){++out.rejection.no_path;route_rejected=true;continue;}
      for(size_t i=1;i<path.size();++i)
       option.route_length+=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y);
      // Compare complete approaches: ranking only the first metre would
      // systematically displace a nearby, immediately observable stance.
      if(option.prefix)option.route_length+=option.remaining_arc;
      std::set<int> novel_entrances(option.visible_cells.begin(),option.visible_cells.end());
      for(const auto & visit:recent)if(visit.observed_geometry &&
          visit.observed_geometry==observationGeometryDigest(pair,visit,config.support_probe_depth,
            std::max({.8,config.body_height,sensor.z}))) {
       for(int cell:visit.visible_cells)novel_entrances.erase(cell);
      }
      option.information_score=(double(novel_entrances.size())+.25*option.visible_cells.size())/
        (1.+.25*option.route_length);
      if(option.ingress_review && (!out.selected || option.information_score>out.selected->information_score))
        out.selected_path=std::move(path);
      option.outcome=SpatialOutcome::Ready;
     }catch(const SurfaceSearchTimeout &){
      out.route_ms+=std::chrono::duration<double,std::milli>(Clock::now()-route_started).count();
      timeout(cell,route_started,reverse,forward);
      ++out.rejection.route_timeout;
      option.outcome=SpatialOutcome::Timeout;
     }
     option.visible_count=option.visible_cells.size();option.coverage_hash=mapHashSeed();
     for(int visible:option.visible_cells)mapHashMix(option.coverage_hash,visible);
     if(option.outcome==SpatialOutcome::Ready && (!out.selected || option.information_score>out.selected->information_score))out.selected=option;
     out.region.attempts[cell]=std::move(option);return true;
    }
    }
    SpatialOutcome failure=!supported?SpatialOutcome::SupportUnverified:map_unknown?SpatialOutcome::MapInsufficient:
      !in_fov?SpatialOutcome::OutsideFov:hidden?SpatialOutcome::Occluded:SpatialOutcome::MapInsufficient;
    if(route_rejected)failure=SpatialOutcome::NoRoute;
    out.region.rejected.push_back({cell,failure});out.region.attempts.erase(cell);return route_rejected;
   };
   // A failed continuation must return to the scheduler before considering
   // other cells, even if the batch already holds other ready candidates.
   if(continuation) {
    evaluate(continuation->cell,continuation->retries);
   }else for(const auto & a:std::map<int,SpatialAttempt>(out.region.attempts))if(a.second.outcome==SpatialOutcome::Ready) {
    if(std::hypot(a.second.pose.x-body.x,a.second.pose.y-body.y)<=.35) {
     auto & skipped=out.region.attempts[a.first];skipped.outcome=SpatialOutcome::StaleMap;skipped.visible_cells.clear();continue;
    }
    evaluate(a.first,a.second.retries);++tested;if(out.selected)break;
   }
   if(continuation || out.selected) {
    // Drain already validated options before allocating another candidate batch.
   } else if(out.region.enumerated) {
    std::vector<int> retry;
    for(const auto & a:out.region.attempts)if(a.second.needsRetry(retries))retry.push_back(a.first);
    for(int cell:retry){if(tested++>=batch)break;evaluate(cell,out.region.attempts[cell].retries+1);}
   } else {
    if(!out.region.order) {
     // Restrict sorting to the same 0.1..4 m annulus used by the ray test.
     // Use observed surface hints for ordering only, keeping projected and
     // unobserved cells in the same pass. All endpoints still use SurfaceGraph.
     int left=width,right=0,bottom=grid.getSizeY(),top=0;
     for(int cell:frontier) {
      left=std::min(left,cell%width);right=std::max(right,cell%width);
      bottom=std::min(bottom,cell/width);top=std::max(top,cell/width);
     }
     const int radius=int(std::ceil(4./grid.map().info.resolution))+1;
     std::set<int> safe_cells;
     for(const auto & stance:safe_history) {
      int x,y;
      if(grid.worldToMapNoThrow(stance.x,stance.y,x,y))safe_cells.insert(y*width+x);
     }
     std::array<std::vector<std::pair<double,int>>,8> sectors;
     const double mid_x=(region_box.min_x+region_box.max_x)*.5,mid_y=(region_box.min_y+region_box.max_y)*.5;
     for(int row=std::max(0,bottom-radius);row<=std::min(int(grid.getSizeY())-1,top+radius);++row) {
      budgetCheck(deadline);
      for(int col=std::max(0,left-radius);col<=std::min(width-1,right+radius);++col) {
       const auto xy=grid.mapToWorld(col,row);
       if(!is_inside_exploration_boundary(xy,boundary,margin))continue;
       const auto [x,y]=xy;
       double distance=INFINITY;
       for(int target:frontier) {
        const auto t=grid.mapToWorld(target%width,target/width);
        const double d=std::hypot(t.first-x,t.second-y);
        if(d>=.1)distance=std::min(distance,d);
       }
       if(distance>4.)continue;
       const int cell=row*width+col;
       const int angle=std::min(7,int((std::atan2(y-mid_y,x-mid_x)+M_PI)*4/M_PI));
       double rank=std::abs(distance-.8)+.05*std::hypot(x-mid_x,y-mid_y);
       for(double z=floor_z-config.support_probe_depth;z<=floor_z+config.max_step_height;z+=voxel) {
        const auto * node=tree.search(x,y,z);
        if(node && tree.isNodeOccupied(node)){rank-=.4;break;}
       }
       if(safe_cells.count(cell))rank=-1.;
       sectors[angle].emplace_back(rank,cell);
      }
     }
     size_t longest=0;
     for(auto & sector:sectors){std::sort(sector.begin(),sector.end());longest=std::max(longest,sector.size());}
     auto order=std::make_shared<std::vector<int>>();
     for(size_t i=0;i<longest;++i)for(const auto & sector:sectors)if(i<sector.size())order->push_back(sector[i].second);
     // One inflated component per immutable input. A 2-D disconnection
     // only defers a cell: the spatial fallback can cross projections.
     if(out.region.ingress_review && !order->empty()) {
       const auto & info=pair.floor->info;
       const auto & p=info.origin.position;const auto & q=info.origin.orientation;
       ObservationGrid guide{int(info.width),int(info.height),info.resolution,p.x,p.y,
         std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),pair.floor->data};
       for(size_t i=0;i<std::min(terminated.size(),guide.cells.size());++i)
         if(terminated[i])guide.cells[i]=100;
       out.stage="review_rank";
       const auto ranking_started=Clock::now();
       const auto rank_limit=begin+(deadline-begin)/3;
       std::vector<int> hops;
       const auto connected=mappedReachable(guide,{origin.x,origin.y},config.collision_radius+
         std::max(.01,config.narrow_clearance_margin),deadline,&hops);
       std::vector<double> scores(guide.cells.size());
       auto exact=config;exact.snap_radius=0;
       auto spatial=exact;spatial.infer_flat_support=false;spatial.require_known_clearance=true;
       SurfaceGraph ordinary(tree,exact),projected(tree,spatial);
       for(int cell:*order) {
         if(Clock::now()>=rank_limit)break;
         if(connected.empty() || !connected[cell] || out.region.station_vetoes.count(cell))continue;
         auto [x,y]=grid.mapToWorld(cell%width,cell/width);
         const double travel=std::hypot(x-origin.x,y-origin.y);
         if(travel<=.35)continue;
         double best=INFINITY,yaw=0;
         for(int target:frontier) {
           const auto [tx,ty]=grid.mapToWorld(target%width,target/width);
           const double d=std::hypot(tx-x,ty-y);
           if(d<best){best=d;yaw=std::atan2(ty-y,tx-x);}
         }
         ResidualPose center{x,y,floor_z,yaw};
         auto & graph=knownFreeBodyFootprint(grid,center,config,boundary)?ordinary:projected;
         auto stance=graph.snapToSurface(center);
         if(!stance)continue;
         int gain=0;
         for(int target:frontier) {
           budgetCheck(deadline);
           if(visibleEntrance(tree,*stance,grid,target,sensor,config,nullptr,&leaves))++gain;
         }
         // This hint can never certify a pose. Re-evaluate all exact
         // constraints below and keep all offset/yaw fallbacks in the tail.
         scores[cell]=gain/(1.+.25*std::max(travel,hops[cell]*guide.resolution));
         ++out.ranked_stances;
         if(gain)++out.gain_stances;
       }
       std::stable_sort(order->begin(),order->end(),[&](int a,int b){return scores[a]>scores[b];});
       out.rank_ms=std::chrono::duration<double,std::milli>(Clock::now()-ranking_started).count();
     }
     out.region.order=std::move(order);
    }
    // On alternate search, defer the immediate neighbourhood of a timed
    // out endpoint behind other positive candidates. Do not blacklist it.
    std::vector<int> diversified;
    const auto & order=*out.region.order;
    const int count=static_cast<int>(order.size());
    if(out.region.scan_remaining<0 || out.region.scan_remaining>count)out.region.scan_remaining=count;
    const auto slice=Clock::now()+std::chrono::milliseconds(100);
    while(out.region.scan_remaining>0) {
     // Yield after expensive route checks. Amortize cheap rejections without delaying a
     // selected goal. Review jobs retain their explicit sample budget.
     if(!alternate && tested && (Clock::now()>=slice || out.route_ms>0.) && !out.selected)break;
     // The positive prefix was sorted by gain and approach cost. Do not
     // spend further route budgets after proving a dispatchable option.
     if(out.selected && out.gain_stances)break;
     if((alternate && (out.selected || tested>=batch*8)) || (tested>=batch && out.selected))break;
     budgetCheck(deadline);
     const int cell=(diversified.empty()?order:diversified)[out.region.cursor%count];
     out.region.cursor=(out.region.cursor+1)%count;--out.region.scan_remaining;
     auto xy=grid.mapToWorld(cell%width,cell/width);
     if(std::hypot(xy.first-body.x,xy.second-body.y)<=.35)continue;
     const auto cooling=std::find_if(recent.begin(),recent.end(),[&](const auto & visit) {
       return visit.cell==cell && pair.source_stamp<visit.verified_at+visit_cooldown && !visit.fresh_cloud;
     });
     if(cooling!=recent.end()) {
      const double until=cooling->verified_at+visit_cooldown;
      if(out.region.retry_visited_at==0 || until<out.region.retry_visited_at)out.region.retry_visited_at=until;
      continue;
     }
     ++tested;
     const auto timeouts=out.deadlines.size();
     try{evaluate(cell,1);}catch(const SurfaceSearchTimeout &){timeout(cell,begin,0,0);SpatialAttempt a;a.cell=cell;a.retries=1;a.outcome=SpatialOutcome::Timeout;out.region.attempts[cell]=a;}
     if(alternate && out.deadlines.size()>timeouts && out.region.scan_remaining &&
        size_t(out.region.cursor)<out.gain_stances) {
       if(diversified.empty())diversified=order;
       std::stable_partition(diversified.begin()+out.region.cursor,
         diversified.begin()+out.gain_stances,[&](int candidate) {
           const auto point=grid.mapToWorld(candidate%width,candidate/width);
           return std::hypot(point.first-xy.first,point.second-xy.second)>config.collision_radius;
         });
     }
    }
    if(!diversified.empty())out.region.order=std::make_shared<const std::vector<int>>(std::move(diversified));
    out.region.enumerated=out.region.scan_remaining==0;
    out.region.stance_exhausted=out.region.enumerated && !out.selected &&
      out.region.attempts.empty() && out.region.retry_visited_at==0;
   }
  }
 }catch(const SurfaceSearchTimeout &){
  if(out.deadlines.empty())timeout(continuation?continuation->cell:-1,begin,0,0);
  out.complete_input=false;
 }
 if(out.region.route_dependency && out.region.route_height_band) {
  auto & route=*out.region.route_dependency;
  const auto [low,high]=*out.region.route_height_band;
  route.octomap_hash=observedVolumeDigest(*pair.tree,route,low,high);
 }
 if(out.selected) {
  // The SurfaceGraph search may leave the region's viewing envelope.
  const double route_padding=config.search_padding_xy+padding+config.goal_tolerance;
  const auto & goal=out.selected->pose;
  sealSpatialDependency(out.evidence,{out.region.region.id,std::min(body.x,goal.x)-route_padding,
    std::min(body.y,goal.y)-route_padding,std::max(body.x,goal.x)+route_padding,
    std::max(body.y,goal.y)+route_padding,0,0},pair);
 }
 out.elapsed=std::chrono::duration<double>(Clock::now()-begin).count();out.region.spent+=out.elapsed;
 return out;
}
} // namespace frontier_exploration_ros2
