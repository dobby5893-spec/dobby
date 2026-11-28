#include "frontier_exploration_ros2/active_residual.hpp"
namespace frontier_exploration_ros2 {
using namespace go2_surface_3d_planner;
namespace {
using Clock=std::chrono::steady_clock;
void budgetCheck(Clock::time_point deadline){if(Clock::now()>=deadline)throw SurfaceSearchTimeout();}
bool knownSearchEnvelope(const octomap::OcTree & tree,const ResidualPose & a,const ResidualPose & b,
 const SurfaceSearchConfig & config,Clock::time_point deadline) {
 octomap::OcTreeKey lo,hi;
 const double pad=config.search_padding_xy+config.collision_radius+std::abs(config.cylinder_offset);
 if(!tree.coordToKeyChecked(std::min(a.x,b.x)-pad,std::min(a.y,b.y)-pad,std::min(a.z,b.z)-config.search_padding_z-config.support_probe_depth,lo) ||
    !tree.coordToKeyChecked(std::max(a.x,b.x)+pad,std::max(a.y,b.y)+pad,std::max(a.z,b.z)+config.search_padding_z+config.body_height,hi))return false;
 for(unsigned x=lo[0];x<=hi[0];++x)for(unsigned y=lo[1];y<=hi[1];++y)for(unsigned z=lo[2];z<=hi[2];++z) {
  budgetCheck(deadline);if(!tree.search(octomap::OcTreeKey(x,y,z)))return false;
 }return true;
}
uint64_t voxelIdentity(const octomap::OcTreeKey & key) {
 return (uint64_t(key[0])<<32)|(uint64_t(key[1])<<16)|uint64_t(key[2]);
}
}
octomap::point3d residualSensorOrigin(const ResidualPose & view,const VisibilitySensor & sensor)
{
 const double cy=std::cos(view.yaw),sy=std::sin(view.yaw);
 return {float(view.x+cy*sensor.x-sy*sensor.y),float(view.y+sy*sensor.x+cy*sensor.y),float(view.z+sensor.z)};
}
ObservationRay traceObservationRay(const octomap::OcTree & tree,const ResidualPose & view,
 const octomap::point3d & target,const VisibilitySensor & sensor)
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
 octomap::KeyRay ray;octomap::OcTreeKey end;
 if(!tree.coordToKeyChecked(target,end) || !tree.computeRayKeys(origin,target,ray))return {};
 for(const auto & key:ray) {
  const auto * node=tree.search(key);
  if(!node)return {RayOpportunity::UnknownPrefix,key};
  if(tree.isNodeOccupied(node))return {RayOpportunity::Blocked,{}};
 }
 const auto * node=tree.search(end);
 if(!node)return {RayOpportunity::Direct,end};
 return {tree.isNodeOccupied(node)?RayOpportunity::Blocked:RayOpportunity::Unresolved,{}};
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
bool knownFreeBodyFootprint(const OccupancyGrid2d & grid,const ResidualPose & pose,
 const SurfaceSearchConfig & config,const ExplorationBoundaryPolygon & boundary) {
 const auto & info=grid.map().info;const double res=info.resolution,r=config.collision_radius+config.clearance_margin;
 for(double sign:{-1.,1.}) {
  const double cx=pose.x+sign*config.cylinder_offset*std::cos(pose.yaw),cy=pose.y+sign*config.cylinder_offset*std::sin(pose.yaw);
  const int low_x=std::floor((cx-r-info.origin.position.x)/res),high_x=std::floor((cx+r-info.origin.position.x)/res);
  const int low_y=std::floor((cy-r-info.origin.position.y)/res),high_y=std::floor((cy+r-info.origin.position.y)/res);
  if(low_x<0 || low_y<0 || high_x>=grid.getSizeX() || high_y>=grid.getSizeY())return false;
  for(int y=low_y;y<=high_y;++y)for(int x=low_x;x<=high_x;++x) {
   auto p=grid.mapToWorld(x,y);double dx=std::max(0.,std::abs(cx-p.first)-res*.5),dy=std::max(0.,std::abs(cy-p.second)-res*.5);
   if(std::hypot(dx,dy)>r)continue;
   if(grid.getCost(x,y)!=0 || !is_inside_exploration_boundary(p,boundary,0.))return false;
  }
 }return true;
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
   !candidate.visible_cells.empty() && !candidate.expected_voxels.empty() &&
   std::includes(visit.visible_cells.begin(),visit.visible_cells.end(),candidate.visible_cells.begin(),candidate.visible_cells.end()) &&
   std::includes(visit.expected_voxels.begin(),visit.expected_voxels.end(),
     candidate.expected_voxels.begin(),candidate.expected_voxels.end()) &&
   visit.observed_geometry==observationGeometryDigest(pair,visit,below,above);
}

SpatialPlan planSpatialRegion(const PairedFloorMap & pair,SpatialRegion region,const ResidualPose & body,
 SurfaceSearchConfig config,VisibilitySensor sensor,const ExplorationBoundaryPolygon & boundary,double margin,
 double budget,unsigned batch,unsigned retries,uint64_t epoch,const std::vector<SpatialAttempt> & recent,double visit_cooldown) {
 config.continuous_floor_region.clear();
 SpatialPlan out;out.region=std::move(region);out.region.retry_limit=retries;out.epoch=epoch;out.region.route_origin=std::make_pair(body.x,body.y);
 out.region.evaluated_origins.insert({int64_t(std::floor(body.x/.35)),int64_t(std::floor(body.y/.35))});
 const auto begin=Clock::now();const auto deadline=begin+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(budget));
 config.search_deadline=deadline;OccupancyGrid2d grid(*pair.floor);const int width=grid.getSizeX(),count=width*grid.getSizeY();
 out.evidence=beginMapEvidence(pair,body.x,body.y,boundary,margin);
 const double floor_z=pair.floor->info.origin.position.z;
 const double feet_z=body.z-config.support_reference_height;
 const double voxel=pair.tree->getResolution();
 out.evidence.spatial_band=std::make_pair(
  std::min(feet_z,floor_z)-config.support_probe_depth-config.max_step_height-2*voxel,
  std::max(feet_z,floor_z)+std::max({.8,config.body_height,sensor.z})+config.max_step_height+2*voxel);
 const double padding=config.snap_radius+config.collision_radius+std::abs(config.cylinder_offset)+std::hypot(sensor.x,sensor.y)+grid.map().info.resolution;
 auto region_box=ActiveResidualBook::dependency(out.region.region,grid,0.);
 region_box.min_x+=4.;region_box.min_y+=4.;region_box.max_x-=4.;region_box.max_y-=4.;
 sealSpatialDependency(out.evidence,ActiveResidualBook::dependency(out.region.region,grid,padding),pair);
 sealSpatialDependency(out.evidence,{0,body.x-4.-padding,body.y-4.-padding,body.x+4.+padding,body.y+4.+padding,0,0},pair);
 try {
  const ObservabilityModel model{config.collision_radius,config.cylinder_offset,config.body_bottom,
    config.body_height,config.support_probe_depth,sensor.x,sensor.y,sensor.z};
  auto seal_proof=[&] {
   out.region.proof_model=model;out.region.proof_max_step=config.max_step_height;
   out.region.proof_geometry_digest=proofRegionMapDigest(pair,out.region.region,model,config.max_step_height);
   out.elapsed=std::chrono::duration<double>(Clock::now()-begin).count();
  };
  const auto origin_sensor=residualSensorOrigin({body.x,body.y,feet_z,body.yaw},sensor);
  if(observedClosedFence(pair,out.region.region,config,sensor,deadline,origin_sensor)) {
   out.region.verified_partitions.clear();out.region.verified_enclosed=true;seal_proof();
   return out;
  }
  const auto proof_deadline=std::min(deadline,Clock::now()+std::chrono::milliseconds(300));
  const auto analysis=verifyUnobservableVolume(pair,out.region.region.cells,model,proof_deadline);
  if(analysis.proof) {
   out.region.verified_partitions.clear();out.region.region.observation_proof=analysis.proof;
   out.proof_unknown_count=analysis.unknown_voxels;out.proof_tiles=analysis.tested_tiles;
   seal_proof();return out;
  }
  out.proof_reason=std::string(analysis.reason);out.proof_unknown_count=analysis.unknown_voxels;
  out.proof_tiles=analysis.tested_tiles;
  if(!out.region.checked_partitions && out.region.region.cells.size()>1 && Clock::now()<proof_deadline) {
   const int tile_width=std::max(1,int(std::ceil(config.body_height/grid.map().info.resolution)));
   std::map<std::pair<int,int>,std::vector<int>> partitions;
   for(int cell:out.region.region.cells)
    partitions[{(cell%width)/tile_width,(cell/width)/tile_width}].push_back(cell);
   if(partitions.size()>1)for(auto & entry:partitions) {
    if(Clock::now()>=proof_deadline)break;
    ResidualRegion part;
    part.cells=std::move(entry.second);part.id=sortedRegionIdentity(part.cells);
    part.area=out.region.region.area*part.cells.size()/out.region.region.cells.size();
    if(observedClosedFence(pair,part,config,sensor,proof_deadline,origin_sensor))part.state="verified_enclosed";
    else if(auto result=verifyUnobservableVolume(pair,part.cells,model,proof_deadline);result.proof) {
     part.state="verified_unobservable";part.observation_proof=result.proof;
    }else continue;
    out.region.verified_partitions.push_back(std::move(part));
   }
   out.region.checked_partitions=true;
   if(!out.region.verified_partitions.empty())seal_proof();
   if(out.region.verifiedPartitionCells()==out.region.region.cells.size())return out;
  }
  std::vector<int> proven;
  for(const auto & part:out.region.verified_partitions)proven.insert(proven.end(),part.cells.begin(),part.cells.end());
  std::sort(proven.begin(),proven.end());
  std::vector<int> frontier;
  std::set_difference(out.region.frontier.begin(),out.region.frontier.end(),proven.begin(),proven.end(),std::back_inserter(frontier));
  if(frontier.empty())
   std::set_difference(out.region.region.cells.begin(),out.region.region.cells.end(),proven.begin(),proven.end(),std::back_inserter(frontier));
  if(!configureSupportPlane(config,*pair.tree,body)) {
   out.region.rejected.push_back({-1,SpatialOutcome::SupportUnverified});out.region.enumerated=true;out.complete_input=false;
   for(auto & a:out.region.attempts)if(a.second.outcome==SpatialOutcome::Ready || a.second.outcome==SpatialOutcome::Timeout)a.second.outcome=SpatialOutcome::SupportUnverified;
  } else {
   const ResidualPose origin{body.x,body.y,body.z-config.support_reference_height,body.yaw};
   unsigned tested=0;
   auto evaluate=[&](int cell,unsigned attempt) -> bool {
    budgetCheck(deadline);auto xy=grid.mapToWorld(cell%width,cell/width);SpatialAttempt option;option.cell=cell;option.retries=attempt;
    const auto target=grid.mapToWorld(frontier.front()%width,frontier.front()/width);
    const double preferred=std::atan2(target.second-xy.second,target.first-xy.first);
    bool supported=false,hidden=false,map_unknown=false,in_fov=false,route_rejected=false;
    std::optional<ResidualPose> last_stance;
    // Orientation bins select a safe navigation stance at ONE XY, following
    // the existing v4 audit. They never create separate in-place scan tasks.
    for(int k=0;k<=config.yaw_bins;++k) {
     budgetCheck(deadline);const int bin=(k+int(attempt-1)*std::max(1,config.yaw_bins/int(std::max(1u,retries))))%config.yaw_bins;
     const double yaw=(k==0 && attempt==1)?preferred:bin*2*M_PI/config.yaw_bins;
     option.pose={xy.first,xy.second,pair.floor->info.origin.position.z,yaw};
     if(!knownFreeBodyFootprint(grid,option.pose,config,boundary))continue;
     auto stance_config=config;stance_config.snap_radius=0;
     auto stance=SurfaceGraph(*pair.tree,stance_config).snapToSurface(option.pose);
     if(!stance || std::abs(stance->z-pair.floor->info.origin.position.z)>config.max_step_height)continue;
     supported=true;option.pose=*stance;last_stance=stance;option.visible_cells.clear();
     option.expected_voxels.clear();
     std::set<uint64_t> potential;
     const double floor=pair.floor->info.origin.position.z;
     for(int i:frontier) {
      budgetCheck(deadline);
      const auto [x,y]=grid.mapToWorld(i%width,i/width);
      bool target_visible=false;
      for(double h:{-.10,-.025,.02,.10,.20,.40,.60,.80}) {
       const auto ray=traceObservationRay(*pair.tree,*stance,{float(x),float(y),float(floor+h)},sensor);
       if(ray.opportunity==RayOpportunity::OutsideFov)continue;
       in_fov=true;
       if(ray.opportunity==RayOpportunity::Blocked)hidden=true;
       else if(ray.first_unknown) {
        const auto first=pair.tree->keyToCoord(*ray.first_unknown);
        int ix,iy;
        if(grid.worldToMapNoThrow(first.x(),first.y(),ix,iy) &&
           std::binary_search(out.region.region.cells.begin(),out.region.region.cells.end(),iy*width+ix) &&
           !std::binary_search(proven.begin(),proven.end(),iy*width+ix)) {
         potential.insert(voxelIdentity(*ray.first_unknown));target_visible=true;
        }else map_unknown=true;  // Another unknown is the first potential opportunity.
       }else map_unknown=true;
      }
      if(target_visible)option.visible_cells.push_back(i);
     }
     if(option.visible_cells.empty())continue;
     option.expected_voxels.assign(potential.begin(),potential.end());
     std::sort(option.visible_cells.begin(),option.visible_cells.end());
     const auto equivalent=std::any_of(recent.begin(),recent.end(),[&](const auto & visit) {
       return observationCoversCandidate(pair,visit,option,config.support_probe_depth,
           std::max({.8,config.body_height,sensor.z}));
     });
     if(equivalent){out.region.attempts.erase(cell);return false;}
     option.region_bounds=region_box;
     auto route_config=config;route_config.search_deadline=std::min(deadline,Clock::now()+
       std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(std::min(4.,std::max(.5,budget/10.)))));
     try {
      auto path=SurfaceGraph(*pair.tree,route_config).plan(origin,*stance);
      // Preserve v4's existing coarse-to-fine route verification, including
      // its full body/swept-motion checks and the same bounded route deadline.
      if(path.empty() && route_config.xy_resolution>pair.tree->getResolution()*.5) {
       route_config.xy_resolution=pair.tree->getResolution()*.5;
       path=SurfaceGraph(*pair.tree,route_config).plan(origin,*stance);
      }
      if(path.empty()){route_rejected=true;continue;}
      for(size_t i=1;i<path.size();++i)
       option.route_length+=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y);
      size_t novel=option.expected_voxels.size();
      for(const auto & visit:recent)if(visit.observed_geometry &&
          visit.observed_geometry==observationGeometryDigest(pair,visit,config.support_probe_depth,
            std::max({.8,config.body_height,sensor.z}))) {
       std::vector<uint64_t> overlap;
       std::set_intersection(option.expected_voxels.begin(),option.expected_voxels.end(),
         visit.expected_voxels.begin(),visit.expected_voxels.end(),std::back_inserter(overlap));
       novel=std::min(novel,option.expected_voxels.size()-overlap.size());
      }
      option.information_score=(double(novel)+.25*option.expected_voxels.size()+.25*option.visible_cells.size())/
        (1.+.25*option.route_length);
      option.outcome=SpatialOutcome::Ready;
     }catch(const SurfaceSearchTimeout &){option.outcome=SpatialOutcome::Timeout;}
     option.visible_count=option.visible_cells.size();option.coverage_hash=mapHashSeed();
     for(int visible:option.visible_cells)mapHashMix(option.coverage_hash,visible);
     if(option.outcome==SpatialOutcome::Ready && (!out.selected || option.information_score>out.selected->information_score))out.selected=option;
     out.region.attempts[cell]=std::move(option);return true;
    }
    SpatialOutcome failure=!supported?SpatialOutcome::SupportUnverified:map_unknown?SpatialOutcome::MapInsufficient:
      !in_fov?SpatialOutcome::OutsideFov:hidden?SpatialOutcome::Occluded:SpatialOutcome::MapInsufficient;
    if(route_rejected && last_stance)failure=knownSearchEnvelope(*pair.tree,origin,*last_stance,config,deadline)?SpatialOutcome::NoRoute:SpatialOutcome::MapInsufficient;
    out.region.rejected.push_back({cell,failure});out.region.attempts.erase(cell);return route_rejected;
   };
   // Revalidate cached positive options from this measured origin before reuse.
   for(const auto & a:std::map<int,SpatialAttempt>(out.region.attempts))if(a.second.outcome==SpatialOutcome::Ready) {
    if(std::hypot(a.second.pose.x-body.x,a.second.pose.y-body.y)<=.35) {
     auto & skipped=out.region.attempts[a.first];skipped.outcome=SpatialOutcome::StaleMap;skipped.visible_cells.clear();continue;
    }
    evaluate(a.first,a.second.retries);++tested;if(out.selected)break;
   }
   if(out.selected) {
    // Drain already validated options before allocating another candidate batch.
   } else if(out.region.enumerated) {
    std::vector<int> retry;
    for(const auto & a:out.region.attempts)if(a.second.outcome==SpatialOutcome::Timeout && !a.second.arrived && a.second.retries<retries)retry.push_back(a.first);
    for(int cell:retry){if(tested++>=batch)break;evaluate(cell,out.region.attempts[cell].retries+1);}
   } else {
    // Rank a stable lattice by standoff and interleave directions around the
    // target. The rank advances across budget slices, independently of map
    // arrival ordering. This is scheduling only, never proof coverage.
    std::array<std::vector<std::pair<double,int>>,8> sectors;
    const double mid_x=(region_box.min_x+region_box.max_x)*.5,mid_y=(region_box.min_y+region_box.max_y)*.5;
    for(int i=0;i<count;++i) {
      const auto [x,y]=grid.mapToWorld(i%width,i/width);
      const double dx=std::max({region_box.min_x-x,x-region_box.max_x,0.});
      const double dy=std::max({region_box.min_y-y,y-region_box.max_y,0.});
      const double distance=std::hypot(dx,dy);
      const int angle=std::min(7,int((std::atan2(y-mid_y,x-mid_x)+M_PI)*4/M_PI));
      sectors[angle].emplace_back(std::abs(distance-.8)+.05*std::hypot(x-mid_x,y-mid_y),i);
    }
    size_t longest=0;
    for(auto & sector:sectors){std::sort(sector.begin(),sector.end());longest=std::max(longest,sector.size());}
    std::vector<int> order;order.reserve(count);
    for(size_t i=0;i<longest;++i)for(const auto & sector:sectors)if(i<sector.size())order.push_back(sector[i].second);
    const auto reachable=auditReachability(grid,out.evidence);
    if(out.region.scan_remaining<0)out.region.scan_remaining=count;
    for(;out.region.scan_remaining>0 && tested<batch;) {
     budgetCheck(deadline);const int cell=order[out.region.cursor%count];
     out.region.cursor=(out.region.cursor+1)%count;--out.region.scan_remaining;
     if(!reachable[cell] || grid.getCost(cell%width,cell/width)!=0)continue;
     auto xy=grid.mapToWorld(cell%width,cell/width);if(!is_inside_exploration_boundary(xy,boundary,margin))continue;
     bool near=false;for(int target:frontier) {
      auto t=grid.mapToWorld(target%width,target/width);double d=std::hypot(t.first-xy.first,t.second-xy.second);if(d>=.1 && d<=4.){near=true;break;}
     }
     if(!near || std::hypot(xy.first-body.x,xy.second-body.y)<=.35)continue;
     bool duplicate=false;
     for(const auto & v:recent)if(pair.source_stamp<v.verified_at+visit_cooldown &&
       std::hypot(v.pose.x-xy.first,v.pose.y-xy.second)<=.35) {
      duplicate=true;const double until=v.verified_at+visit_cooldown;
      if(out.region.retry_visited_at==0 || until<out.region.retry_visited_at)out.region.retry_visited_at=until;
     }
     for(const auto & a:out.region.attempts)if((a.second.arrived || a.second.outcome==SpatialOutcome::Ready) &&
       std::hypot(a.second.pose.x-xy.first,a.second.pose.y-xy.second)<=.35){duplicate=true;break;}
     if(duplicate)continue;
     try{if(evaluate(cell,1))++tested;}catch(const SurfaceSearchTimeout &){SpatialAttempt a;a.cell=cell;a.retries=1;a.outcome=SpatialOutcome::Timeout;out.region.attempts[cell]=a;}
    }
    out.region.enumerated=out.region.scan_remaining==0;
   }
  }
 }catch(const SurfaceSearchTimeout &){out.complete_input=false;}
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
