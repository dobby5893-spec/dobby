#pragma once
#include "frontier_exploration_ros2/frontier_types.hpp"
#include "frontier_exploration_ros2/exploration_boundary.hpp"
#include <functional>
#include "frontier_exploration_ros2/map_consistency.hpp"
#include "frontier_exploration_ros2/floor_completion.hpp"
#include "frontier_exploration_ros2/floor_space_evidence.hpp"
#include "frontier_exploration_ros2/floor_ingress.hpp"
#include "frontier_exploration_ros2/observability_proof.hpp"
#include <queue>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <map>
#include <tuple>
#include "frontier_exploration_ros2/viewpoint_visibility_3d.hpp"
namespace frontier_exploration_ros2 {
struct ResidualRegion {
 uint64_t id{0};double area{0};std::string state;
 std::vector<int> cells;
 std::optional<ObservabilityProof> observation_proof{};
};
inline uint64_t sortedRegionIdentity(const std::vector<int> & cells)
{
 uint64_t id=mapHashSeed();
 for(int cell:cells)mapHashMix(id,cell);
 return id;
}
inline uint64_t proofRegionMapDigest(
 const PairedFloorMap & pair,const ResidualRegion & region,const ObservabilityModel & model,double max_step)
{
 const OccupancyGrid2d grid(pair.floor);
 MapDependency box{region.id,INFINITY,INFINITY,-INFINITY,-INFINITY,0,0};
 for(int cell:region.cells) {
  const auto [x,y]=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
  box.min_x=std::min(box.min_x,x);box.max_x=std::max(box.max_x,x);
  box.min_y=std::min(box.min_y,y);box.max_y=std::max(box.max_y,y);
 }
 const double voxel=pair.tree->getResolution();
 const double pad=std::max(model.body_height,2*model.collision_radius)+model.collision_radius+5*voxel;
 box.min_x-=pad;box.max_x+=pad;box.min_y-=pad;box.max_y+=pad;
 const double floor=pair.floor->info.origin.position.z;
 return observedVolumeDigest(*pair.tree,box,floor-2*model.support_probe-pad-2*max_step,
   floor+model.targetHeight()+pad+2*max_step);
}
struct ResidualAudit {
 uint64_t fingerprint{0},epoch{0};bool complete{true};
 AuditMapEvidence map_evidence;size_t reused_regions{0};uint64_t support_context{0};
 std::pair<double,double> start{0,0};
 double remaining{0},closed{0},deferred{0},pending{0},transition{0},unobservable{0};
 uint64_t transition_hash{0},runtime_hash{0};
 ObservabilityModel proof_model;
 std::optional<FloorIngressModel> ingress_model;
 double verification_deferred{0};
 size_t sites{0},projection_pending{0};std::vector<ResidualRegion> regions;
 std::optional<std::pair<double,double>> reference,view;
 CompletionStatus status() const {
  if(!std::isfinite(remaining) || remaining<0 || closed!=0 ||
     std::abs(remaining-deferred-pending-transition-unobservable)>1e-4)return CompletionStatus::ERROR;
  if(!complete || pending>0 || projection_pending>0)return CompletionStatus::INCOMPLETE;
  double total=0,verified_unobservable=0;bool blocked=false;
  for(const auto & region:regions) {
   if(!std::isfinite(region.area) || region.area<=0)return CompletionStatus::ERROR;
   total+=region.area;
   if(region.state=="verification_deferred" || region.state=="observed_no_gain" ||
      region.state=="undetermined" || region.state=="unverified" || region.state=="actionable" || region.state=="occluded" ||
      region.state=="support_unverified" || region.state=="map_insufficient" || region.state=="outside_fov" || region.state=="navigation_failed")return CompletionStatus::INCOMPLETE;
   if(region.state=="verified_inaccessible" &&
      (!ingress_model || !ingress_model->valid() || region.cells.empty()))return CompletionStatus::ERROR;
   if(region.state=="verified_unobservable") {
    if(!proof_model.valid() || !region.observation_proof || !region.observation_proof->digest ||
       !region.observation_proof->unknown_voxels || region.cells.empty())return CompletionStatus::ERROR;
    verified_unobservable+=region.area;
   }
   if(region.state=="no_route" || region.state=="no_known_access" ||
      region.state=="blocked_navigation" || region.state=="blocked_support")blocked=true;
   else if(region.state!="verified_enclosed" && region.state!="transition" && region.state!="verified_unobservable" &&
      region.state!="verified_inaccessible")return CompletionStatus::ERROR;
  }
  if(std::abs(total-remaining)>1e-4 || std::abs(verified_unobservable-unobservable)>1e-4)return CompletionStatus::ERROR;
  if(blocked)return CompletionStatus::BLOCKED;
  return remaining==0?CompletionStatus::VERIFIED_COMPLETE:CompletionStatus::VERIFIED_WITH_RESIDUALS;
 }
 bool handoff() const {
  auto s=status();return s==CompletionStatus::VERIFIED_COMPLETE || s==CompletionStatus::VERIFIED_WITH_RESIDUALS;
 }
 std::string records() const {
  std::ostringstream s;s<<std::setprecision(10);
  for(size_t i=0;i<regions.size();++i) {
   if(i) {s<<",";}
   s<<regions[i].id<<":"<<regions[i].area<<":"<<regions[i].state;
   if(regions[i].observation_proof)s<<":"<<regions[i].observation_proof->digest;
  }return s.str();
 }
};
inline uint64_t residualMapFingerprint(const OccupancyGrid2d & m) {
 uint64_t hash=1469598103934665603ULL;
 auto mix=[&](uint64_t v){hash=(hash^v)*1099511628211ULL;};
 mix(m.getSizeX());mix(m.getSizeY());
 mix(std::llround(m.map().info.resolution*1e6));
 mix(std::llround(m.map().info.origin.position.x*1e4));
 mix(std::llround(m.map().info.origin.position.y*1e4));
 mix(std::llround(m.map().info.origin.position.z*1e4));
 for(auto v:m.map().data)mix(v<0?0:v>=65?2:1);
 return hash;
}
struct ResidualLayout {
 struct Work {
  ResidualRegion region;std::vector<int> frontier;bool stair;int proof;
  bool projection_only{false};
 };
 bool complete{true},projection_complete{true};
 double remaining{0};std::vector<Work> work;std::vector<int> reachable;
};
inline ResidualLayout extractResidualLayout(
 const OccupancyGrid2d & map,std::pair<double,double> robot,
 const ExplorationBoundaryPolygon & boundary,double margin,
 std::chrono::steady_clock::time_point deadline,
 const std::function<bool(int,int)> & transition_cell={},
 const std::function<int(int,int)> & runtime_cell={},bool verified_spatial_start=false) {
 ResidualLayout out;
 const int w=map.getSizeX(),h=map.getSizeY();const double area=map.map().info.resolution*map.map().info.resolution;
 auto valid=[&](int x,int y){return x>=0 && y>=0 && x<w && y<h;};
 auto timed=[&](){return std::chrono::steady_clock::now()>=deadline;};
 std::vector<uint8_t> reach(w*h,0),seen(w*h,0);
 int sx,sy;
 if(!map.worldToMapNoThrow(robot.first,robot.second,sx,sy) ||
    (map.getCost(sx,sy)!=0 && !verified_spatial_start) || !is_inside_exploration_boundary(robot,boundary,margin)) {out.complete=false;return out;}
 // A verified spatial stance can project into an occupied or unknown cell.
 // Keep the raw inventory and skip the fast 2D flood from such a stance.
 std::vector<int> queue;
 if(map.getCost(sx,sy)==0){queue.push_back(sy*w+sx);reach[sy*w+sx]=1;}
 const std::pair<int,int> cardinal[]={{1,0},{-1,0},{0,1},{0,-1}};
 for(size_t head=0;head<queue.size();++head) {
  if(timed()){out.complete=false;return out;}
  int x=queue[head]%w,y=queue[head]/w;
  for(auto d:cardinal) {
   int nx=x+d.first,ny=y+d.second;
   if(valid(nx,ny) && !reach[ny*w+nx] && map.getCost(nx,ny)==0 &&
      boundary_return_step(map.mapToWorld(x,y),map.mapToWorld(nx,ny),boundary,0)) {
    reach[ny*w+nx]=1;queue.push_back(ny*w+nx);
   }
  }
 }

 for(int start=0;start<w*h;++start) {
  if(timed()){out.complete=false;return out;}
  int x=start%w,y=start/w;
  if(map.getCost(x,y)>=0 || !is_inside_exploration_boundary(map.mapToWorld(x,y),boundary,margin))continue;
  out.remaining+=area;

  if(seen[start])continue;
  const bool stair=transition_cell && transition_cell(x,y);
  const int proof=stair?0:(runtime_cell?runtime_cell(x,y):0);
  std::vector<int> component{start};seen[start]=1;
  for(size_t head=0;head<component.size();++head) {
   int cx=component[head]%w,cy=component[head]/w;
   for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
    int nx=cx+dx,ny=cy+dy;
    if(valid(nx,ny) && !seen[ny*w+nx] && map.getCost(nx,ny)<0 &&
       bool(transition_cell && transition_cell(nx,ny))==stair &&
       (stair?0:(runtime_cell?runtime_cell(nx,ny):0))==proof &&
       is_inside_exploration_boundary(map.mapToWorld(nx,ny),boundary,margin)) {
     seen[ny*w+nx]=1;component.push_back(ny*w+nx);
    }
   }
  }
  std::sort(component.begin(),component.end());
  ResidualRegion region;region.id=sortedRegionIdentity(component);region.area=component.size()*area;
  region.cells=component;
  std::vector<int> frontier;
  for(int i:component) {
   for(auto d:cardinal)if(valid(i%w+d.first,i/w+d.second) && reach[(i/w+d.second)*w+i%w+d.first]) {
    frontier.push_back(i);break;
   }
  }
  if(frontier.empty())frontier=component;
  out.work.push_back({region,std::move(frontier),stair,proof});
 }
 out.reachable=std::move(queue);return out;
}
inline auto residualStanceOffsets(double offset)
{
 return std::array<std::pair<double,double>,5>{{{0.,0.},{-offset,-offset},
   {-offset,offset},{offset,-offset},{offset,offset}}};
}

// Known-free islands disconnected in 2D can still contain unobserved body
// space. Only probe cells near a projected obstacle or in an isolated
// known-free component. The extra tasks never alter the raw floor grid.
inline bool appendProjectionObservationTasks(ResidualLayout & layout,const PairedFloorMap & pair,
 const FloorIngress & ingress,const go2_surface_3d_planner::SurfaceSearchConfig & model,
 const ExplorationBoundaryPolygon & boundary,double margin,
 std::chrono::steady_clock::time_point deadline,const std::function<bool(int)> & terminated={})
{
 using namespace go2_surface_3d_planner;
 const OccupancyGrid2d grid(pair.floor);
 const int width=grid.getSizeX(),height=grid.getSizeY();
 const auto & data=pair.floor->data;
 if(ingress.complete && ingress.possible.size()!=data.size())return false;
 std::vector<bool> reached(data.size(),false),needs_view(data.size(),false);
 for(int cell:layout.reachable)reached[cell]=true;
 const double floor=pair.floor->info.origin.position.z;
 const double voxel=pair.tree->getResolution();
 const double offset=std::min(double(grid.map().info.resolution),voxel)*.25;
 const double height_range=std::max(model.max_step_height,model.snap_vertical_range);
 const auto near_free=[&](int x,int y) {
  for(const auto & [dx,dy]:std::array<std::pair<int,int>,4>{{{1,0},{-1,0},{0,1},{0,-1}}}) {
   const int nx=x+dx,ny=y+dy;
   if(nx>=0 && ny>=0 && nx<width && ny<height && data[ny*width+nx]==0)return true;
  }
  return false;
 };
 for(size_t i=0;i<data.size();++i) {
   if(std::chrono::steady_clock::now()>=deadline)return false;
   const int x=i%width,y=i/width;
   if(data[i]<0 || (terminated && terminated(i)) || (ingress.complete && !ingress.possible[i]) ||
      (data[i]==0?reached[i]:!near_free(x,y)))continue;
   const auto xy=grid.mapToWorld(x,y);
   if(!is_inside_exploration_boundary(xy,boundary,margin))continue;
   // Inventory records incomplete observed columns independently of heading
   // or route checks. A wall face with no observed landing is not a task.
   for(const auto & [dx,dy]:residualStanceOffsets(offset)) {
    for(double z=floor-height_range+.5*voxel;z<=floor+height_range;z+=voxel) {
     if(std::chrono::steady_clock::now()>=deadline)return false;
     const auto support=pair.tree->search(xy.first+dx,xy.second+dy,z);
     if(!support || !pair.tree->isNodeOccupied(support))continue;
     const auto above=pair.tree->search(xy.first+dx,xy.second+dy,z+voxel);
     if((data[i]>0 && !above) || (above && pair.tree->isNodeOccupied(above)))continue;
     bool solid=false,unknown=false;
     for(double body=z+model.body_bottom+voxel;body<z+model.body_height;body+=voxel) {
      const auto sample=pair.tree->search(xy.first+dx,xy.second+dy,body);
      unknown|=!sample;
      solid|=sample && pair.tree->isNodeOccupied(sample);
     }
     if(unknown && !solid) {
       // A ray gap at the edge of a wall is not a second landing when
       // every XY and yaw on this observed support collides. Never use
       // failed viewpoint sampling or absence of data as this proof.
       const double half=.5*grid.map().info.resolution;
       octomap::OcTreeKey key;
       if(ingress.complete && data[i]>0 &&
          pair.tree->coordToKeyChecked(xy.first+dx,xy.second+dy,z,key)) {
         const double top=pair.tree->keyToCoord(key).z()+.5*voxel;
         if(solidIngressSection(*pair.tree,floorIngressModel(model),xy.first,xy.second,
                                half,half,top-.5*voxel,top+.5*voxel))continue;
       }
       needs_view[i]=true;break;
     }
    }
    if(needs_view[i])break;
   }
 }
 const double area=grid.map().info.resolution*grid.map().info.resolution;
 for(size_t i=0;i<needs_view.size();++i) {
  if(std::chrono::steady_clock::now()>=deadline)return false;
  if(!needs_view[i])continue;
  std::vector<int> cells{int(i)};
  needs_view[i]=false;
  for(size_t k=0;k<cells.size();++k) {
   if(std::chrono::steady_clock::now()>=deadline)return false;
   const int x=cells[k]%width,y=cells[k]/width;
   for(int ny=std::max(0,y-1);ny<=std::min(height-1,y+1);++ny) {
    for(int nx=std::max(0,x-1);nx<=std::min(width-1,x+1);++nx) {
     const int next=ny*width+nx;
     if(needs_view[next]){needs_view[next]=false;cells.push_back(next);}
    }
   }
  }
  std::sort(cells.begin(),cells.end());
  auto id=sortedRegionIdentity(cells);mapHashMix(id,0x50524f4aULL);
  ResidualRegion region{id,cells.size()*area,"unverified",cells};
  layout.work.push_back({std::move(region),std::move(cells),false,0,true});
 }
 return true;
}

// Keep the raw 2D unknown inventory intact. Observations target possible
// entrances along its boundary; interior targets are only a legacy fallback.
inline void classifyResidualIngress(ResidualLayout & layout,const OccupancyGrid2d & grid,
 const FloorIngress & ingress,
 const std::function<bool(const std::vector<int> &)> & refine={})
{
 const int width=grid.getSizeX(),height=grid.getSizeY();
 for(auto & work:layout.work) {
  if(work.stair || work.region.state=="verified_inaccessible" || work.region.state=="provisional_inaccessible")continue;
  if(ingress.excludes(work.region.cells) || (refine && refine(work.region.cells))) {
   work.region.state="verified_inaccessible";
   work.frontier.clear();
   continue;
  }
  work.frontier.clear();
  for(int cell:work.region.cells) {
   if(ingress.complete && !ingress.possible[cell])continue;
   const int x=cell%width,y=cell/width;
   for(const auto & [dx,dy]:std::array<std::pair<int,int>,4>{{{1,0},{-1,0},{0,1},{0,-1}}}) {
    const int nx=x+dx,ny=y+dy;
    if(nx<0 || nx>=width || ny<0 || ny>=height || grid.getCost(nx,ny)<0)continue;
    const int neighbour=ny*width+nx;
    // An unconfirmed projection (e.g. a return above the body) remains a
    // potential entrance until observed geometry actually rules it out.
    if(!ingress.complete || ingress.possible[neighbour]) {
     work.frontier.push_back(cell);
     break;
    }
   }
  }
 }
}

// Audit is exhaustive over the currently known-free floor-grid observation
// lattice and its connected boundary cells. It is a current-capability report,
// never proof that raw unknowns are occupied or permanently unreachable.
// can_observe: 1=admissible viewpoint exists, 0=geometrically rejected,
// -2=complete route search rejected, -1=uncertain/budget exceeded.
// Incomplete searches must never certify a region as inaccessible.
inline ResidualAudit auditResidualRegions(
 const OccupancyGrid2d & map,std::pair<double,double> robot,
 const ExplorationBoundaryPolygon & boundary,double margin,
 const std::function<bool(int,int)> & excluded,
 const std::function<int(std::pair<double,double>,std::pair<double,double>)> & can_observe,
 std::chrono::steady_clock::time_point deadline,
 const std::function<bool(int,int)> & transition_cell={},
 const std::function<int(int,int)> & runtime_cell={},
 const std::function<bool(const ResidualRegion &)> & reuse_occluded={},
 const std::function<bool(const ResidualRegion &)> & enclosed={},
 const FloorIngress * ingress=nullptr,const FloorIngressModel * ingress_model=nullptr) {
 ResidualAudit out;out.fingerprint=residualMapFingerprint(map);(void)excluded;
 const int w=map.getSizeX();
 auto layout=extractResidualLayout(map,robot,boundary,margin,deadline,transition_cell,runtime_cell);
 out.remaining=layout.remaining;if(!layout.complete){out.complete=false;return out;}
 if(ingress && ingress_model) {
  classifyResidualIngress(layout,map,*ingress);out.ingress_model=*ingress_model;
 }
 auto work=layout.work;
 const auto & queue=layout.reachable;
 auto timed=[&](){return std::chrono::steady_clock::now()>=deadline;};
 // Inspect large unexplored regions before spending the budget on tiny slivers.
 // A handoff still requires completion of every region.
 std::stable_sort(work.begin(),work.end(),[](const auto & a,const auto & b){return a.region.area>b.region.area;});
 for(auto & item:work) {
  auto region=item.region;const auto & frontier=item.frontier;
  if(timed()){out.complete=false;return out;}
  if(item.stair) {
    region.state="transition";out.transition+=region.area;out.regions.push_back(region);continue;
  }
  if(region.state=="verified_inaccessible") {
   out.deferred+=region.area;out.regions.push_back(region);continue;
  }
  if(!ingress && enclosed && enclosed(region)) {
    region.state="verified_enclosed";out.deferred+=region.area;out.regions.push_back(region);continue;
  }
  // Reuse only exact regional map dependencies from a previously complete 3D
  // occlusion audit. Runtime no-gain/deferred evidence is never a substitute.
  if(!ingress && reuse_occluded && reuse_occluded(region)) {
    region.state="occluded";out.deferred+=region.area;out.regions.push_back(region);++out.reused_regions;continue;
  }
  // Runtime evidence never skips visibility/support/route validation.
  bool opportunity=false,uncertain=false,route_rejected=false;
  size_t tested=0;
  for(int i:frontier) {
   auto target=map.mapToWorld(i%w,i/w);
   for(int cell:queue) {
    auto view=map.mapToWorld(cell%w,cell/w);
    double distance=std::hypot(view.first-target.first,view.second-target.second);
    if(distance<.1 || distance>4.)continue;
    if(timed()){out.complete=false;uncertain=true;break;}
    ++out.sites;++tested;int result=can_observe(view,target);
    if(result==-2){route_rejected=true;continue;}
    if(result<0){uncertain=true;continue;}
    if(result>0){opportunity=true;if(!out.reference){out.reference=target;out.view=view;}break;}
   }
   if(opportunity || timed())break;
  }
  if(opportunity)uncertain=false;
  if(uncertain)out.complete=false;
  region.state=uncertain?"undetermined":opportunity?"actionable":
    tested==0?"no_known_access":route_rejected?"no_route":"occluded";
  if(opportunity || uncertain)out.pending+=region.area;else out.deferred+=region.area;
  out.regions.push_back(region);

 }
 return out;
}
inline bool canReuseOccludedRegion(const ResidualAudit & old,const ResidualRegion & region,
 const PairedFloorMap & pair,double start_x,double start_y,uint64_t support_context,
 uint64_t transition_hash,uint64_t runtime_hash) {
 if(old.support_context!=support_context || old.runtime_hash!=runtime_hash || old.transition_hash!=transition_hash ||
    old.map_evidence.schema!=floorSchemaDigest(*pair.floor) ||
    old.map_evidence.version.octomap_generation>pair.version.octomap_generation ||
    old.map_evidence.version.floor_map_generation>pair.version.floor_map_generation)return false;
 const auto previous=std::find_if(old.regions.begin(),old.regions.end(),
   [&](const auto & r){return r.id==region.id && r.state=="occluded" && r.cells==region.cells;});
 if(previous==old.regions.end())return false;
 auto e=old.map_evidence;e.start_x=start_x;e.start_y=start_y;
 const auto d=std::find_if(e.dependencies.begin(),e.dependencies.end(),[&](const auto & d){return d.region==region.id;});
 const auto start=std::find_if(e.dependencies.begin(),e.dependencies.end(),[](const auto & d){return d.region==0;});
 return start!=e.dependencies.end() && dependencyUnchanged(*start,e,pair) &&
   d!=e.dependencies.end() && dependencyUnchanged(*d,e,pair);
}
// Record conservative dependencies for every independently reusable region.
// Negative/unfinished route searches may inspect the whole floor; do not claim
// their dependencies are local. Occlusion-only proofs depend on the 4m view
// lattice plus sensor/support/body margins, and on reachable-view membership.
inline void sealResidualAudit(ResidualAudit & audit,const PairedFloorMap & pair,
 const ExplorationBoundaryPolygon & boundary,double margin,double padding) {
 audit.map_evidence=beginMapEvidence(pair,audit.start.first,audit.start.second,boundary,margin);
 auto & e=audit.map_evidence;
 // estimateSupportPlane reads a 4m neighbourhood at the measured start.
 const double start_radius=4.+padding;
 sealDependency(e,{0,e.start_x-start_radius,e.start_y-start_radius,e.start_x+start_radius,e.start_y+start_radius,0,0},pair);
 OccupancyGrid2d grid(*pair.floor);
 for(const auto & region:audit.regions) {
  if(region.cells.empty())continue;
  MapDependency d;d.region=region.id;d.min_x=d.min_y=INFINITY;d.max_x=d.max_y=-INFINITY;
  for(int i:region.cells){auto p=grid.mapToWorld(i%grid.getSizeX(),i/grid.getSizeX());
   d.min_x=std::min(d.min_x,p.first);d.min_y=std::min(d.min_y,p.second);
   d.max_x=std::max(d.max_x,p.first);d.max_y=std::max(d.max_y,p.second);}
  if(region.state!="occluded" && region.state!="verified_enclosed" && region.state!="transition" && region.state!="verified_unobservable" && region.state!="verified_inaccessible") {
   double lo_x,lo_y,lo_z,hi_x,hi_y,hi_z;pair.tree->getMetricMin(lo_x,lo_y,lo_z);pair.tree->getMetricMax(hi_x,hi_y,hi_z);
   d.min_x=std::min(d.min_x,lo_x);d.min_y=std::min(d.min_y,lo_y);
   d.max_x=std::max(d.max_x,hi_x);d.max_y=std::max(d.max_y,hi_y);
  }
  d.min_x-=4.+padding;d.min_y-=4.+padding;d.max_x+=4.+padding;d.max_y+=4.+padding;
  sealDependency(e,d,pair);
 }
}
// Exact ray test for one residual boundary cell; no 256-cell truncation.
// A known-free endpoint can still contain an unknown half-voxel on the ray.
inline bool auditCellVisible(const octomap::OcTree & tree,go2_surface_3d_planner::SurfacePoint view,
 std::pair<double,double> target,double floor,const VisibilitySensor & sensor) {
 double cy=std::cos(view.yaw),sy=std::sin(view.yaw);
 double ox=view.x+cy*sensor.x-sy*sensor.y,oy=view.y+sy*sensor.x+cy*sensor.y,oz=view.z+sensor.z;
 for(double height:{-.10,-.025,.02,.10}) {
  double tz=floor+height,wx=target.first-ox,wy=target.second-oy,wz=tz-oz;
  double range=std::sqrt(wx*wx+wy*wy+wz*wz);if(range<.1 || range>4.)continue;
  double bx=cy*wx+sy*wy,by=-sy*wx+cy*wy,bz=wz;
  double ux=-sensor.qx,uy=-sensor.qy,uz=-sensor.qz,qw=sensor.qw;
  double cx=uy*bz-uz*by,cyp=uz*bx-ux*bz,cz=ux*by-uy*bx;
  double lx=bx+2*(qw*cx+uy*cz-uz*cyp),ly=by+2*(qw*cyp+uz*cx-ux*cz),lz=bz+2*(qw*cz+ux*cyp-uy*cx);
  double pitch=std::atan2(lz,std::hypot(lx,ly));
  if(pitch<sensor.min_pitch || pitch>sensor.max_pitch)continue;
  auto endpoint=tree.search(target.first,target.second,tz);
  if(endpoint && tree.isNodeOccupied(endpoint))continue;
  thread_local octomap::KeyRay ray;if(!tree.computeRayKeys(octomap::point3d(ox,oy,oz),
     octomap::point3d(target.first,target.second,tz),ray))continue;
  bool blocked=false,potential=false;
  for(auto key:ray) {
   auto node=tree.search(key);if(node && tree.isNodeOccupied(node)){blocked=true;break;}
   auto p=tree.keyToCoord(key);
   if(!node && std::abs(p.x()-target.first)<=.05 && std::abs(p.y()-target.second)<=.05)potential=true;
  }
  auto node=tree.search(target.first,target.second,tz);
  if(node && tree.isNodeOccupied(node))blocked=true;
  if(!node)potential=true;
  if(!blocked && potential)return true;
 }
 return false;
}
struct AuditRouteCache {
 using Key=std::tuple<long long,long long,int>;
 std::map<Key,int> routes;
 std::map<Key,std::optional<go2_surface_3d_planner::SurfacePoint>> stances;
};
inline int auditAdmissibleView(const octomap::OcTree & tree,
 go2_surface_3d_planner::SurfaceSearchConfig config,
 std::pair<double,double> view,std::pair<double,double> target,double floor,
 const VisibilitySensor & sensor,std::chrono::steady_clock::time_point deadline,
 const std::optional<go2_surface_3d_planner::SurfacePoint> & start=std::nullopt,
 AuditRouteCache * cache=nullptr,double route_budget=.5) {
 using namespace go2_surface_3d_planner;
 config.snap_radius=0;config.clearance_margin=std::max(.01,config.narrow_clearance_margin);
 config.preferred_clearance=.01;config.search_deadline=deadline;
 SurfaceGraph graph(tree,config);bool uncertain=false,route_rejected=false;
 // A centred sensor with only mounting yaw has identical ray origins and
 // vertical FOV for every body yaw. Reject occlusion once, not yaw_bins times.
 const bool yaw_invariant=std::hypot(sensor.x,sensor.y)<1e-9 &&
   std::hypot(sensor.qx,sensor.qy)<1e-9;
 bool shared_potential=false;
 if(yaw_invariant) {
   for(double dz:{-.1,0.,.1})if(auditCellVisible(tree,{view.first,view.second,floor+dz,0},target,floor,sensor)){
     shared_potential=true;break;
   }
   if(!shared_potential)return 0;
 }
 for(int k=0;k<config.yaw_bins;++k) {
  if(std::chrono::steady_clock::now()>=deadline)return -1;
  double yaw=k*2*M_PI/config.yaw_bins;
  const auto key=std::make_tuple(std::llround(view.first*1e4),std::llround(view.second*1e4),k);
  if(cache && cache->stances.count(key) && !cache->stances.at(key))continue;
  // Fast occlusion screening over the flat-floor height uncertainty band.
  bool potential=shared_potential;
  if(!yaw_invariant)for(double dz:{-.1,0.,.1})if(auditCellVisible(tree,{view.first,view.second,floor+dz,yaw},target,floor,sensor)){potential=true;break;}
  if(!potential)continue;
  try {
   auto stance=(cache && cache->stances.count(key))?cache->stances.at(key):
     graph.snapToSurface({view.first,view.second,floor,yaw});
   if(cache)cache->stances[key]=stance;
   if(stance && auditCellVisible(tree,*stance,target,floor,sensor)) {
     if(!start)return 1;
     auto origin=graph.snapToSurface(*start);if(!origin)return -1;
     if(cache && cache->routes.count(key)) {
       if(cache->routes.at(key)>0)return 1;
       if(cache->routes.at(key)<0){uncertain=true;continue;}
       route_rejected=true;continue;
     }
     auto attempt=config;
     attempt.search_deadline=std::min(deadline,std::chrono::steady_clock::now()+
       std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(route_budget)));
     // Try the configured lattice first; any returned path still has full
     // swept-body validation. Refine an empty completed search before rejecting.
     auto path=SurfaceGraph(tree,attempt).plan(*origin,*stance);
     if(path.empty() && attempt.xy_resolution>tree.getResolution()*.5) {
       attempt.xy_resolution=tree.getResolution()*.5;
       path=SurfaceGraph(tree,attempt).plan(*origin,*stance);
     }
     if(cache)cache->routes[key]=path.empty()?0:1;
     if(!path.empty())return 1;
     route_rejected=true;
   }
   }catch(const SurfaceSearchTimeout &){
    if(cache)cache->routes[key]=-1;
    return -1; // Do not spend another full route budget on each heading.
  }
 }
 return uncertain?-1:route_rejected?-2:0;
}
class ResidualAuditStability {
public:
 void reset(){hash_=0;records_.clear();samples_=0;since_=0;stamp_=-1;last_now_=-1;}
 bool observe(const ResidualAudit & audit,double now,int64_t stamp) {
  if(!audit.handoff()){reset();return false;}
  auto records=audit.records()+":"+std::to_string(audit.transition_hash)+":"+std::to_string(audit.runtime_hash);
  const auto fingerprint=audit.map_evidence.present()?audit.map_evidence.stableDigest():audit.fingerprint;
  if(hash_!=fingerprint || records_!=records || now<last_now_) {
   reset();hash_=fingerprint;records_=records;since_=now;
  }
  if(stamp>stamp_){++samples_;stamp_=stamp;}
  last_now_=now;return samples_>=3 && now-since_>=10.;
 }
 unsigned samples()const{return samples_;}
 double seconds(double now)const{return std::max(0.,now-since_);}
private:
 uint64_t hash_{0};std::string records_;unsigned samples_{0};double since_{0},last_now_{-1};int64_t stamp_{-1};
};

}
