#pragma once

#include "frontier_exploration_ros2/residual_region_audit.hpp"
#include "frontier_exploration_ros2/floor_termination.hpp"

#include "frontier_exploration_ros2/floor_ingress_diagnostics.hpp"
#include <sstream>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <thread>

namespace frontier_exploration_ros2
{

// Changes to log odds or publication counters alone do not alter a geometric
// proof. Keep complete vertical columns since a connected height band can grow.
inline uint64_t floorInventoryGeometry(const PairedFloorMap & pair,const FloorIngressModel & model)
{
  const auto & info=pair.floor->info;
  const double padding=model.radius+std::abs(model.offset)+2*pair.tree->getResolution();
  const double x=info.origin.position.x,y=info.origin.position.y;
  return regionalOctomapDigest(*pair.tree,{0,x-padding,y-padding,
    x+info.width*info.resolution+padding,y+info.height*info.resolution+padding});
}

// Scheduling only. Include all unknown entrances plus the entire input
// domain of projection candidates (even a currently disconnected free island).
// A remote opening that changes approach membership changes this key too.
inline uint64_t runtimeInventoryGeometry(const PairedFloorMap & pair,
  std::pair<double,double> start,const FloorIngressModel & model,
  const ExplorationBoundaryPolygon & boundary,double margin)
{
  const auto & f=*pair.floor;
  const OccupancyGrid2d grid(pair.floor);
  const int w=f.info.width,h=f.info.height;
  const double r=f.info.resolution,v=pair.tree->getResolution();
  const auto evidence=beginMapEvidence(pair,start.first,start.second,boundary,margin);
  const auto reach=auditReachability(grid,evidence);
  uint64_t key=evidence.schema;
  mapHashMix(key,evidence.unknowns);mapHashMix(key,pair.version.floor_digest);
  mapHashDouble(key,v);
  for(double a:{model.radius,model.offset,model.bottom,model.height,model.step,model.support_probe,margin})
    mapHashDouble(key,a);
  const int pad=std::ceil((model.radius+std::abs(model.offset)+2*v)/r);
  // Integral image for testing coarse OctoMap leaves against the union
  // of padded target columns without a tree traversal per region.
  std::vector<int> acc((w+1)*(h+1));
  auto at=[&](int x,int y)->int & {return acc[y*(w+1)+x];};
  auto count=[&](int l,int b,int u,int t) {
    l=std::clamp(l-pad,0,w);b=std::clamp(b-pad,0,h);
    u=std::clamp(u+pad,0,w);t=std::clamp(t+pad,0,h);
    return at(u,t)-at(l,t)-at(u,b)+at(l,b);
  };
  for(int y=0;y<h;++y)for(int x=0;x<w;++x) {
    const int i=y*w+x;
    const bool target=f.data[i]<0 || (f.data[i]==0?!reach[i]:
      ((x && !f.data[i-1]) || (x+1<w && !f.data[i+1]) ||
       (y && !f.data[i-w]) || (y+1<h && !f.data[i+w])));
    at(x+1,y+1)=at(x+1,y)+at(x,y+1)-at(x,y)+
      int(target && is_inside_exploration_boundary(grid.mapToWorld(x,y),boundary,margin));
  }
  for(int y=0;y<h;++y)for(int x=0;x<w;++x)if(count(x,y,x+1,y+1)) {
    int i=y*w+x;
    mapHashMix(key,i);mapHashMix(key,uint8_t(f.data[i]));mapHashMix(key,reach[i]);
  }
  for(auto it=pair.tree->begin_leafs();it!=pair.tree->end_leafs();++it) {
    const double half=.5*it.getSize();
    // Runtime cares about support, body clearance and visibility at this
    // floor. Upper-storey changes still invalidate the exact audit binding.
    const double z=it.getZ()-f.info.origin.position.z;
    if(z-half>std::max(1.2,model.height+2*model.step+2*v) ||
       z+half< -std::max(.6,model.support_probe+2*model.step+2*v))continue;
    const double x=it.getX()-f.info.origin.position.x,y=it.getY()-f.info.origin.position.y;
    if(!count(std::floor((x-half)/r),std::floor((y-half)/r),
              std::ceil((x+half)/r),std::ceil((y+half)/r)))continue;
    for(int d=0;d<3;++d)mapHashMix(key,it.getKey()[d]);
    mapHashMix(key,it.getDepth());mapHashMix(key,pair.tree->isNodeOccupied(*it)?2:1);
  }
  return key;
}

using FloorInventoryRefinements=std::map<uint64_t,bool>;

struct BindingCell {
  int index,cost,reachable,owner,mask;
  const char * change(const BindingCell & now) const {
    if(index!=now.index)return "membership";
    if(cost!=now.cost)return "floor_state";
    if(reachable!=now.reachable)return "reachable";
    if(owner!=now.owner)return "ownership";
    if(mask!=now.mask)return "transition_mask";
    return nullptr;
  }
};
using BindingRows=std::map<uint64_t,std::vector<BindingCell>>;
struct BindingChange {int cell{-1};const char * field{"schema_or_model"};};
inline BindingChange bindingChange(const BindingRows & before,const BindingRows & after,uint64_t id) {
  const auto a=before.find(id),b=after.find(id);
  if(a==before.end() || b==after.end())return {-1,"missing_key"};
  const auto & x=a->second;const auto & y=b->second;
  for(size_t i=0;i<std::min(x.size(),y.size());++i)
    if(auto field=x[i].change(y[i]))return {x[i].index,field};
  if(x.size()!=y.size())return {-1,"membership"};
  return {};
}

struct FloorInventory
{
  ResidualLayout layout;
  uint64_t key{0};
  uint64_t epoch{0};
  std::pair<double,double> origin{};
  MapVersion source;
  // Scope only. A local match can never promote a worker to Exact.
  uint64_t runtime_key{0};
  BindingRows binding_cells;
  std::map<uint64_t,uint64_t> regional_keys; // scheduling only
  std::map<uint64_t,uint64_t> witness_keys;  // measured geometry for provisional evidence
  uint64_t discovery_key{0};
  MapVersion runtime_version;
  double stamp{0.};
  FloorInventoryRefinements refinements;
  std::shared_ptr<const PairedFloorMap> witness;
};

inline ResidualLayout extractFloorInventory(const PairedFloorMap & pair,
  std::pair<double,double> start,const ExplorationBoundaryPolygon & boundary,double margin,
  const nav_msgs::msg::OccupancyGrid * transition,const std::vector<int> & proofs,
  const FloorIngress & ingress,bool verified_spatial_start,std::chrono::steady_clock::time_point deadline)
{
  const OccupancyGrid2d grid(pair.floor);
  const bool transition_band=transition && verifiedTransitionBand(*transition,ingress);
  auto layout=extractResidualLayout(grid,start,boundary,margin,deadline,[&](int x,int y) {
    const int cell=y*grid.getSizeX()+x;
    return transition_band && transitionOwner(verifiedTransitionCell(*pair.floor,*transition,ingress,cell),proofs[cell]!=0);
  },[&](int x,int y) {return proofs[y*grid.getSizeX()+x];},verified_spatial_start);
  layout.projection_complete=false;
  if(!layout.complete)return layout;
  for(auto & work:layout.work)if(work.proof) {
    work.region.state=work.proof<0?"verified_inaccessible":"provisional_inaccessible";
    work.frontier.clear();
  }
  return layout;
}

// A seed outside a refinement crop cannot affect its answer. Reuse
// across pose jitter only when every potentially read seed is unchanged.
inline bool inventoryOriginCurrent(const FloorInventory & result,const PairedFloorMap & pair,
  const FloorIngressModel & model,std::pair<double,double> start)
{
  const auto & info=pair.floor->info;
  const double res=info.resolution;
  const auto locate=[&](const std::pair<double,double> & p) {
    return std::make_pair(int(std::floor(4*(p.first-info.origin.position.x)/res)),
      int(std::floor(4*(p.second-info.origin.position.y)/res)));
  };
  const auto a=locate(result.origin),b=locate(start);
  if(a==b)return true;
  if(a.first/4!=b.first/4 || a.second/4!=b.second/4)return false;
  if(result.refinements.empty())return true;
  const int pad=std::ceil((2*(model.radius+std::abs(model.offset))+pair.tree->getResolution())/res);
  for(const auto & w:result.layout.work) {
    if(w.stair || w.proof || w.projection_only)continue;
    int left=info.width,bottom=info.height,right=-1,top=-1;
    for(int cell:w.region.cells) {
      const int x=cell%info.width,y=cell/info.width;
      left=std::min(left,x);right=std::max(right,x);
      bottom=std::min(bottom,y);top=std::max(top,y);
    }
    if(b.first/4>=left-pad && b.first/4<=right+pad &&
       b.second/4>=bottom-pad && b.second/4<=top+pad)return false;
  }
  return true;
}

enum class InventoryUse {Miss, Runtime, Exact};
inline InventoryUse inventoryUse(const FloorInventory & cached,const PairedFloorMap & pair,
  const FloorIngressModel & model,std::pair<double,double> start,
  uint64_t epoch,uint64_t exact_key,uint64_t local_key)
{
  if(cached.epoch!=epoch || !cached.layout.complete || !cached.layout.projection_complete ||
     !monotonicallyCompatible(cached.source,pair.version) || cached.stamp>pair.source_stamp ||
     !monotonicallyCompatible(cached.runtime_version,pair.version))return InventoryUse::Miss;
  if(cached.source.source_digest==pair.version.source_digest &&
      cached.source.floor_digest==pair.version.floor_digest &&
      cached.key==exact_key && inventoryOriginCurrent(cached,pair,model,start))return InventoryUse::Exact;
  if(local_key && cached.runtime_key==local_key &&
     (!cached.regional_keys.empty() ||
      std::hypot(start.first-cached.origin.first,start.second-cached.origin.second)<=pair.floor->info.resolution))
    return InventoryUse::Runtime;
  return InventoryUse::Miss;
}

// Only the ingress of this component and its approach membership are
// dependencies of its scheduling row. Do not bind it to other components.
inline std::map<uint64_t,uint64_t> inventoryRegionKeys(const ResidualLayout & layout,
  const PairedFloorMap & pair,const FloorIngressModel & model,const std::vector<uint8_t> & reach,
  const nav_msgs::msg::OccupancyGrid * transition,const std::vector<int> & proofs,
  bool evidence=false,BindingRows * fields=nullptr)
{
  std::map<uint64_t,uint64_t> keys;
  const auto & info=pair.floor->info;
  const int width=info.width,height=info.height;
  const double r=info.resolution,v=pair.tree->getResolution(),z=info.origin.position.z;
  const int pad=std::ceil((model.radius+std::abs(model.offset)+2*v)/r);
  const auto & o=info.origin.position;
  auto base=floorSchemaDigest(*pair.floor);
  mapHashDouble(base,v);
  std::apply([&](auto... value){(mapHashDouble(base,value),...);},model.values());
  for(const auto & work:layout.work) {
    const auto & region=work.region;
    if(region.cells.empty())continue;
    int l=width,b=height,u=0,t=0;
    auto key=base;
    for(int i:region.cells) {
      mapHashMix(key,i);
      l=std::min(l,i%width);u=std::max(u,i%width);
      b=std::min(b,i/width);t=std::max(t,i/width);
    }
    // A queued row carries no permission to move or certify obstruction.
    // Bind the core and all incident faces, not perpendicular lidar rays
    // or the storage depth of an OctoMap leaf in the padded rectangle.
    if(!evidence) {
      mapHashMix(key,region.id);
      mapHashMix(key,work.proof);
      auto * row=fields?&(*fields)[region.id]:nullptr;
      const auto mix=[&](int i) {
        if(row)row->push_back({i,pair.floor->data[i],reach[i],proofs[i],transition?transition->data[i]:0});
        mapHashMix(key,i);mapHashMix(key,uint8_t(pair.floor->data[i]));
        mapHashMix(key,reach[i]);mapHashMix(key,proofs[i]);
        mapHashMix(key,transition?transition->data[i]:0);
      };
      for(int i:region.cells)mix(i);
      for(int i:ingressReviewEntrances(OccupancyGrid2d(pair.floor),region.cells))mix(i);
      for(int i:work.frontier)mix(i);
      keys.emplace(region.id,key);
      continue;
    }
    l=std::max(0,l-pad);u=std::min(width-1,u+pad);
    b=std::max(0,b-pad);t=std::min(height-1,t+pad);
    for(int y=b;y<=t;++y)for(int x=l;x<=u;++x) {
      const int i=y*width+x;
      mapHashMix(key,uint8_t(pair.floor->data[i]));mapHashMix(key,reach[i]);
      mapHashMix(key,proofs[i]);mapHashMix(key,transition?transition->data[i]:0);
    }
    const MapDependency box{region.id,o.x+l*r,o.y+b*r,o.x+(u+1)*r,o.y+(t+1)*r};
    const auto volume=observedVolumeDigest(*pair.tree,box,
      z-std::max(.6,model.support_probe+2*model.step+2*v),
      z+std::max(1.2,model.height+2*model.step+2*v));
    if(!volume)continue;
    mapHashMix(key,volume);
    keys.emplace(region.id,key);
  }
  return keys;
}

struct InventorySelection
{
  ResidualLayout layout;
  size_t pending{0};
  std::map<uint64_t,BindingChange> changes;
  std::map<int,const char *> pending_reviews;
  uint64_t digest{mapHashSeed()};
};

inline InventorySelection selectInventoryRegions(const FloorInventory & source,
  const PairedFloorMap & pair,const FloorIngressModel & model,std::pair<double,double> start,
  const ExplorationBoundaryPolygon & boundary,double margin,
  const nav_msgs::msg::OccupancyGrid * transition,const std::vector<int> & proofs)
{
  InventorySelection out;
  const auto reach=auditReachability(OccupancyGrid2d(pair.floor),
    beginMapEvidence(pair,start.first,start.second,boundary,margin));
  BindingRows fields;
  const auto keys=inventoryRegionKeys(source.layout,pair,model,reach,transition,proofs,false,&fields);
  ResidualLayout provisional;
  for(const auto & row:source.layout.work)
    if(!row.proof && row.region.state=="verified_inaccessible")provisional.work.push_back(row);
  const auto witnesses=inventoryRegionKeys(provisional,pair,model,reach,transition,proofs,true);
  for(size_t i=0;i<reach.size();++i)if(reach[i])out.layout.reachable.push_back(i);
  for(const auto & work:source.layout.work) {
    const auto id=work.region.id;
    const auto found=keys.find(id),old=source.regional_keys.find(id);
    if(old==source.regional_keys.end() || found==keys.end() || old->second!=found->second) {
      out.changes.emplace(id,bindingChange(source.binding_cells,fields,id));
      if(work.proof>0)out.pending_reviews[work.proof]=
        old==source.regional_keys.end()?"source_key_missing":
        found==keys.end()?"current_key_missing":"local_key_changed";
      ++out.pending;
      continue;
    }
    if(!work.proof && work.region.state=="verified_inaccessible") {
      const auto prior=source.witness_keys.find(id),current=witnesses.find(id);
      if(prior==source.witness_keys.end() || current==witnesses.end() ||
         prior->second!=current->second) {++out.pending;continue;}
    }
    mapHashMix(out.digest,id);mapHashMix(out.digest,found->second);
    out.layout.work.push_back(work);
  }
  // Projection enumeration finished on the source, but this filtered view
  // is never a complete audit even if every scheduling row was reusable.
  out.layout.complete=false;
  out.layout.projection_complete=source.layout.projection_complete;
  out.layout.remaining=source.layout.remaining;
  return out;
}

inline uint64_t floorRefinementKey(const PairedFloorMap & pair,const FloorIngressModel & model,
  const FloorIngress & ingress,const std::vector<int> & cells,std::pair<double,double> start)
{
  const auto & info=pair.floor->info;
  const auto width=info.width;
  const double res=info.resolution,voxel=pair.tree->getResolution();
  const double x=info.origin.position.x,y=info.origin.position.y;
  const double reach=model.radius+std::abs(model.offset);
  const double pad=(std::ceil((2*reach+voxel)/res)+1.)*res+reach+2*voxel;
  unsigned min_x=width,min_y=info.height,max_x=0,max_y=0;
  for(auto cell:cells) {
    min_x=std::min(min_x,cell%width);max_x=std::max(max_x,cell%width);
    min_y=std::min(min_y,cell/width);max_y=std::max(max_y,cell/width);
  }
  // Include all cells read by the existing crop proof, including support
  // and the head sample that can admit one more step in the height band.
  const octomap::point3d lo(x+min_x*res-pad,y+min_y*res-pad,
    ingress.low_feet-model.step-model.support_probe-4*voxel);
  const octomap::point3d hi(x+(max_x+1)*res+pad,y+(max_y+1)*res+pad,
    ingress.high_feet+model.step+model.height+voxel);
  auto hash=sortedRegionIdentity(cells);
  mapHashMix(hash,floorSchemaDigest(*pair.floor));
  mapHashDouble(hash,voxel);
  mapHashDouble(hash,ingress.low_feet);mapHashDouble(hash,ingress.high_feet);
  // Outside the crop every edge already seeds the optimistic search.
  // A different remote pose cannot change this certificate.
  const double left=x+std::max(0,int(min_x)-int(std::ceil((2*reach+voxel)/res)))*res;
  const double bottom=y+std::max(0,int(min_y)-int(std::ceil((2*reach+voxel)/res)))*res;
  const double right=x+std::min(double(width),max_x+1.+std::ceil((2*reach+voxel)/res))*res;
  const double top=y+std::min(double(info.height),max_y+1.+std::ceil((2*reach+voxel)/res))*res;
  const bool inside=start.first>=left && start.first<right && start.second>=bottom && start.second<top;
  mapHashMix(hash,inside);
  if(inside){
    mapHashMix(hash,std::floor(4*(start.first-left)/res));
    mapHashMix(hash,std::floor(4*(start.second-bottom)/res));
  }
  // Connectivity of a raised entry can change beyond the crop.
  for(const auto & p:ingress.raised) {
    const double d=reach+res+p.half;
    if(p.x+d<left || p.x-d>right || p.y+d<bottom || p.y-d>top)continue;
    for(double v:{p.x,p.y,p.top,p.half})mapHashDouble(hash,v);
  }
  std::apply([&](auto... value){(mapHashDouble(hash,value),...);},model.values());
  for(auto it=pair.tree->begin_leafs_bbx(lo,hi),end=pair.tree->end_leafs_bbx();it!=end;++it) {
    const auto & key=it.getKey();
    for(int axis=0;axis<3;++axis)mapHashMix(hash,key[axis]);
    mapHashMix(hash,it.getDepth());
    mapHashMix(hash,pair.tree->isNodeOccupied(*it)?2:1);
  }
  return hash;
}

inline FloorInventory buildFloorInventory(const PairedFloorMap & pair,
  std::pair<double,double> start,const go2_surface_3d_planner::SurfaceSearchConfig & config,
  const ExplorationBoundaryPolygon & boundary,double margin,
  const nav_msgs::msg::OccupancyGrid * transition,const std::vector<int> & proofs,
  bool verified_spatial_start,const rclcpp::Logger & logger,
  std::chrono::steady_clock::duration refinement_slice=std::chrono::seconds(5),
  const FloorInventoryRefinements & previous={},detail::StairStage stage=detail::StairStage::Isolation)
{
  using Clock=std::chrono::steady_clock;
  // Work on an immutable snapshot, off the executor. Wall-time allowances
  // describe scheduling/diagnostic budgets, not limits on geometric coverage.
  // Stop only at the existing geometric bounds. A refinement slice yields
  // between regions and resumes with every completed classification intact.
  const auto complete_pass=Clock::time_point::max();
  const auto begin=Clock::now();
  const auto report=[&](const char * phase,Clock::time_point from,double allowance) {
    const auto ms=std::chrono::duration<double,std::milli>(Clock::now()-from).count();
    RCLCPP_INFO(logger,"Floor inventory %s end generation=%lu elapsed_ms=%.2f budget_ms=%.0f",
      phase,pair.version.octomap_generation,ms,allowance);
  };
  RCLCPP_INFO(logger,"Floor inventory ingress start generation=%lu",pair.version.octomap_generation);
  const OccupancyGrid2d grid(pair.floor);
  const auto model=floorIngressModel(config);
  detail::StairEvidence trace;
  const auto ingress=inspectFloorIngress(pair,start,model,complete_pass,transition,&trace,stage,boundary,margin);
  const auto core_end=Clock::now();
  // Use this inspection's coupled cut. Full source attribution (three extra
  // floods) stays in the offline diagnostic, never in the authorization path.
  if(transition && ingress.complete && ingress.has_stair_section &&
     !trace.bypass.empty() && trace.bypass.size()==pair.floor->data.size()) {
    const int w=grid.getSizeX();
    int open=0,count=0,targets=0;
    std::ostringstream gaps;
    for(size_t i=0;i<trace.bypass.size();++i){
      if(pair.floor->data[i]>=0 || (!transition->data[i] && (ingress.behind_stairs.empty() || !ingress.behind_stairs[i])))continue;
      const auto xy=grid.mapToWorld(i%w,i/w);
      if(!is_inside_exploration_boundary(xy,boundary,margin))continue;
      count+=transitionOwner(verifiedTransitionCell(*pair.floor,*transition,ingress,i),proofs[i]!=0);
      if(transition->data[i]!=100)continue;
      ++targets;
      if(trace.bypass[i] && ++open<=12)gaps<<i<<'('<<xy.first<<','<<xy.second<<") ";
    }
    RCLCPP_INFO(logger,"Stair projection gen=%lu targets=%d combined_bypass=%d transition_cells=%d map_border=%zu isolated=%d gaps_sample=%s",
      pair.version.octomap_generation,targets,open,count,ingress.reachable_border.size(),int(ingress.border_isolated),gaps.str().c_str());
  }
  RCLCPP_INFO(logger,"IngressTiming gen=%lu core_ms=%.3f diagnostic_ms=%.3f source=coupled_cut demand_ms=%.3f demand_cells=%zu",
    pair.version.octomap_generation,std::chrono::duration<double,std::milli>(core_end-begin).count(),
    std::chrono::duration<double,std::milli>(Clock::now()-core_end).count(),ingress.demand_ms,ingress.demand_cells);
  report("ingress",begin,5000.);
  FloorInventory result;
  result.origin=start;
  result.source=pair.version;
  result.stamp=pair.source_stamp;
  const auto extracted=Clock::now();
  RCLCPP_INFO(logger,"Floor inventory region extraction start generation=%lu",pair.version.octomap_generation);
  auto & layout=result.layout;
  layout=extractFloorInventory(pair,start,boundary,margin,transition,proofs,ingress,
    verified_spatial_start,complete_pass);
  report("region extraction",extracted,1000.);
  if(!layout.complete || !ingress.complete){layout.complete=false;return result;}
  const auto refine_started=Clock::now();
  auto next_slice=refine_started+refinement_slice;
  FloorIngressRefinementTiming refinement;
  size_t reused=0;
  classifyResidualIngress(layout,grid,ingress,[&](const std::vector<int> & cells) {
    if(Clock::now()>=next_slice) {
      RCLCPP_INFO(logger,"Floor inventory refinement continuing at region %u generation=%lu",
        refinement.grids,pair.version.octomap_generation);
      std::this_thread::yield();
      next_slice=Clock::now()+refinement_slice;
    }
    if(!ingress.complete)return false;
    const auto key=floorRefinementKey(pair,model,ingress,cells,start);
    const auto old=previous.find(key);
    if(old!=previous.end()) {
      ++reused;
      result.refinements.emplace(key,old->second);
      return old->second;
    }
    const bool excluded=refinedFloorIngressExcludes(pair,start,model,ingress,cells,complete_pass,&refinement);
    result.refinements.emplace(key,excluded);
    return excluded;
  });
  report("refinement",refine_started,std::chrono::duration<double,std::milli>(refinement_slice).count());
  const auto projection_started=Clock::now();
  RCLCPP_INFO(logger,"Floor inventory projection start generation=%lu",pair.version.octomap_generation);
  // The Manager reconstructs the same mask only for a nonzero transition
  // area. A known projection never contributes area or establishes a stair.
  const bool bound=transition && std::any_of(layout.work.begin(),layout.work.end(),
    [](const auto & w){return w.stair;});
  layout.projection_complete=appendProjectionObservationTasks(layout,pair,ingress,config,boundary,margin,
    complete_pass,[&](int cell){return proofs[cell]!=0 ||
      (bound && verifiedStairColumn(*pair.floor,*transition,ingress,cell));});
  report("projection",projection_started,1000.);
  if(layout.projection_complete) {
    std::vector<uint8_t> reach(pair.floor->data.size());
    for(int i:layout.reachable)reach[i]=1;
    result.regional_keys=inventoryRegionKeys(layout,pair,model,reach,transition,proofs,false,&result.binding_cells);
    result.witness_keys=inventoryRegionKeys(layout,pair,model,reach,transition,proofs,true);
  }
  RCLCPP_INFO(logger,"Floor inventory worker complete generation=%lu elapsed_ms=%.2f tasks=%zu complete=%d refinements_reused=%zu",
    pair.version.octomap_generation,std::chrono::duration<double,std::milli>(Clock::now()-begin).count(),
    layout.work.size(),int(layout.projection_complete),reused);
  return result;
}
}  // namespace frontier_exploration_ros2
