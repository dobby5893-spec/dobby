#pragma once

#include "frontier_exploration_ros2/residual_region_audit.hpp"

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

using FloorInventoryRefinements=std::map<uint64_t,bool>;

struct FloorInventory
{
  ResidualLayout layout;
  uint64_t key{0};
  uint64_t epoch{0};
  FloorInventoryRefinements refinements;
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
    return !proofs[cell] && transition_band && verifiedTransitionCell(*pair.floor,*transition,ingress,cell);
  },[&](int x,int y) {return proofs[y*grid.getSizeX()+x];},verified_spatial_start);
  layout.projection_complete=false;
  if(!layout.complete)return layout;
  for(auto & work:layout.work)if(work.proof) {
    work.region.state=work.proof<0?"verified_inaccessible":"provisional_inaccessible";
    work.frontier.clear();
  }
  return layout;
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
  mapHashMix(hash,std::floor(2*(start.first-x)/res));mapHashMix(hash,std::floor(2*(start.second-y)/res));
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
  const FloorInventoryRefinements & previous={})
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
  const auto ingress=inspectFloorIngress(pair,start,model,complete_pass);
  report("ingress",begin,5000.);
  FloorInventory result;
  const auto extracted=Clock::now();
  RCLCPP_INFO(logger,"Floor inventory region extraction start generation=%lu",pair.version.octomap_generation);
  auto & layout=result.layout;
  layout=extractFloorInventory(pair,start,boundary,margin,transition,proofs,ingress,
    verified_spatial_start,complete_pass);
  report("region extraction",extracted,1000.);
  if(!layout.complete)return result;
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
  layout.projection_complete=appendProjectionObservationTasks(layout,pair,ingress,config,boundary,margin,
    complete_pass,[&](int cell){return proofs[cell]!=0;});
  report("projection",projection_started,1000.);
  RCLCPP_INFO(logger,"Floor inventory worker complete generation=%lu elapsed_ms=%.2f tasks=%zu complete=%d refinements_reused=%zu",
    pair.version.octomap_generation,std::chrono::duration<double,std::milli>(Clock::now()-begin).count(),
    layout.work.size(),int(layout.projection_complete),reused);
  return result;
}
}  // namespace frontier_exploration_ros2
