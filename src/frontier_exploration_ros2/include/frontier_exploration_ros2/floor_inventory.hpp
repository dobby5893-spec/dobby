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

struct FloorInventory
{
  ResidualLayout layout;
  uint64_t key{0};
  uint64_t epoch{0};
};

inline FloorInventory buildFloorInventory(const PairedFloorMap & pair,
  std::pair<double,double> start,const go2_surface_3d_planner::SurfaceSearchConfig & config,
  const ExplorationBoundaryPolygon & boundary,double margin,
  const nav_msgs::msg::OccupancyGrid * transition,const std::vector<int> & proofs,
  bool verified_spatial_start,const rclcpp::Logger & logger)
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
  const bool transition_band=transition && verifiedTransitionBand(*transition,ingress);
  const auto extracted=Clock::now();
  RCLCPP_INFO(logger,"Floor inventory region extraction start generation=%lu",pair.version.octomap_generation);
  auto layout=extractResidualLayout(grid,start,boundary,margin,complete_pass,[&](int x,int y) {
    const int cell=y*grid.getSizeX()+x;
    return !proofs[cell] && transition_band && verifiedTransitionCell(*pair.floor,*transition,ingress,cell);
  },[&](int x,int y) {return proofs[y*grid.getSizeX()+x];},verified_spatial_start);
  report("region extraction",extracted,1000.);
  layout.projection_complete=false;
  if(!layout.complete)return {std::move(layout)};
  for(auto & work:layout.work)if(work.proof) {
    work.region.state=work.proof<0?"verified_inaccessible":"provisional_inaccessible";
    work.frontier.clear();
  }
  const auto refine_started=Clock::now();
  auto next_slice=refine_started+std::chrono::seconds(5);
  FloorIngressRefinementTiming refinement;
  classifyResidualIngress(layout,grid,ingress,[&](const std::vector<int> & cells) {
    if(Clock::now()>=next_slice) {
      RCLCPP_INFO(logger,"Floor inventory refinement continuing at region %u generation=%lu",
        refinement.grids,pair.version.octomap_generation);
      std::this_thread::yield();
      next_slice=Clock::now()+std::chrono::seconds(5);
    }
    return refinedFloorIngressExcludes(pair,start,model,ingress,cells,complete_pass,&refinement);
  });
  report("refinement",refine_started,5000.);
  const auto projection_started=Clock::now();
  RCLCPP_INFO(logger,"Floor inventory projection start generation=%lu",pair.version.octomap_generation);
  layout.projection_complete=appendProjectionObservationTasks(layout,pair,ingress,config,boundary,margin,
    complete_pass,[&](int cell){return proofs[cell]!=0;});
  report("projection",projection_started,1000.);
  RCLCPP_INFO(logger,"Floor inventory worker complete generation=%lu elapsed_ms=%.2f tasks=%zu complete=%d",
    pair.version.octomap_generation,std::chrono::duration<double,std::milli>(Clock::now()-begin).count(),
    layout.work.size(),int(layout.projection_complete));
  return {std::move(layout)};
}
}  // namespace frontier_exploration_ros2
