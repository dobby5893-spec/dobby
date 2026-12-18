#pragma once
#include "go2_surface_3d_planner/surface_graph.hpp"
#include "go2_surface_3d_planner/exploration_boundary.hpp"

namespace go2_surface_3d_planner {
// Both maps must admit the same exact SE(2)+height motion at the same margin.
inline double terminalConnection(const SurfacePoint & from,const SurfacePoint & to,
 const octomap::OcTree & paired,const octomap::OcTree & live,
 SurfaceSearchConfig pair_cfg,SurfaceSearchConfig live_cfg,
 const ExplorationBoundaryPolygon & boundary) {
 if(std::hypot(from.x-to.x,from.y-to.y)>.10 ||
    !boundary_reentry_step({from.x,from.y},{to.x,to.y},boundary))return 0.;
 const double hard=std::max({.01,pair_cfg.clearance_margin,live_cfg.clearance_margin});
 for(double margin:{std::max(.04,hard),hard}) {
  pair_cfg.clearance_margin=live_cfg.clearance_margin=margin;
  pair_cfg.preferred_clearance=live_cfg.preferred_clearance=margin;
  auto ok=[&](const octomap::OcTree & tree,const SurfaceSearchConfig & cfg) {
   const SurfaceGraph g(tree,cfg);
   return g.isWalkableSurface(from) && g.isWalkableSurface(to) && g.isMotionValid(from,to);
  };
  if(ok(paired,pair_cfg) && ok(live,live_cfg))return margin;
 }
 return 0.;
}
}
