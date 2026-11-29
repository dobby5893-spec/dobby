#pragma once

#include "frontier_exploration_ros2/map_consistency.hpp"
#include "go2_surface_3d_planner/surface_graph.hpp"
#include <array>
#include <tuple>

namespace frontier_exploration_ros2
{
// Geometry used for negative evidence only. This deliberately admits more
// poses than SurfaceGraph: no yaw, support, clearance margin or unknown
// occupancy can make a possible passage disappear from this map.
struct FloorIngressModel
{
  double radius{0}, offset{0}, bottom{0}, height{0}, step{0}, support_probe{0};
  auto values() const {return std::make_tuple(radius, offset, bottom, height, step, support_probe);}
  bool valid() const
  {
    return std::isfinite(radius) && std::isfinite(offset) && std::isfinite(bottom) &&
      std::isfinite(height) && std::isfinite(step) && std::isfinite(support_probe) &&
      radius>std::abs(offset) && support_probe>0 &&
      bottom>=0 && step>0 && height-bottom>2*step;
  }
};

inline FloorIngressModel floorIngressModel(const go2_surface_3d_planner::SurfaceSearchConfig & config)
{
  return {config.collision_radius,config.cylinder_offset,config.body_bottom,config.body_height,
    std::max(config.z_resolution,config.max_step_height),config.support_probe_depth};
}

struct FloorIngress
{
  enum Block : uint8_t {Open, ObservedCollision, ObservedDrop};
  std::vector<uint8_t> blocked, possible;
  bool complete{false};

  bool excludes(const std::vector<int> & cells) const
  {
    return complete && !cells.empty() && std::all_of(cells.begin(), cells.end(), [&](int cell) {
      return cell>=0 && size_t(cell)<possible.size() && !possible[cell];
    });
  }
};

// Reuse the floor-grid connectivity model, but allow unknown cells and even
// occupied projections unless body-height OctoMap hits prove a collision.
// An occupied cross-section at the common height intersects the body for
// all feet heights in the existing floor-target step band. A disk of radius
// sqrt(r²-offset²) fits inside the two-cylinder union at every yaw.
inline FloorIngress inspectFloorIngress(const PairedFloorMap & pair,
  std::pair<double,double> robot, const FloorIngressModel & body,
  std::chrono::steady_clock::time_point deadline)
{
  FloorIngress result;
  if(!body.valid())return result;
  const OccupancyGrid2d grid(pair.floor);
  const int width=grid.getSizeX(), height=grid.getSizeY();
  int sx,sy;
  if(!grid.worldToMapNoThrow(robot.first,robot.second,sx,sy) || grid.getCost(sx,sy)!=0)return result;
  const auto & info=pair.floor->info;
  const double res=info.resolution,ox=info.origin.position.x,oy=info.origin.position.y;
  const double z=info.origin.position.z+(body.bottom+body.height)*.5;
  const double radius=std::sqrt(body.radius*body.radius-body.offset*body.offset)-1e-6;
  if(radius<=0)return result;
  const double voxel=pair.tree->getResolution();
  // A fully observed void must span every candidate feet height and the
  // centre probe beneath it. Unknown or partial columns never reject a pose.
  const double void_bottom=info.origin.position.z-2*body.step-body.support_probe-3*voxel;
  const double void_top=info.origin.position.z+body.step+voxel;
  const auto expired=[&]{return std::chrono::steady_clock::now()>=deadline;};
  result.possible.resize(size_t(width)*height,0);
  result.blocked.resize(result.possible.size(),0);
  auto addBlockedCells=[&](double plane,FloorIngress::Block reason) {
    const octomap::point3d lo(ox-radius,oy-radius,plane),hi(ox+width*res+radius,oy+height*res+radius,plane);
    for(auto it=pair.tree->begin_leafs_bbx(lo,hi), end=pair.tree->end_leafs_bbx();it!=end;++it) {
      if(expired())return false;
      const double half=it.getSize()*.5;
      const bool occupied=pair.tree->isNodeOccupied(*it);
      if(reason==FloorIngress::ObservedCollision) {
        if(!occupied || std::abs(it.getZ()-plane)>=half-1e-8)continue;
      }else if(occupied || it.getZ()-half>void_bottom || it.getZ()+half<void_top)continue;
      const double left=it.getX()-half,right=it.getX()+half;
      const double lower=it.getY()-half,upper=it.getY()+half;
      const int min_x=std::max(0,int(std::floor((left-radius-ox)/res)));
      const int max_x=std::min(width-1,int(std::floor((right+radius-ox)/res)));
      const int min_y=std::max(0,int(std::floor((lower-radius-oy)/res)));
      const int max_y=std::min(height-1,int(std::floor((upper+radius-oy)/res)));
      for(int y=min_y;y<=max_y;++y)for(int x=min_x;x<=max_x;++x) {
        // Reject a whole cell only if every continuous centre in its square
        // intersects an obstacle or is above the same fully observed void.
        const double dx=std::max({left-(ox+x*res),ox+(x+1)*res-right,0.});
        const double dy=std::max({lower-(oy+y*res),oy+(y+1)*res-upper,0.});
        const bool blocked=occupied ? dx*dx+dy*dy<radius*radius : dx==0 && dy==0;
        if(blocked && !result.blocked[y*width+x])result.blocked[y*width+x]=reason;
      }
    }
    return true;
  };
  if(!addBlockedCells(z,FloorIngress::ObservedCollision) ||
     !addBlockedCells((void_bottom+void_top)*.5,FloorIngress::ObservedDrop))return result;

  if(result.blocked[sy*width+sx])return result;
  std::vector<int> queue;
  auto seed=[&](int x,int y) {
    const int index=y*width+x;
    if(!result.blocked[index] && !result.possible[index]) {
      queue.push_back(index);
      result.possible[index]=1;
    }
  };
  seed(sx,sy);
  // Grid edges are not walls. A passage lost beyond the map remains possible.
  for(int x=0;x<width;++x){seed(x,0);seed(x,height-1);}
  for(int y=0;y<height;++y){seed(0,y);seed(width-1,y);}
  for(size_t i=0;i<queue.size();++i) {
    if(expired())return result;
    const int x=queue[i]%width,y=queue[i]/width;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx)
      if(x+dx>=0 && x+dx<width && y+dy>=0 && y+dy<height)seed(x+dx,y+dy);
  }
  result.complete=true;
  return result;
}
}  // namespace frontier_exploration_ros2
