#pragma once

#include "frontier_exploration_ros2/map_consistency.hpp"
#include "go2_surface_3d_planner/surface_graph.hpp"
#include <array>
#include <tuple>
#include <vector>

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
  bool complete{false},bounded_complete{false};
  bool height_context_unverified{false};
  double low_feet{0.},high_feet{0.};
  std::vector<uint8_t> elevation_context, nominal_possible;

  bool excludes(const std::vector<int> & cells) const
  {
    return complete && !cells.empty() && std::all_of(cells.begin(), cells.end(), [&](int cell) {
      return cell>=0 && size_t(cell)<possible.size() && !possible[cell];
    });
  }
};

inline bool verifiedTransitionBand(const nav_msgs::msg::OccupancyGrid & stair_hint,
  const FloorIngress & ingress)
{
  return ingress.complete && (!ingress.height_context_unverified || (
    ingress.elevation_context.size()==stair_hint.data.size() &&
    std::equal(ingress.elevation_context.begin(),ingress.elevation_context.end(),stair_hint.data.begin(),
      [](uint8_t uncertain,int8_t hint){return !uncertain || hint==100;})));
}
inline bool verifiedTransitionCell(const nav_msgs::msg::OccupancyGrid & floor,
  const nav_msgs::msg::OccupancyGrid & stair_hint,const FloorIngress & ingress,int cell)
{
  // The stair chain only identifies a possible upper surface. A verified
  // band and the current lower-floor ingress proof are both required.
  return cell>=0 && size_t(cell)<floor.data.size() &&
    size_t(cell)<stair_hint.data.size() && size_t(cell)<ingress.nominal_possible.size() &&
    floor.data[cell]<0 && stair_hint.data[cell]==100 && !ingress.nominal_possible[cell];
}

// Preserve optimistic XY connectivity. For every rejected centre square,
// prove collision across a continuous range of foot heights and every yaw.
// Unknown voxels never contribute to this proof.
namespace detail
{
struct IngressHeightBand {double low, high;};

inline FloorIngress inspectFloorIngressBand(const PairedFloorMap & pair,
  std::pair<double,double> robot, const FloorIngressModel & body,
  IngressHeightBand feet, IngressHeightBand & expanded,
  std::chrono::steady_clock::time_point deadline,bool allow_external_start=false,int yaw_bins=1)
{
  FloorIngress result;
  if(!body.valid() || !pair.floor || !pair.tree)return result;
  const OccupancyGrid2d grid(pair.floor);
  const int width=grid.getSizeX(), height=grid.getSizeY();
  int sx=0,sy=0;
  if(!grid.valid())return result;
  const bool inside_start=grid.worldToMapNoThrow(robot.first,robot.second,sx,sy);
  if(!inside_start && !allow_external_start)return result;
  const auto & info=pair.floor->info;
  const double res=info.resolution,ox=info.origin.position.x,oy=info.origin.position.y;
  const double floor=info.origin.position.z;
  const double radius=std::sqrt(body.radius*body.radius-body.offset*body.offset)-1e-6;
  if(radius<=0 || !std::isfinite(floor) || res<=0)return result;
  const double voxel=pair.tree->getResolution();
  const double reach=yaw_bins==1?radius:body.radius+std::abs(body.offset);
  const double sector_radius=body.radius-2*std::abs(body.offset)*std::sin(M_PI/(2*yaw_bins))-1e-6;
  std::vector<std::pair<double,double>> offsets;
  for(int yaw=0;yaw<yaw_bins;++yaw) {
    const double heading=2*M_PI*yaw/yaw_bins;
    offsets.emplace_back(body.offset*std::cos(heading),body.offset*std::sin(heading));
  }
  const auto [feet_low, feet_high]=feet;
  const auto expired=[&]{return std::chrono::steady_clock::now()>=deadline;};
  result.possible.resize(size_t(width)*height,0);
  result.blocked.resize(result.possible.size(),0);
  result.elevation_context.resize(result.possible.size(),0);
  using HeightInterval=std::pair<double,double>;
  const size_t states=result.blocked.size()*yaw_bins;
  std::vector<std::vector<HeightInterval>> blocked_heights(states);
  std::vector<uint8_t> impossible(states,0),visited(states,0);
  const octomap::point3d low(ox-reach,oy-reach,feet_low-body.step-body.support_probe-3*voxel);
  const octomap::point3d high(ox+width*res+reach,oy+height*res+reach,feet_high+body.height);
  for(auto it=pair.tree->begin_leafs_bbx(low,high),end=pair.tree->end_leafs_bbx();it!=end;++it) {
    if(expired())return result;
    const double half=it.getSize()*.5;
    const double lx=it.getX()-half,rx=it.getX()+half,ly=it.getY()-half,ry=it.getY()+half;
    const double lz=it.getZ()-half,rz=it.getZ()+half;
    const bool occupied=pair.tree->isNodeOccupied(*it);
    if(occupied && (rz>feet_high+1e-8 || rz<feet_low-1e-8) &&
       rz>=feet_low-body.step-1e-8 && rz<=feet_high+body.step+1e-8) {
      // Include this height in the optimistic collision proof. An exposed
      // top admits a height hypothesis; it does not certify a usable step.
      const auto air=pair.tree->search(it.getX(),it.getY(),rz+body.bottom+.5*voxel);
      const auto head=pair.tree->search(it.getX(),it.getY(),rz+body.height-.5*voxel);
      if(air && head && !pair.tree->isNodeOccupied(air) && !pair.tree->isNodeOccupied(head)) {
        int x,y;
        if(grid.worldToMapNoThrow(it.getX(),it.getY(),x,y)) {
          result.elevation_context[y*width+x]=1;
          result.height_context_unverified=true;
          expanded.low=std::min(expanded.low,rz);
          expanded.high=std::max(expanded.high,rz);
        }
      }
    }
    const double z_min=std::max(feet_low,lz-body.height+1e-8);
    const double z_max=std::min(feet_high,rz-body.bottom-1e-8);
    const bool void_column=!occupied && lz<=feet_low-body.step-body.support_probe-3*voxel &&
      rz>=feet_high+voxel;
    if((occupied && z_min>z_max) || (!occupied && !void_column))continue;
    const int min_x=std::max(0,int(std::floor((lx-reach-ox)/res)));
    const int max_x=std::min(width-1,int(std::floor((rx+reach-ox)/res)));
    const int min_y=std::max(0,int(std::floor((ly-reach-oy)/res)));
    const int max_y=std::min(height-1,int(std::floor((ry+reach-oy)/res)));
    for(int y=min_y;y<=max_y;++y)for(int x=min_x;x<=max_x;++x) {
      const auto distance=[&](double shift_x,double shift_y) {
        const double left=ox+x*res+shift_x,bottom=oy+y*res+shift_y;
        return std::make_pair(std::max({lx-left,left+res-rx,0.}),
          std::max({ly-bottom,bottom+res-ry,0.}));
      };
      const auto [dx,dy]=distance(0.,0.);
      const int cell=y*width+x;
      if(void_column && dx==0 && dy==0)result.blocked[cell]=FloorIngress::ObservedDrop;
      if(!occupied)continue;
      const bool inner=dx*dx+dy*dy<radius*radius;
      for(int yaw=0;yaw<yaw_bins;++yaw) {
        bool collision=inner;
        if(!collision && yaw_bins>1 && sector_radius>0.) {
          const auto [shift_x,shift_y]=offsets[yaw];
          for(double sign:{-1.,1.}) {
            const auto [sector_dx,sector_dy]=distance(sign*shift_x,sign*shift_y);
            // Shrink by the largest cylinder displacement over the sector.
            // Every position and heading represented by this state collides.
            if(sector_dx*sector_dx+sector_dy*sector_dy<sector_radius*sector_radius) {
              collision=true;
              break;
            }
          }
        }
        if(collision)blocked_heights[cell*yaw_bins+yaw].emplace_back(z_min,z_max);
      }
    }
  }
  for(size_t cell=0;cell<result.blocked.size();++cell) {
    if(expired())return result;
    if(result.blocked[cell]==FloorIngress::ObservedDrop)continue;
    bool all_headings_blocked=true;
    for(int yaw=0;yaw<yaw_bins;++yaw) {
      const size_t state=cell*yaw_bins+yaw;
      auto & intervals=blocked_heights[state];
      std::sort(intervals.begin(),intervals.end());
      double covered=feet_low;
      for(const auto & [bottom,top]:intervals) {
        if(bottom>covered)break;
        covered=std::max(covered,top);
      }
      impossible[state]=covered>=feet_high;
      all_headings_blocked&=bool(impossible[state]);
    }
    if(all_headings_blocked)result.blocked[cell]=FloorIngress::ObservedCollision;
  }

  if(inside_start && result.blocked[sy*width+sx])return result;
  std::vector<int> queue;
  auto seed=[&](int x,int y,int yaw) {
    const int cell=y*width+x,state=cell*yaw_bins+yaw;
    if(!result.blocked[cell] && !impossible[state] && !visited[state]) {
      queue.push_back(state);
      visited[state]=1;
      result.possible[cell]=1;
    }
  };
  // Grid edges are not walls. A passage lost beyond the map remains possible.
  for(int yaw=0;yaw<yaw_bins;++yaw) {
    if(inside_start)seed(sx,sy,yaw);
    for(int x=0;x<width;++x){seed(x,0,yaw);seed(x,height-1,yaw);}
    for(int y=0;y<height;++y){seed(0,y,yaw);seed(width-1,y,yaw);}
  }
  for(size_t i=0;i<queue.size();++i) {
    if(expired())return result;
    const int state=queue[i],cell=state/yaw_bins;
    const int x=cell%width,y=cell/width,yaw=state%yaw_bins;
    // Allow simultaneous translation and yaw changes, including diagonals.
    // A continuous configuration-space path can only cross adjacent states.
    const int turn=yaw_bins==1?0:1;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
      if(x+dx<0 || x+dx>=width || y+dy<0 || y+dy>=height)continue;
      for(int dt=-turn;dt<=turn;++dt)seed(x+dx,y+dy,(yaw+dt+yaw_bins)%yaw_bins);
    }
  }
  result.bounded_complete=true;
  return result;
}
}  // namespace detail

inline FloorIngress inspectFloorIngress(const PairedFloorMap & pair,
  std::pair<double,double> robot, const FloorIngressModel & body,
  std::chrono::steady_clock::time_point deadline)
{
  if(!body.valid() || !pair.floor || !pair.tree)return {};
  const double floor=pair.floor->info.origin.position.z;
  detail::IngressHeightBand band{floor-2*body.step,floor+2*body.step};
  std::vector<uint8_t> nominal_possible,elevation_context;
  bool extended=false;
  for(;;) {
    auto expanded=band;
    auto result=detail::inspectFloorIngressBand(pair,robot,body,band,expanded,deadline);
    if(!result.bounded_complete)return {};
    if(nominal_possible.empty()) {
      nominal_possible=result.possible;
      elevation_context.resize(result.possible.size());
    }
    for(size_t cell=0;cell<elevation_context.size();++cell)
      elevation_context[cell]|=result.elevation_context[cell];
    if(expanded.low==band.low && expanded.high==band.high) {
      result.complete=true;
      result.low_feet=band.low;result.high_feet=band.high;
      result.height_context_unverified=extended;
      result.nominal_possible=std::move(nominal_possible);
      result.elevation_context=std::move(elevation_context);
      return result;
    }
    extended=true;
    band=expanded;
  }
}
struct FloorIngressRefinementTiming
{
  double grid_ms{0.},orientation_ms{0.};
  unsigned grids{0},orientations{0};
};

// Refine only a residual that the floor pass left open. Every edge of the
// crop is an optimistic entry, so routes around the crop cannot be excluded.
// Each fine square must be blocked in its entirety at every height and yaw.
inline bool refinedFloorIngressExcludes(const PairedFloorMap & pair,
  std::pair<double,double> robot,const FloorIngressModel & body,const FloorIngress & floor_ingress,
  const std::vector<int> & cells,std::chrono::steady_clock::time_point deadline,
  FloorIngressRefinementTiming * timing=nullptr)
{
  if(!floor_ingress.complete || cells.empty() || !pair.floor || !pair.tree)return false;
  if(std::chrono::steady_clock::now()>=deadline)return false;
  const auto & info=pair.floor->info;
  const int width=info.width,height=info.height;
  int min_x=width,min_y=height,max_x=-1,max_y=-1;
  for(int cell:cells) {
    if(cell<0 || size_t(cell)>=pair.floor->data.size())return false;
    min_x=std::min(min_x,cell%width);max_x=std::max(max_x,cell%width);
    min_y=std::min(min_y,cell/width);max_y=std::max(max_y,cell/width);
  }
  const int padding=std::ceil((2*(body.radius+std::abs(body.offset))+
    pair.tree->getResolution())/info.resolution);
  min_x=std::max(0,min_x-padding);min_y=std::max(0,min_y-padding);
  max_x=std::min(width-1,max_x+padding);max_y=std::min(height-1,max_y+padding);
  constexpr int factor=2;
  const int fine_width=factor*(max_x-min_x+1),fine_height=factor*(max_y-min_y+1);
  if(size_t(fine_width)*fine_height>32768u)return false;
  auto crop=std::make_shared<nav_msgs::msg::OccupancyGrid>();
  crop->info=info;
  crop->info.width=fine_width;crop->info.height=fine_height;
  crop->info.resolution=info.resolution/factor;
  crop->info.origin.position.x+=min_x*double(info.resolution);
  crop->info.origin.position.y+=min_y*double(info.resolution);
  // inspectFloorIngressBand uses 2D coordinates only; obstacle evidence is
  // entirely from the immutable paired OctoMap.
  crop->data.assign(size_t(fine_width)*fine_height,-1);
  PairedFloorMap local=pair;
  local.floor=crop;
  const detail::IngressHeightBand band{floor_ingress.low_feet,floor_ingress.high_feet};
  auto expanded=band;
  const auto excludes=[&](int yaw_bins,std::chrono::steady_clock::time_point budget) {
    expanded=band;
    const auto refined=detail::inspectFloorIngressBand(local,robot,body,band,expanded,budget,true,yaw_bins);
    if(!refined.bounded_complete || expanded.low!=band.low || expanded.high!=band.high)return false;
    for(int cell:cells) {
      const int x=factor*(cell%width-min_x),y=factor*(cell/width-min_y);
      for(int dy=0;dy<factor;++dy)for(int dx=0;dx<factor;++dx)
        if(refined.possible[(y+dy)*fine_width+x+dx])return false;
    }
    return true;
  };
  const auto grid_started=std::chrono::steady_clock::now();
  const bool grid_proof=excludes(1,deadline);
  if(timing) {
    ++timing->grids;
    timing->grid_ms+=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-grid_started).count();
  }
  if(grid_proof)return true;
  if(size_t(fine_width)*fine_height>8192u)return false;
  const auto orientation_budget=std::min(deadline,
    std::chrono::steady_clock::now()+std::chrono::milliseconds(160));
  // Finite bins partition continuous headings. Collision proof covers the
  // entire extent of each blocked bin; sampling a stance cannot close it.
  const auto orientation_started=std::chrono::steady_clock::now();
  const bool orientation_proof=excludes(16,orientation_budget);
  if(timing) {
    ++timing->orientations;
    timing->orientation_ms+=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-orientation_started).count();
  }
  return orientation_proof;
}
}  // namespace frontier_exploration_ros2
