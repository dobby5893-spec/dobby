#pragma once

#include "frontier_exploration_ros2/floor_space_evidence.hpp"
#include <array>
#include <set>
#include <string_view>

namespace frontier_exploration_ros2
{

struct ObservabilityModel
{
  double collision_radius{0}, cylinder_offset{0}, body_bottom{0}, body_height{0};
  double support_probe{0}, sensor_x{0}, sensor_y{0}, sensor_z{0};

  std::array<double,8> values() const
  {
    return {collision_radius,cylinder_offset,body_bottom,body_height,
      support_probe,sensor_x,sensor_y,sensor_z};
  }
  bool valid() const
  {
    const auto fields=values();
    return std::all_of(fields.begin(),fields.end(),[](double x){return std::isfinite(x);}) &&
      collision_radius>0 && body_bottom>=0 && body_height>body_bottom && support_probe>0;
  }
  double targetHeight() const {return std::max({.8,body_height,sensor_z});}
};

struct ObservabilityProof
{
  uint64_t unknown_voxels{0},tested_tiles{0},digest{0};
  bool operator==(const ObservabilityProof & other) const {
    return unknown_voxels==other.unknown_voxels && tested_tiles==other.tested_tiles && digest==other.digest;
  }
};

struct ObservabilityAnalysis
{
  std::optional<ObservabilityProof> proof;
  uint64_t unknown_voxels{0},tested_tiles{0};
  std::string_view reason{"insufficient_model"};
};

using ProofVoxel=std::array<int,3>;

inline bool occupiedProofVoxel(const octomap::OcTree & tree,const ProofVoxel & voxel)
{
  const auto * node=tree.search(octomap::OcTreeKey(voxel[0],voxel[1],voxel[2]));
  return node && tree.isNodeOccupied(node);
}

// Rectangular interval arithmetic over every segment between the two voxel
// volumes. Checking one whole intervening cross-section suffices to rule
// out ALL rays in this tile pair. A center ray alone cannot prove any tile.
inline bool occupiedRayCut(
  const octomap::OcTree & tree,const ProofVoxel & target,const ProofVoxel & view,
  const std::chrono::steady_clock::time_point deadline)
{
  for(int axis=0;axis<3;++axis) {
    const int u=(axis+1)%3,v=(axis+2)%3;
    const int start=std::min(target[axis],view[axis]),end=std::max(target[axis],view[axis]);
    for(int plane=start+1;plane<end;++plane) {
      if(std::chrono::steady_clock::now()>=deadline)return false;
      double t0=1,t1=0;
      for(double a:{target[axis]-.5,target[axis]+.5})for(double b:{view[axis]-.5,view[axis]+.5}) {
        const double t=(plane-a)/(b-a);
        t0=std::min(t0,t);t1=std::max(t1,t);
      }
      auto extents=[&](int coord) {
        const double p=target[coord]+t0*(view[coord]-target[coord]);
        const double q=target[coord]+t1*(view[coord]-target[coord]);
        // Include all neighbours at cuts exactly on voxel boundaries.
        return std::pair<int,int>{int(std::floor(std::min(p,q)-1e-8)),
          int(std::floor(std::max(p,q)+1.+1e-8))};
      };
      const auto [lo_u,hi_u]=extents(u);
      const auto [lo_v,hi_v]=extents(v);
      bool solid=true;
      ProofVoxel sample{};sample[axis]=plane;
      for(int i=lo_u;i<=hi_u && solid;++i)for(int j=lo_v;j<=hi_v && solid;++j) {
        sample[u]=i;sample[v]=j;
        solid=occupiedProofVoxel(tree,sample);
      }
      if(solid)return true;
    }
  }
  return false;
}

// The intersection of the two model cylinders contains a ball around the
// body centre. Subtract the mounting offset to obtain a smaller ball around
// the sensor, valid for every orientation, including tilt. An occupied
// witness inside that ball for every position in a tile rules it out.
inline bool impossibleSensorTile(
  const octomap::OcTree & tree,const ProofVoxel & origin,const ObservabilityModel & model)
{
  if(occupiedProofVoxel(tree,origin))return true;
  const double voxel=tree.getResolution(),half=.5*voxel;
  const double middle=(model.body_bottom+model.body_height)*.5;
  const double inscribed=std::min(model.collision_radius-std::abs(model.cylinder_offset),
    (model.body_height-model.body_bottom)*.5);
  const double radius=inscribed-std::hypot(model.sensor_x,model.sensor_y,model.sensor_z-middle);
  if(radius<=std::sqrt(3.)*half)return false;
  const int reach=std::floor(radius/voxel);
  for(int dx=-reach;dx<=reach;++dx)for(int dy=-reach;dy<=reach;++dy)for(int dz=-reach;dz<=reach;++dz) {
    if(std::hypot(std::abs(dx)*voxel+half,std::abs(dy)*voxel+half,std::abs(dz)*voxel+half)>=radius)
      continue;
    const ProofVoxel witness{origin[0]+dx,origin[1]+dy,origin[2]+dz};
    if(std::any_of(witness.begin(),witness.end(),[](int i){return i<0 || i>65535;}))continue;
    if(occupiedProofVoxel(tree,witness))return true;
  }
  return false;
}

// Use a superset of physically possible sensor origins, independent of the
// candidate radius, thrust, route results, FOV, and scan history. Origins
// inside the box must be physically impossible or entirely in shadow.
// Rays from anywhere OUTSIDE must cross a face; every face tile is checked
// without using the body test. This avoids claiming completeness from a
// sampled set of viewpoints or a limited navigation search.
inline ObservabilityAnalysis verifyUnobservableVolume(
  const PairedFloorMap & pair,const std::vector<int> & cells,const ObservabilityModel & model,
  std::chrono::steady_clock::time_point deadline)
{
  ObservabilityAnalysis analysis;
  if(!model.valid() || cells.empty())return analysis;
  const OccupancyGrid2d grid(pair.floor);
  const double floor=pair.floor->info.origin.position.z,voxel=pair.tree->getResolution();
  constexpr size_t voxel_budget=180000;
  constexpr size_t tile_budget=500000;
  const int pad=std::ceil(std::max(model.body_height,model.collision_radius*2)/voxel)+2;
  ProofVoxel low{65535,65535,65535},high{0,0,0};
  std::set<ProofVoxel> unknown;
  auto uncertain=[&](std::string_view reason) {
    analysis.reason=reason;analysis.unknown_voxels=unknown.size();return analysis;
  };
  for(int cell:cells) {
    if(std::chrono::steady_clock::now()>=deadline)return uncertain("coverage_deadline");
    if(cell<0 || static_cast<size_t>(cell)>=pair.floor->data.size() || pair.floor->data[cell]>=0)
      return uncertain("target_not_raw_unknown");
    octomap::OcTreeKey lo,hi;
    if(!cellVoxelRange(pair,grid,cell,floor-model.support_probe,floor+model.targetHeight(),lo,hi))
      return uncertain("invalid_target_volume");
    for(int x=lo[0];x<=hi[0];++x)for(int y=lo[1];y<=hi[1];++y)for(int z=lo[2];z<=hi[2];++z) {
      if(!pair.tree->search(octomap::OcTreeKey(x,y,z)))unknown.insert({x,y,z});
      if(unknown.size()>voxel_budget)return uncertain("target_voxel_budget");
    }
  }
  analysis.unknown_voxels=unknown.size();
  if(unknown.empty())return uncertain("no_unknown_voxel_witness");
  for(const auto & target:unknown)for(int axis=0;axis<3;++axis) {
    low[axis]=std::min(low[axis],target[axis]-pad);high[axis]=std::max(high[axis],target[axis]+pad);
  }
  size_t box_volume=1;
  for(int axis=0;axis<3;++axis) {
    if(low[axis]<=1 || high[axis]>=65534)return uncertain("proof_volume_out_of_range");
    box_volume*=high[axis]-low[axis]+1;
    if(box_volume>voxel_budget)return uncertain("observer_volume_budget");
  }
  for(const auto & target:unknown) {
    if(std::chrono::steady_clock::now()>=deadline)return uncertain("coverage_deadline");
    if(!impossibleSensorTile(*pair.tree,target,model))return uncertain("possible_sensor_origin_inside");
  }
  std::vector<ProofVoxel> possible;
  possible.reserve(box_volume);
  for(int x=low[0];x<=high[0];++x)for(int y=low[1];y<=high[1];++y)for(int z=low[2];z<=high[2];++z) {
    if(std::chrono::steady_clock::now()>=deadline)return uncertain("coverage_deadline");
    const ProofVoxel view{x,y,z};
    if(occupiedProofVoxel(*pair.tree,view))continue;
    const bool face=x==low[0] || x==high[0] || y==low[1] || y==high[1] || z==low[2] || z==high[2];
    if(face || !impossibleSensorTile(*pair.tree,view,model))possible.push_back(view);
  }
  for(const auto & target:unknown)for(const auto & view:possible) {
    if(analysis.tested_tiles>=tile_budget)return uncertain("visibility_tile_budget");
    if(std::chrono::steady_clock::now()>=deadline)return uncertain("coverage_deadline");
    ++analysis.tested_tiles;
    if(!occupiedRayCut(*pair.tree,target,view,deadline))return uncertain(
      std::chrono::steady_clock::now()>=deadline?"coverage_deadline":"potential_visibility_not_excluded");
  }
  auto digest=mapHashSeed();
  for(double field:model.values())mapHashDouble(digest,field);
  for(const auto & target:unknown)for(int index:target)mapHashMix(digest,index);
  auto xyz=[&](int x,int y,int z){return pair.tree->keyToCoord(octomap::OcTreeKey(x,y,z));};
  const auto lo=xyz(low[0],low[1],low[2]),hi=xyz(high[0],high[1],high[2]);
  mapHashMix(digest,observedVolumeDigest(*pair.tree,{0,lo.x(),lo.y(),hi.x(),hi.y(),0,0},lo.z(),hi.z()));
  mapHashMix(digest,analysis.tested_tiles);
  analysis.proof=ObservabilityProof{unknown.size(),analysis.tested_tiles,digest};
  analysis.reason="all_sensor_origins_excluded";
  return analysis;
}
}  // namespace frontier_exploration_ros2
