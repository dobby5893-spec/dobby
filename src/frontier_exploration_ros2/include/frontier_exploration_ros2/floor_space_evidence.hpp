#pragma once

#include "frontier_exploration_ros2/map_consistency.hpp"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <vector>

namespace frontier_exploration_ros2
{

// Candidate and classifier dependencies are bounded in Z. Formal completion
// retains its existing whole-column digest and full unknown inventory.
inline uint64_t observedVolumeDigest(
  const octomap::OcTree & tree,const MapDependency & box,double bottom,double top)
{
  uint64_t result=mapHashSeed();
  mapHashDouble(result,tree.getResolution());
  octomap::OcTreeKey lo,hi;
  if(!tree.coordToKeyChecked(box.min_x,box.min_y,bottom,lo) ||
     !tree.coordToKeyChecked(box.max_x,box.max_y,top,hi))return 0;
  for(auto it=tree.begin_leafs_bbx(lo,hi);it!=tree.end_leafs_bbx();++it) {
    const auto & key=it.getKey();
    for(int axis=0;axis<3;++axis)mapHashMix(result,key[axis]);
    mapHashMix(result,it.getDepth());
    mapHashMix(result,tree.isNodeOccupied(*it)?2:1);
  }
  return result;
}

inline bool cellVoxelRange(
  const PairedFloorMap & pair, const OccupancyGrid2d & grid, int cell,
  double bottom, double top, octomap::OcTreeKey & lo, octomap::OcTreeKey & hi)
{
  const auto [x, y] = grid.mapToWorld(cell % grid.getSizeX(), cell / grid.getSizeX());
  const double half = pair.floor->info.resolution * .5;
  // The ROS grid resolution is float32 whereas OctoMap's is double.
  // Keep boundary contacts from adding a spurious neighbouring voxel.
  const double inset = pair.tree->getResolution() * .001;
  return pair.tree->coordToKeyChecked(x-half+inset, y-half+inset, bottom+inset, lo) &&
    pair.tree->coordToKeyChecked(x+half-inset, y+half-inset, top-inset, hi);
}

inline bool floorSpaceEvidenceCurrent(const PairedFloorMap & source,const PairedFloorMap & current)
{
  return source.version.scope==current.version.scope &&
    source.version.octomap_generation==current.version.octomap_generation &&
    source.version.floor_map_generation==current.version.floor_map_generation &&
    source.version.source_digest==current.version.source_digest &&
    source.version.floor_digest==current.version.floor_digest;
}

// Search the actual 3D free+unknown component, including indoor free space
// adjoining the seed. Any path to a proof-volume face makes it inconclusive.
// In particular, an unknown gap below, beside or above an object stays open.
inline bool observedClosedVolume(
  const PairedFloorMap & pair,const std::vector<int> & cells,double support_probe,
  double body_height,double sensor_height,double max_step,
  std::chrono::steady_clock::time_point deadline,
  std::optional<octomap::point3d> sensor_origin={})
{
  if (cells.empty()) return false;
  const OccupancyGrid2d grid(pair.floor);
  const double floor=pair.floor->info.origin.position.z;
  const double voxel=pair.tree->getResolution();
  const double lower=floor-std::max(2*support_probe,3*voxel);
  const double target_top=floor+std::max({.8,body_height,sensor_height});
  const double upper=target_top+2*max_step+3*voxel;
  const int padding=std::ceil(std::max(body_height,3*voxel)/voxel);
  octomap::OcTreeKey lo,hi;
  for (int axis=0; axis<3; ++axis) {lo[axis]=65535;hi[axis]=0;}
  for (int cell:cells) {
    octomap::OcTreeKey a,b;
    if (cell<0 || static_cast<size_t>(cell)>=pair.floor->data.size() ||
        !cellVoxelRange(pair,grid,cell,lower,upper,a,b)) return false;
    for (int axis=0; axis<3; ++axis) {
      lo[axis]=std::min(lo[axis],a[axis]);hi[axis]=std::max(hi[axis],b[axis]);
    }
  }
  for (int axis=0;axis<2;++axis) {
    if (lo[axis]<padding || hi[axis]>65535-padding) return false;
    lo[axis]-=padding;hi[axis]+=padding;
  }
  std::optional<octomap::OcTreeKey> observer;
  if(sensor_origin) {
    octomap::OcTreeKey key;
    if(!pair.tree->coordToKeyChecked(*sensor_origin,key))return false;
    observer=key;
  }
  const int nx=hi[0]-lo[0]+1,ny=hi[1]-lo[1]+1,nz=hi[2]-lo[2]+1;
  const size_t volume=static_cast<size_t>(nx)*ny*nz;
  if (volume>500000) return false;
  std::vector<uint8_t> checked(volume,0);
  std::vector<int> queue;
  auto visit=[&](int x,int y,int z) {
    const int index=(z*ny+y)*nx+x;
    if (checked[index]) return;
    checked[index]=1;
    const auto * node=pair.tree->search(octomap::OcTreeKey(lo[0]+x,lo[1]+y,lo[2]+z));
    if (!node || !pair.tree->isNodeOccupied(node)) queue.push_back(index);
  };
  for (int cell:cells) {
    if (std::chrono::steady_clock::now()>=deadline) return false;
    octomap::OcTreeKey a,b;
    if (!cellVoxelRange(pair,grid,cell,floor-support_probe,target_top,a,b)) return false;
    for (unsigned x=a[0];x<=b[0];++x)
      for (unsigned y=a[1];y<=b[1];++y)
        for (unsigned z=a[2];z<=b[2];++z)
          if(!pair.tree->search(octomap::OcTreeKey(x,y,z)))visit(x-lo[0],y-lo[1],z-lo[2]);
  }
  if(queue.empty())return false;
  for (size_t i=0;i<queue.size();++i) {
    if (std::chrono::steady_clock::now()>=deadline) return false;
    const int id=queue[i],x=id%nx,y=(id/nx)%ny,z=id/(nx*ny);
    if (!x || !y || !z || x==nx-1 || y==ny-1 || z==nz-1 ||
        (observer && (*observer)[0]==lo[0]+x && (*observer)[1]==lo[1]+y &&
        (*observer)[2]==lo[2]+z)) return false;
    for (int dz=-1;dz<=1;++dz)
      for (int dy=-1;dy<=1;++dy)
        for (int dx=-1;dx<=1;++dx) visit(x+dx,y+dy,z+dz);
  }
  return true;
}

}  // namespace frontier_exploration_ros2
