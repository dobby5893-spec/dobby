#include "frontier_exploration_ros2/floor_inventory.hpp"
#include "go2_multifloor_exploration/floor_slice.hpp"
#include <future>
#include <iostream>
#include <rclcpp/rclcpp.hpp>

int main(int argc,char **argv)
{
  if(argc!=5 && argc!=6)return 2;
  using namespace frontier_exploration_ros2;
  using Clock=std::chrono::steady_clock;
  std::shared_ptr<octomap::AbstractOcTree> raw(octomap::AbstractOcTree::read(argv[1]));
  auto tree=std::dynamic_pointer_cast<octomap::OcTree>(raw);
  if(!tree)return 3;
  const double z=std::stod(argv[4]);
  const auto start=std::make_pair(std::stod(argv[2]),std::stod(argv[3]));
  go2_multifloor_exploration::FloorSliceConfig slice;
  slice.enclosed_unknown_max_area=0.;
  const auto data=go2_multifloor_exploration::FloorSliceBuilder(slice).build(*tree,z);
  auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>();
  floor->header.frame_id="map";
  floor->info.width=data.width;floor->info.height=data.height;floor->info.resolution=data.resolution;
  floor->info.origin.position.x=data.origin_x;floor->info.origin.position.y=data.origin_y;
  floor->info.origin.position.z=z;floor->info.origin.orientation.w=1.;
  floor->data=data.data;
  PairedFloorMap pair;pair.floor=floor;pair.tree=tree;
  go2_surface_3d_planner::SurfaceSearchConfig config;
  config.collision_radius=.21;config.cylinder_offset=.10;config.body_bottom=.15;
  config.body_height=.48;config.support_probe_depth=.16;config.max_step_height=.12;
  config.snap_vertical_range=.55;
  const auto model=floorIngressModel(config);
  const ExplorationBoundaryPolygon boundary{{-9.65,-6.65},{9.65,-6.65},{9.65,6.65},{-9.65,6.65}};
  const OccupancyGrid2d grid(floor);
  int sx=0,sy=0;
  if(!grid.worldToMapNoThrow(start.first,start.second,sx,sy))return 4;
  std::cout<<"tree_nodes="<<tree->size()<<" robot_start_cell="<<int(grid.getCost(sx,sy))<<"\n";
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("floor_inventory_replay");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  unsigned ticks=0;
  double maximum_gap_ms=0.;
  auto last=Clock::now();
  auto heartbeat=node->create_wall_timer(std::chrono::milliseconds(100),[&] {
    const auto now=Clock::now();
    maximum_gap_ms=std::max(maximum_gap_ms,std::chrono::duration<double,std::milli>(now-last).count());
    ++ticks;
    last=now;
  });
  auto future=std::async(std::launch::async,[&] {
    return buildFloorInventory(pair,start,config,boundary,.15,nullptr,
      std::vector<int>(floor->data.size()),false,node->get_logger(),std::chrono::milliseconds(100));
  });
  while(future.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto inventory=future.get();
  std::cout<<"tasks="<<inventory.layout.work.size()<<" complete="<<inventory.layout.complete
    <<" projection_complete="<<inventory.layout.projection_complete<<" heartbeat_ticks="<<ticks
    <<" max_gap_ms="<<maximum_gap_ms<<"\n";
  const bool match=argc==5 || inventory.layout.work.size()==std::stoul(argv[5]);
  auto next=pair;
  ++next.version.octomap_generation;
  auto updated=std::make_shared<octomap::OcTree>(*tree);
  updated->updateNode(octomap::point3d(floor->info.origin.position.x-2.,start.second,z+.3),true);
  next.tree=updated;
  const bool unchanged_geometry=floorInventoryGeometry(pair,model)==floorInventoryGeometry(next,model);
  const auto cached=buildFloorInventory(next,start,config,boundary,.15,nullptr,
    std::vector<int>(floor->data.size()),false,node->get_logger(),std::chrono::seconds(5),inventory.refinements);
  auto identities=[](const ResidualLayout & layout) {
    std::vector<uint64_t> regions;
    for(const auto & work:layout.work)regions.push_back(work.region.id);
    std::sort(regions.begin(),regions.end());
    return regions;
  };
  const bool same_tasks=identities(inventory.layout)==identities(cached.layout);
  std::cout<<"unrelated_geometry_preserved="<<unchanged_geometry<<" tasks_preserved="<<same_tasks<<"\n";
  rclcpp::shutdown();
  return inventory.layout.complete && inventory.layout.projection_complete && match &&
    ticks>0 && maximum_gap_ms<500. && unchanged_geometry && cached.layout.projection_complete && same_tasks?0:5;
}
