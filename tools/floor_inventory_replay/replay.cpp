#include "go2_multifloor_exploration/transition_footprint.hpp"
#include "frontier_exploration_ros2/active_residual.hpp"
#include "frontier_exploration_ros2/floor_inventory.hpp"
#include "go2_multifloor_exploration/floor_slice.hpp"
#include "frontier_exploration_ros2/floor_ingress_diagnostics.hpp"
#include <fstream>
#include <future>
#include <iostream>
#include <rclcpp/rclcpp.hpp>

#include "stair_audit.hpp"
int main(int argc,char **argv)
{
  // map.ot x y floor_z [expected_tasks] or map.ot x y floor_z feet_z yaw
  if(argc!=5 && argc!=6 && argc!=7 && argc!=8)return 2;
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
  std::optional<nav_msgs::msg::OccupancyGrid> hint;
  if(argc>=7) {
    using namespace go2_multifloor_exploration;
    auto detection=config;
    detection.search_deadline=Clock::time_point::max();
    detection.clearance_margin=.01;detection.snap_radius=.15;detection.infer_flat_support=true;
    const SurfacePoint feet{start.first,start.second,std::stod(argv[5]),std::stod(argv[6])};
    const auto scan=detectStairs(*tree,detection,feet,StairOptions{});
    std::vector<StairCandidate> entries;
    std::string history;
    if(argc==8)std::getline(std::ifstream("history"),history);
    if(!history.empty())entries=restoredStairs(history);
    const auto mask=transitionFootprint(*tree,entries,data.width,data.height,
      data.resolution,data.origin_x,data.origin_y,z,config.max_step_height,Clock::time_point::max(),&scan,&entries);
    std::cout<<"ambiguous="<<mask.ambiguous<<" endpoints="<<mask.endpoints<<"\n";
    std::cout<<"previous_hits="<<mask.previous_hits<<" hits="<<mask.hits<<" replaced="<<mask.replaced
      <<" index_ms="<<mask.index_ms<<" anchor_ms="<<mask.anchor_ms<<" low="<<std::count(mask.cells.begin(),mask.cells.end(),90)<<"\n";
    if(scan.timed_out || !mask.complete)return 6;
    hint=*floor;hint->data=mask.cells;
    std::cout<<"stairs="<<scan.candidates.size()<<" marked="<<mask.marked<<"\n";
  }
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("floor_inventory_replay");
  if(argc==8){
    int rc=auditStairSnapshot(pair,start,config,boundary,*hint,node->get_logger(),std::stoi(argv[7]));
    rclcpp::shutdown();return rc;
  }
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
    return buildFloorInventory(pair,start,config,boundary,.15,hint?&*hint:nullptr,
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
  if(hint) {
    // A single frozen source has neither independent generations nor
    // post-arrival review scans. Do not manufacture durable certificates.
    const auto ingress=inspectFloorIngress(pair,start,model,Clock::time_point::max(),&*hint);
    if(!ingress.complete)return 7;
    if(const auto path=std::getenv("REPLAY_INGRESS_CSV")) {
      frontier_exploration_ros2::detail::HeightDomains domains;
      const auto geometry=frontier_exploration_ros2::detail::inspectFloorIngressBand(
        pair,start,model,{ingress.low_feet,ingress.high_feet},Clock::time_point::max(),
        false,1,ingress.raised,&domains);
      if(!geometry.bounded_complete || ingress.nominal_possible.empty())return 8;
      std::vector<uint8_t> inside;
      for(size_t i=0;i<domains.size();++i)
        inside.push_back(is_inside_exploration_boundary(grid.mapToWorld(i%data.width,i/data.width),boundary,.15));
      std::ofstream csv(path);
      diagnoseIngressSources(ingress,domains,data.width,data.height,sy*data.width+sx,
        z,model.step,hint->data,inside).csv(csv);
      csv.close();
      if(!csv)return 9;
    }
    size_t lower=0,ordinary=0,cut=0;
    for(size_t i=0;i<floor->data.size();++i)if(floor->data[i]<0) {
      if(hint->data[i]==100) {
        lower+=ingress.nominal_possible[i];
        ordinary+=!ingress.ordinary_possible.empty() && ingress.ordinary_possible[i];
      }
      cut+=!ingress.behind_stairs.empty() && ingress.behind_stairs[i] && hint->data[i]!=100;
    }
    const auto t=Clock::now();
    const auto local=runtimeInventoryGeometry(pair,start,model,boundary,.15);
    const auto elapsed=std::chrono::duration<double,std::milli>(Clock::now()-t).count();
    std::cout<<"mask_lower="<<lower<<" mask_ordinary="<<ordinary<<" beyond_cut="<<cut
      <<" full="<<floorInventoryGeometry(pair,model)<<" local="<<local
      <<" local_ms="<<elapsed<<" floor="<<floorDigest(*floor)<<" hint="<<floorDigest(*hint)
      <<" seed="<<sx<<","<<sy<<" origin="<<start.first<<","<<start.second<<"\n";
    auto layout=inventory.layout;
    if(std::getenv("REPLAY_CACHE")) {
      for(const auto & [key,closed]:inventory.refinements)
        std::cout<<"crop_key="<<key<<" closed="<<closed<<"\n";
      // Positive control: perturb one remote overhead voxel above observed
      // open floor. Pick the column from the floor, never a scene coordinate.
      const int pad=2+std::ceil((model.radius+std::abs(model.offset)+
        2*tree->getResolution())/data.resolution);
      bool found=false;
      for(int y=pad;y+pad<int(data.height) && !found;++y)
        for(int x=pad;x+pad<int(data.width) && !found;++x) {
          const auto xy=grid.mapToWorld(x,y);
          if(!is_inside_exploration_boundary(xy,boundary,.15))continue;
          bool clear=true;
          for(int dy=-pad;dy<=pad && clear;++dy)for(int dx=-pad;dx<=pad;++dx)
            if(grid.getCost(x+dx,y+dy)!=0){clear=false;break;}
          if(!clear)continue;
          const auto noise=std::make_shared<octomap::OcTree>(*tree);
          const octomap::point3d point(xy.first,xy.second,z+model.height+2*config.snap_vertical_range);
          const auto prior=noise->search(point);
          noise->setNodeValue(point,prior && noise->isNodeOccupied(prior)?-2.f:2.f);
          auto newer=pair;newer.tree=noise;
          ++newer.version.octomap_generation;
          newer.version.source_digest=wholeOctomapDigest(*noise);
          auto entry=inventory;
          entry.runtime_version=entry.source;
          entry.key=floorInventoryGeometry(pair,model);
          entry.runtime_key=local;
          const auto full=floorInventoryGeometry(newer,model);
          const auto next_local=runtimeInventoryGeometry(newer,start,model,boundary,.15);
          auto binding=inventoryUse(entry,newer,model,start,entry.epoch,full,next_local);
          std::cout<<"control_full_hit="<<(entry.key==full)
            <<" control_runtime_hit="<<(binding!=InventoryUse::Miss)
            <<" control_audit="<<(binding==InventoryUse::Exact)<<"\n";
          found=true;
        }
    }
    unsigned waiting=0,waiting_cells=0,other=0,other_cells=0,marked=0;
    for(auto & w:layout.work) {
      if(w.projection_only)continue;
      for(int cell:w.region.cells)marked+=hint->data.at(cell)==100;
      if(w.stair)continue;
      if(!w.proof && w.region.state=="verified_inaccessible") {
        ++waiting;waiting_cells+=w.region.cells.size();
        w.region.state="awaiting_ingress";
      }else {
        ++other;other_cells+=w.region.cells.size();
      }
      int cell=w.region.cells.front();
      const auto xy=grid.mapToWorld(cell%data.width,cell/data.width);
      std::cout<<"first_cell="<<xy.first<<","<<xy.second<<" n="<<w.region.cells.size()
        <<" state="<<(w.region.state.empty()?"open":w.region.state)<<"\n";
    }
    ActiveResidualBook book;
    book.sync(layout,pair,boundary,.15,.6);
    auto audit=book.audit(180.,start,model);
    audit.complete=layout.complete && layout.projection_complete;
    if(audit.transition>0.)audit.transition_hash=floorDigest(*hint);
    double unverified_area=0.;
    for(const auto & r:audit.regions)if(r.state=="unverified")unverified_area+=r.area;
    auto count=std::count_if(audit.regions.begin(),audit.regions.end(),
      [](const auto & r){return r.state=="unverified";});
    for(const auto & r:audit.regions)if(r.state!="unverified" && r.state!="transition") {
      const auto xy=grid.mapToWorld(r.cells.front()%data.width,r.cells.front()/data.width);
      std::cout<<"audit_exception="<<xy.first<<","<<xy.second<<" state="<<r.state
        <<" cells="<<r.cells.size()<<"\n";
    }
    std::cout<<"raw_area="<<audit.remaining<<" masked_unknown="<<marked
      <<" transition_area="<<audit.transition<<" pending_area="<<audit.pending
      <<" unverified_area="<<unverified_area<<" unverified="<<count<<" pending_witness="<<waiting<<" witness_cells="<<waiting_cells
      <<" other="<<other<<" other_cells="<<other_cells<<" projection="<<audit.projection_pending
      <<" audit_handoff="<<audit.handoff()<<"\n";
  }
  if(std::getenv("REPLAY_STANCES")) {
    // Fixed synthetic mount for comparable scheduling benchmarks, not a live TF.
    VisibilitySensor sensor;sensor.z=.35;
    config.snap_radius=.15;config.infer_flat_support=true;
    config.clearance_margin=.04;config.narrow_clearance_margin=.01;
    const ResidualPose body{start.first,start.second,z+config.support_reference_height,0.};
    ActiveResidualBook book;
    book.sync(inventory.layout,pair,boundary,.15,.6);
    unsigned batches=0,selected=0,rejected=0;
    const auto begin=Clock::now();
    for(auto & [id,region]:book.regions) {
      if(!region.schedulable(180.))continue;
      for(int round=0;round<2 && region.schedulable(180.);++round) {
        auto plan=planSpatialRegion(pair,region,body,config,sensor,boundary,.15,5.,4,4,1);
        ++batches;selected+=bool(plan.selected);
        region=std::move(plan.region);
        if(plan.selected)break;
      }
      rejected+=region.rejected.size();
      std::cout<<"region="<<id<<" entrances="<<region.frontier.size()<<" rejected="<<region.rejected.size()
        <<" remaining="<<region.scan_remaining<<" attempts="<<region.attempts.size()<<"\n";
    }
    std::cout<<"batches="<<batches<<" selected="<<selected<<" rejected="<<rejected
      <<" elapsed="<<std::chrono::duration<double>(Clock::now()-begin).count()<<std::endl;
  }
  const bool match=argc!=6 || inventory.layout.work.size()==std::stoul(argv[5]);
  auto next=pair;
  ++next.version.octomap_generation;
  auto updated=std::make_shared<octomap::OcTree>(*tree);
  updated->updateNode(octomap::point3d(floor->info.origin.position.x-2.,start.second,z+.3),true);
  next.tree=updated;
  const bool unchanged_geometry=floorInventoryGeometry(pair,model)==floorInventoryGeometry(next,model);
  const auto cached=buildFloorInventory(next,start,config,boundary,.15,hint?&*hint:nullptr,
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
