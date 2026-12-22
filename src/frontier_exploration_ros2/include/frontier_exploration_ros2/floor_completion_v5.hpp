#pragma once

#include "frontier_exploration_ros2/floor_completion.hpp"
#include "frontier_exploration_ros2/floor_session.hpp"
#include "frontier_exploration_ros2/map_consistency.hpp"
#include "frontier_exploration_ros2/observability_proof.hpp"
#include "frontier_exploration_ros2/floor_ingress.hpp"
#include "frontier_exploration_ros2/residual_region_audit.hpp"
#include "frontier_exploration_ros2/msg/floor_completion.hpp"
#include <unordered_set>

namespace frontier_exploration_ros2
{
inline void setCompletionMapEvidence(msg::FloorCompletion & report, const AuditMapEvidence & evidence)
{
  report.octomap_generation = evidence.version.octomap_generation;
  report.source_octomap_generation = evidence.version.octomap_generation;
  report.floor_map_generation = evidence.version.floor_map_generation;
  report.source_digest = evidence.version.source_digest;
  report.floor_digest = evidence.version.floor_digest;
  report.schema_digest = evidence.schema;
  report.unknown_inventory_digest = evidence.unknowns;
  report.boundary_margin = evidence.margin;
  report.start_x = evidence.start_x;
  report.start_y = evidence.start_y;
  for (const auto & point : evidence.boundary) {
    report.boundary_x.push_back(point.first);
    report.boundary_y.push_back(point.second);
  }
  for (const auto & dependency : evidence.dependencies) {
    msg::FloorMapDependency wire;
    wire.region_id = dependency.region;
    wire.min_x = dependency.min_x;
    wire.min_y = dependency.min_y;
    wire.max_x = dependency.max_x;
    wire.max_y = dependency.max_y;
    wire.floor_digest = dependency.floor_hash;
    wire.octomap_digest = dependency.octomap_hash;
    report.dependencies.push_back(wire);
  }
}

inline std::optional<AuditMapEvidence> completionMapEvidence(const msg::FloorCompletion & m)
{
  if (m.regions.size() > 10000 || !m.octomap_generation || m.octomap_generation != m.source_octomap_generation ||
    !m.floor_map_generation || !m.source_digest || !m.floor_digest || !m.schema_digest ||
    !m.unknown_inventory_digest || m.dependencies.empty() || m.dependencies.size() > 10000 ||
    m.boundary_x.size() != m.boundary_y.size() || m.boundary_x.size() > 10000 ||
    (!m.boundary_x.empty() && m.boundary_x.size() < 3) ||
    !std::isfinite(m.boundary_margin) || m.boundary_margin < 0 ||
    !std::isfinite(m.start_x) || !std::isfinite(m.start_y) || !std::isfinite(m.floor_z)) return {};
  AuditMapEvidence result;
  result.version = {m.octomap_generation, m.floor_map_generation, m.source_digest, m.floor_digest,
    {m.task_id, m.floor_session_id, m.map_producer, m.session_generation}};
  result.floor_z = m.floor_z;
  result.margin = m.boundary_margin;
  result.start_x = m.start_x;
  result.start_y = m.start_y;
  result.schema = m.schema_digest;
  result.unknowns = m.unknown_inventory_digest;
  for (size_t i = 0; i < m.boundary_x.size(); ++i) {
    if (!std::isfinite(m.boundary_x[i]) || !std::isfinite(m.boundary_y[i])) return {};
    result.boundary.emplace_back(m.boundary_x[i], m.boundary_y[i]);
  }
  std::unordered_set<uint64_t> ids;
  for (const auto & dep : m.dependencies) {
    if (!std::isfinite(dep.min_x) || !std::isfinite(dep.min_y) ||
      !std::isfinite(dep.max_x) || !std::isfinite(dep.max_y) || dep.min_x > dep.max_x ||
      dep.min_y > dep.max_y || !dep.floor_digest || !dep.octomap_digest ||
      !ids.insert(dep.region_id).second) return {};
    result.dependencies.push_back({dep.region_id, dep.min_x, dep.min_y,
      dep.max_x, dep.max_y, dep.floor_digest, dep.octomap_digest});
  }
  if (!ids.count(0)) return {};  // Measured start and supporting surface dependency.
  for (const auto & region : m.regions) {
    if (region.dependency_id != region.region_id || !ids.count(region.dependency_id)) return {};
  }
  return result;
}

inline bool completionIdentity(const msg::FloorCompletion & m, const msg::FloorSession & s, int64_t now)
{
  return m.protocol_version == 5 && sessionIdentity(m.report_id) && m.sequence &&
    sameSession(s, m.task_id, m.floor_session_id, m.session_generation) &&
    m.explorer_instance == s.explorer_instance && m.map_producer == s.map_producer &&
    std::isfinite(m.floor_z) && std::abs(m.floor_z - s.floor_z) < 1e-6 &&
    m.generated_at.nanosec < 1000000000 && sessionStamp(m.generated_at) >= sessionStamp(s.started_at) &&
    sessionStamp(m.generated_at) <= now + 100000000;
}

inline ObservabilityModel completionObservabilityModel(const msg::FloorCompletion & message)
{
  return {message.proof_collision_radius,message.proof_cylinder_offset,message.proof_body_bottom,
    message.proof_body_height,message.proof_support_probe,message.proof_sensor_x,
    message.proof_sensor_y,message.proof_sensor_z};
}

inline bool completionObservabilityCurrent(
  const msg::FloorCompletion & message,const PairedFloorMap & pair,
  const ObservabilityModel & physical_model,std::chrono::steady_clock::time_point deadline)
{
  if(message.unobservable_area==0)return true;
  if(!physical_model.valid() || physical_model.values()!=completionObservabilityModel(message).values())return false;
  const OccupancyGrid2d grid(pair.floor);
  ExplorationBoundaryPolygon boundary;
  for(size_t i=0;i<message.boundary_x.size();++i)boundary.emplace_back(message.boundary_x[i],message.boundary_y[i]);
  const double cell_area=pair.floor->info.resolution*pair.floor->info.resolution;
  size_t total=0;
  for(int y=0;y<grid.getSizeY();++y)for(int x=0;x<grid.getSizeX();++x)
    total+=grid.getCost(x,y)<0 && is_inside_exploration_boundary(grid.mapToWorld(x,y),boundary,message.boundary_margin);
  if(std::abs(total*cell_area-message.remaining_area)>1e-4)return false;
  std::unordered_set<uint32_t> used;
  for(const auto & region:message.regions) {
    if(region.classification!=msg::FloorRegionEvidence::VERIFIED_UNOBSERVABLE)continue;
    if(std::abs(region.floor_cells.size()*cell_area-region.area)>1e-4)return false;
    uint64_t region_id=mapHashSeed();
    // Make sure all geometry used during replay is covered by the formal
    // dependency, so a later refresh cannot keep a narrower stale witness.
    const auto dependency=std::find_if(message.dependencies.begin(),message.dependencies.end(),
      [&](const auto & item){return item.region_id==region.dependency_id;});
    if(dependency==message.dependencies.end())return false;
    const double radius=std::max(physical_model.body_height,2*physical_model.collision_radius)+
      physical_model.collision_radius+5*pair.tree->getResolution()+pair.floor->info.resolution;
    for(uint32_t cell:region.floor_cells) {
      if(cell>=pair.floor->data.size() || pair.floor->data[cell]>=0 || !used.insert(cell).second ||
         !is_inside_exploration_boundary(grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX()),
            boundary,message.boundary_margin))return false;
      const auto [x,y]=grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX());
      if(dependency->min_x>x-radius || dependency->min_y>y-radius ||
         dependency->max_x<x+radius || dependency->max_y<y+radius)return false;
      mapHashMix(region_id,cell);
    }
    if(region_id!=region.region_id)return false;
    const auto result=verifyUnobservableVolume(pair,
      std::vector<int>(region.floor_cells.begin(),region.floor_cells.end()),physical_model,deadline);
    if(!result.proof || result.proof->digest!=region.witness_digest ||
       result.proof->unknown_voxels!=region.unknown_voxels || result.proof->tested_tiles!=region.tested_tiles)return false;
  }
  return true;
}

inline bool hasInaccessibleResiduals(const msg::FloorCompletion & report)
{
  return std::any_of(report.regions.begin(),report.regions.end(),[](const auto & region) {
    return region.classification==msg::FloorRegionEvidence::VERIFIED_INACCESSIBLE;
  });
}

inline FloorIngressModel completionIngressModel(const msg::FloorCompletion & report)
{
  return {report.ingress_radius,report.ingress_offset,report.ingress_bottom,report.ingress_height,report.ingress_step,report.ingress_support_probe};
}

inline FloorIngress replayCompletionIngress(const msg::FloorCompletion & report,
  const PairedFloorMap & pair,const FloorIngressModel & model,
  std::chrono::steady_clock::time_point deadline,const nav_msgs::msg::OccupancyGrid * hint)
{
  if(report.boundary_x.size()!=report.boundary_y.size())return {};
  ExplorationBoundaryPolygon boundary;
  for(size_t i=0;i<report.boundary_x.size();++i)
    boundary.emplace_back(report.boundary_x[i],report.boundary_y[i]);
  return inspectFloorIngress(pair,{report.start_x,report.start_y},model,deadline,hint,
    nullptr,detail::StairStage::Isolation,boundary,report.boundary_margin);
}

inline bool completionIngressCurrent(const msg::FloorCompletion & report,const PairedFloorMap & pair,
  const FloorIngressModel & model,std::chrono::steady_clock::time_point deadline,
  const nav_msgs::msg::OccupancyGrid * stair_hint=nullptr,
  const FloorIngress * measured_ingress=nullptr,
  const std::function<bool(int)> & terminated={})
{
  if(!hasInaccessibleResiduals(report) && report.transition_area==0.)return true;
  if(!pair.floor || !pair.tree)return false;
  if(report.transition_area>0. && (!stair_hint || !report.transition_digest ||
    floorSchemaDigest(*stair_hint)!=floorSchemaDigest(*pair.floor) ||
    floorDigest(*stair_hint)!=report.transition_digest))return false;
  if(!model.valid() || model.values()!=completionIngressModel(report).values() ||
     report.boundary_x.size()!=report.boundary_y.size())return false;
  const bool needs_current_ingress=report.transition_area>0. || !terminated;
  const auto inspected=measured_ingress || !needs_current_ingress?FloorIngress{}:
    replayCompletionIngress(report,pair,model,deadline,stair_hint);
  const auto & ingress=measured_ingress?*measured_ingress:inspected;
  if(needs_current_ingress && (!ingress.bounded_complete ||
     (!terminated && hasInaccessibleResiduals(report) && !ingress.complete)))return false;
  if(report.transition_area>0. && !verifiedTransitionBand(*stair_hint,ingress))return false;
  const OccupancyGrid2d grid(pair.floor);
  ExplorationBoundaryPolygon boundary;
  for(size_t i=0;i<report.boundary_x.size();++i)boundary.emplace_back(report.boundary_x[i],report.boundary_y[i]);
  const double cell_area=pair.floor->info.resolution*pair.floor->info.resolution;
  size_t total=0;
  for(int y=0;y<grid.getSizeY();++y)for(int x=0;x<grid.getSizeX();++x)
    total+=grid.getCost(x,y)<0 && is_inside_exploration_boundary(grid.mapToWorld(x,y),boundary,report.boundary_margin);
  if(std::abs(total*cell_area-report.remaining_area)>1e-4)return false;

  std::unordered_set<uint32_t> used;
  for(const auto & region:report.regions) {
    const bool transition=region.classification==msg::FloorRegionEvidence::TRANSITION;
    if(region.classification!=msg::FloorRegionEvidence::VERIFIED_INACCESSIBLE &&
       region.classification!=msg::FloorRegionEvidence::VERIFIED_UNOBSERVABLE && !transition)continue;
    auto id=mapHashSeed();
    const bool inaccessible=region.classification==msg::FloorRegionEvidence::VERIFIED_INACCESSIBLE;
    if(inaccessible) {
      const std::vector<int> cells(region.floor_cells.begin(),region.floor_cells.end());
      if(terminated) {
        if(!std::all_of(cells.begin(),cells.end(),terminated))return false;
      }else if(!ingress.excludes(cells) && !refinedFloorIngressExcludes(pair,{report.start_x,report.start_y},
          model,ingress,cells,deadline))return false;
    }
    for(auto cell:region.floor_cells) {
      if(cell>=pair.floor->data.size() || pair.floor->data[cell]>=0 || !used.insert(cell).second ||
         (transition && (!stair_hint || !verifiedTransitionCell(*pair.floor,*stair_hint,ingress,cell))) ||
         !is_inside_exploration_boundary(grid.mapToWorld(cell%grid.getSizeX(),cell/grid.getSizeX()),
          boundary,report.boundary_margin))return false;
      mapHashMix(id,cell);
    }
    if(region.floor_cells.empty() || id!=region.region_id ||
       std::abs(region.floor_cells.size()*cell_area-region.area)>1e-4)return false;
  }
  return true;
}

inline bool measuredFloorHandoffStance(const octomap::OcTree & tree,
  go2_surface_3d_planner::SurfaceSearchConfig config,
  const go2_surface_3d_planner::SurfacePoint & body,double feet_height,
  const ExplorationBoundaryPolygon & boundary,double margin)
{
  if(!std::isfinite(body.x) || !std::isfinite(body.y) || !std::isfinite(body.z) ||
     !std::isfinite(body.yaw) || !std::isfinite(feet_height) || body.z<feet_height ||
     !is_inside_exploration_boundary({body.x,body.y},boundary,margin))return false;
  config.clearance_margin=.01;
  config.support_reference_height=body.z-feet_height;
  config.search_deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(250);
  try {
    using namespace go2_surface_3d_planner;
    if(config.infer_flat_support)configureSupportPlane(config,tree,body);
    const auto stance=SurfaceGraph(tree,config).diagnosePose({body.x,body.y,feet_height,body.yaw});
    return stance.surface && stance.support && stance.clearance;
  }catch(const go2_surface_3d_planner::SurfaceSearchTimeout &){return false;}
}

// Final authority includes an independent inventory replay, even for
// a report that claims there are zero residuals.
inline bool physicalFloorInventoryCurrent(const msg::FloorCompletion & report,
  const PairedFloorMap & pair,const go2_surface_3d_planner::SurfaceSearchConfig & body,
  std::chrono::steady_clock::time_point deadline,const FloorIngress * measured_ingress=nullptr,
  const std::function<bool(int)> & terminated={},bool verified_spatial_start=false)
{
  if(!pair.floor || !pair.tree || report.boundary_x.size()!=report.boundary_y.size())return false;
  using Region=msg::FloorRegionEvidence;
  if(std::any_of(report.regions.begin(),report.regions.end(),[](const auto & region) {
    return region.classification!=Region::VERIFIED_INACCESSIBLE && region.classification!=Region::TRANSITION;
  }))return false;
  ExplorationBoundaryPolygon boundary;
  for(size_t i=0;i<report.boundary_x.size();++i)
    boundary.emplace_back(report.boundary_x[i],report.boundary_y[i]);
  const auto start=std::make_pair(report.start_x,report.start_y);
  auto layout=extractResidualLayout(OccupancyGrid2d(*pair.floor),start,boundary,report.boundary_margin,
    deadline,{},{},verified_spatial_start);
  if(!layout.complete || std::abs(layout.remaining-report.remaining_area)>1e-4)return false;
  const auto inspected=measured_ingress?FloorIngress{}:
    inspectFloorIngress(pair,start,floorIngressModel(body),deadline);
  const auto & ingress=measured_ingress?*measured_ingress:inspected;
  if(!appendProjectionObservationTasks(layout,pair,ingress,body,boundary,report.boundary_margin,deadline,terminated))
    return false;
  return std::none_of(layout.work.begin(),layout.work.end(),[](const auto & work){return work.projection_only;});
}

inline bool floorAuthorizationCurrent(const msg::FloorCompletion & report,const PairedFloorMap & pair,
  const go2_surface_3d_planner::SurfaceSearchConfig & body,std::chrono::steady_clock::time_point deadline,
  const nav_msgs::msg::OccupancyGrid * stair_hint=nullptr,
  const std::function<bool(int)> & terminated={},bool verified_spatial_start=false)
{
  const auto model=floorIngressModel(body);
  const auto ingress=replayCompletionIngress(report,pair,model,deadline,stair_hint);
  if(!completionIngressCurrent(report,pair,model,deadline,stair_hint,&ingress,terminated))return false;
  const auto excluded=[&](int cell) {
    return (terminated && terminated(cell)) ||
      (report.transition_area>0. && stair_hint && verifiedStairColumn(*pair.floor,*stair_hint,ingress,cell));
  };
  return physicalFloorInventoryCurrent(report,pair,body,deadline,&ingress,excluded,verified_spatial_start);
}

inline std::optional<VerifiedFloorCompletion> verifyFloorCompletion(const msg::FloorCompletion & m)
{
  using Report = msg::FloorCompletion;
  using Region = msg::FloorRegionEvidence;
  if (m.revoked || !m.safe_start || !m.complete_views || !m.complete_routes ||
    m.stable_samples < 3 || !std::isfinite(m.stable_seconds) || m.stable_seconds < 10 ||
    !std::isfinite(m.remaining_area) || !std::isfinite(m.transition_area) ||
    !std::isfinite(m.residual_area) || !std::isfinite(m.unobservable_area) ||
    m.residual_area < 0 || m.transition_area < 0 || m.unobservable_area < 0 ||
    m.remaining_area < 0 || std::abs(m.remaining_area - m.residual_area - m.transition_area - m.unobservable_area) > 1e-4 ||
    m.region_count != m.regions.size() || m.region_count > 10000) return {};
  const bool empty = m.completion_status == Report::VERIFIED_COMPLETE &&
    m.remaining_area == 0 && m.residual_area == 0 && m.transition_area == 0 && m.unobservable_area == 0 && m.regions.empty();
  if (!empty && !(m.completion_status == Report::VERIFIED_WITH_RESIDUALS &&
    m.remaining_area > 0 && !m.regions.empty())) return {};

  std::unordered_set<uint64_t> ids;
  std::ostringstream records;
  records << std::setprecision(17);
  double residual = 0, transition = 0, unobservable = 0;
  for (const auto & region : m.regions) {
    if (!std::isfinite(region.area) || region.area <= 0 || !ids.insert(region.region_id).second) return {};
    const bool enclosed = region.classification == Region::VERIFIED_ENCLOSED;
    const char * classification = nullptr;
    if (enclosed) {residual += region.area;classification="verified_enclosed";}
    else if (region.classification == Region::TRANSITION) {
      if(!m.transition_digest || !completionIngressModel(m).valid() || region.floor_cells.empty() ||
         region.floor_cells.size()>180000 || !std::is_sorted(region.floor_cells.begin(),region.floor_cells.end()) ||
         std::adjacent_find(region.floor_cells.begin(),region.floor_cells.end())!=region.floor_cells.end())return {};
      transition += region.area;classification="transition";
    }
    else if (region.classification == Region::VERIFIED_UNOBSERVABLE) {
      if(!completionObservabilityModel(m).valid() || region.floor_cells.empty() || region.floor_cells.size()>180000 ||
         !std::is_sorted(region.floor_cells.begin(),region.floor_cells.end()) ||
         std::adjacent_find(region.floor_cells.begin(),region.floor_cells.end())!=region.floor_cells.end() ||
         !region.witness_digest || !region.unknown_voxels || region.unknown_voxels>180000 ||
         region.tested_tiles>500000) return {};
      unobservable += region.area;classification="verified_unobservable";
    } else if(region.classification==Region::VERIFIED_INACCESSIBLE) {
      if(!completionIngressModel(m).valid() || region.floor_cells.empty() || region.floor_cells.size()>180000 ||
         !std::is_sorted(region.floor_cells.begin(),region.floor_cells.end()) ||
         std::adjacent_find(region.floor_cells.begin(),region.floor_cells.end())!=region.floor_cells.end())return {};
      residual+=region.area;classification="verified_inaccessible";
    } else return {};
    if(region.classification!=Region::VERIFIED_UNOBSERVABLE &&
       (region.witness_digest || region.unknown_voxels || region.tested_tiles))return {};
    if(region.classification!=Region::VERIFIED_UNOBSERVABLE &&
       region.classification!=Region::VERIFIED_INACCESSIBLE && region.classification!=Region::TRANSITION &&
       !region.floor_cells.empty())return {};
    if (ids.size() > 1) records << ',';
    records << region.region_id << ':' << region.area << ':' << classification;
  }
  if (!std::isfinite(residual) || !std::isfinite(transition) ||
    std::abs(residual - m.residual_area) > 1e-4 || std::abs(transition - m.transition_area) > 1e-4 ||
    std::abs(unobservable - m.unobservable_area) > 1e-4) return {};
  return VerifiedFloorCompletion{m.floor_z, sessionStamp(m.generated_at) * 1e-9,
    m.remaining_area, m.residual_area, m.transition_area,
    empty ? CompletionStatus::VERIFIED_COMPLETE : CompletionStatus::VERIFIED_WITH_RESIDUALS, records.str(),m.unobservable_area};
}
}  // namespace frontier_exploration_ros2
