#include <gtest/gtest.h>
#include "frontier_exploration_ros2/active_residual.hpp"
#include "frontier_exploration_ros2/msg/floor_map_snapshot.hpp"
#include "frontier_exploration_ros2/floor_completion_v5.hpp"
#include "frontier_exploration_ros2/floor_termination.hpp"
#include <future>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <iostream>
using namespace frontier_exploration_ros2;
using namespace go2_surface_3d_planner;
using Clock=std::chrono::steady_clock;
static std::shared_ptr<PairedFloorMap> scene(int width=50) {
 auto p=std::make_shared<PairedFloorMap>();auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>();
 f->header.frame_id="map";f->info.width=width;f->info.height=30;f->info.resolution=.1;f->info.origin.orientation.w=1.;f->data.assign(width*30,0);
 f->data[15*width+35]=f->data[16*width+35]=-1;
 auto tree=std::make_shared<octomap::OcTree>(.1);
 for(int x=0;x<width;++x)for(int y=0;y<30;++y) {
  tree->updateNode(octomap::point3d((x+.5)*.1,(y+.5)*.1,-.05),true);
  for(int z=0;z<10;++z)if(f->data[y*width+x]>=0)tree->updateNode(octomap::point3d((x+.5)*.1,(y+.5)*.1,(z+.5)*.1),false);
 }
 p->floor=f;p->tree=tree;p->version={1,1,1,floorDigest(*f)};return p;
}
static ResidualLayout layout(const PairedFloorMap & p) {
 return extractResidualLayout(OccupancyGrid2d(*p.floor),{.5,1.5},{},0,Clock::now()+std::chrono::seconds(5));
}
static SpatialRegion region(const PairedFloorMap & p) {auto l=layout(p);SpatialRegion r;r.region=l.work.front().region;r.frontier=l.work.front().frontier;return r;}
static VisibilitySensor sensor(){VisibilitySensor s;s.z=.2;s.min_pitch=-M_PI/2;s.max_pitch=M_PI/2;return s;}
TEST(ActiveResidual, MultipleActualSafeXYViewsWithoutYawTasks) {
 auto p=scene();auto r=region(*p);SurfaceSearchConfig c;c.infer_flat_support=true;c.snap_radius=.15;
 auto plan=planSpatialRegion(*p,r,{.5,1.5,.21,0},c,sensor(),{},0,5,4,4,1);
 ASSERT_TRUE(plan.selected);EXPECT_TRUE(plan.selected->visible_cells.size()>0);
 std::set<std::pair<long,long>> xy;for(const auto & a:plan.region.attempts)if(a.second.outcome==SpatialOutcome::Ready)xy.insert({std::lround(a.second.pose.x*100),std::lround(a.second.pose.y*100)});
 EXPECT_GE(xy.size(),2u);EXPECT_GE(std::hypot(plan.selected->pose.x-.5,plan.selected->pose.y-1.5),.35);
}
TEST(ActiveResidual, NoLocalEntranceIsBoundedUncertaintyWithPairedEvidence)
{
 auto p=scene();
 auto l=layout(*p);l.work.front().frontier.clear();
 ActiveResidualBook book;book.sync(l,*p,{},0,.5);
 EXPECT_FALSE(book.next(180));
 EXPECT_FALSE(book.audit(180,{.5,1.5}).handoff());
 auto task=region(*p);task.frontier.clear();
 const auto plan=planSpatialRegion(*p,task,{.5,1.5,.21,0},SurfaceSearchConfig{},sensor(),{},0,5,4,4,1);
 EXPECT_EQ(plan.region.classification(180),"map_insufficient");
 EXPECT_FALSE(plan.selected);
 EXPECT_EQ(spatialVersionFailure(plan.evidence,*p),nullptr);
 auto incomplete=plan.evidence;incomplete.dependencies.clear();
 EXPECT_STREQ(spatialVersionFailure(incomplete,*p),"candidate_dependencies_missing");
 auto updated=*p;++updated.version.octomap_generation;
 EXPECT_EQ(spatialVersionFailure(plan.evidence,updated),nullptr);
}
TEST(ActiveResidual, MovingSpatialOriginCanRemoveOcclusion) {
 octomap::OcTree tree(.1);for(int y=-10;y<=10;++y)for(int z=-2;z<10;++z)tree.updateNode(octomap::point3d(2.05,(y+.5)*.1,(z+.5)*.1),true);
 auto s=sensor();EXPECT_FALSE(auditCellVisible(tree,{1,0,0,0},{3,0},0,s));
 EXPECT_TRUE(auditCellVisible(tree,{3.5,1.5,0,0},{3,0},0,s));
}
TEST(ActiveResidual, LidarFovFailureIsNotOcclusionProof) {
 auto p=scene();auto r=region(*p);auto s=sensor();s.min_pitch=1.5;s.max_pitch=1.56;
 SurfaceSearchConfig c;c.infer_flat_support=true;c.snap_radius=.15;
 auto plan=planSpatialRegion(*p,r,{.5,1.5,.21,0},c,s,{},0,5,4,4,1);
 EXPECT_FALSE(plan.selected);EXPECT_NE(plan.region.classification(180),"verified_enclosed");
}
TEST(ActiveResidual, UnknownToFreeAndOccupiedAreRealVoxelGain) {
 auto p=scene();auto r=region(*p);auto before=captureUnknownVoxels(*p,r.region,.16,.8,Clock::now()+std::chrono::seconds(5),30000);
 ASSERT_GT(before.keys.size(),2u);octomap::OcTree after(*p->tree);after.updateNode(before.keys[0],false);after.updateNode(before.keys[1],true);
 auto gain=measureVoxelGain(before,after);EXPECT_EQ(gain.free_voxels,1u);EXPECT_EQ(gain.occupied_voxels,1u);
 EXPECT_GT(gain.volume,0);EXPECT_LE(gain.union_area,gain.free_area+gain.occupied_area+1e-9);
}
TEST(ActiveResidual, DuplicateCloudsAndMovementHaveZeroMapGain) {
 auto p=scene();auto before=captureUnknownVoxels(*p,region(*p).region,.16,.8,Clock::now()+std::chrono::seconds(5),30000);
 auto gain=measureVoxelGain(before,*p->tree);EXPECT_FALSE(gain.gained());EXPECT_EQ(gain.union_area,0);
}
TEST(ActiveResidual, UnknownKeyWindowIsResourceBoundedAndTruncationUncertain) {
 auto p=scene();auto window=captureUnknownVoxels(*p,region(*p).region,.16,.8,Clock::now()+std::chrono::seconds(5),1);
 EXPECT_EQ(window.keys.size(),1u);EXPECT_FALSE(window.complete);
}
TEST(ActiveResidual, CoarseOctomapCannotBecomeEmptyLoopEnclosureProof) {
 auto p=scene();p->tree=std::make_shared<octomap::OcTree>(1.);
 EXPECT_FALSE(observedClosedFence(*p,region(*p).region,SurfaceSearchConfig{},sensor(),Clock::now()+std::chrono::seconds(5)));
 auto window=captureUnknownVoxels(*p,region(*p).region,.16,.8,Clock::now()+std::chrono::seconds(5),30000);EXPECT_GT(window.keys.size(),0u);
}
TEST(ActiveResidual, NoGainKeepsOtherValidSpatialOptionsEligible) {
 auto p=scene();ActiveResidualBook b;b.sync(layout(*p),*p,{},0,.5);auto id=b.regions.begin()->first;
 auto & r=b.regions[id];r.enumerated=true;SpatialAttempt a;a.cell=1;a.outcome=SpatialOutcome::ObservedNoGain;a.arrived=true;r.attempts[1]=a;
 a.cell=2;a.pose.x=1;a.outcome=SpatialOutcome::Ready;r.attempts[2]=a;
 EXPECT_EQ(b.next(180),id);EXPECT_EQ(b.best(id)->cell,2);EXPECT_EQ(b.audit(180,{.5,1.5}).status(),CompletionStatus::INCOMPLETE);
}
TEST(ActiveResidual, LocalWorkerSurvivesAnOuterGeometryChangeButRechecksAfterPass)
{
 auto p=scene(180);
 auto l=layout(*p);
 ActiveResidualBook book;
 book.sync(l,*p,{},0,.5);
 auto & r=book.regions.begin()->second;
 const auto hash=r.dependency_hash;
 const int cell=r.region.cells.front();
 auto xy=OccupancyGrid2d(p->floor).mapToWorld(cell%180,cell/180);
 auto t=std::make_shared<octomap::OcTree>(*p->tree);
 t->updateNode(octomap::point3d(xy.first+2.,xy.second,.3),true);
 p->tree=t;++p->version.octomap_generation;
 r.cursor=12;r.scan_remaining=3;
 book.sync(l,*p,{},0,.5);
 EXPECT_EQ(hash,r.dependency_hash);
 EXPECT_EQ(3,r.scan_remaining);
 r.enumerated=true;r.stance_exhausted=true;
 book.sync(l,*p,{},0,.5);
 EXPECT_TRUE(book.next(180.));
}

TEST(ActiveResidual, ExhaustedStancesWaitUntilNewEvidence)
{
 auto p=scene(180);
 auto l=layout(*p);
 ActiveResidualBook book;
 book.sync(l,*p,{},0,.5);
 auto & region=book.regions.begin()->second;
 region.stance_exhausted=true;
 region.enumerated=true;
 region.route_origin=std::make_pair(.2,.2);
 ++p->version.octomap_generation;
 book.sync(l,*p,{},0,.5);
 EXPECT_FALSE(book.next(180.));
 EXPECT_FALSE(book.audit(180.,{.2,.2}).handoff());
 EXPECT_TRUE(book.changedOrigin(1.,.2,180.));
 EXPECT_TRUE(book.next(180.));
}

TEST(ActiveResidual, ExhaustedSameMapDoesNotRescheduleSameTimeoutForever) {
 auto p=scene();ActiveResidualBook b;b.sync(layout(*p),*p,{},0,.5);auto & r=b.regions.begin()->second;r.enumerated=true;
 SpatialAttempt a;a.cell=1;a.outcome=SpatialOutcome::Timeout;a.retries=r.retry_limit;r.attempts[1]=a;
 EXPECT_FALSE(b.next(180));EXPECT_EQ(r.classification(180),"verification_deferred");EXPECT_FALSE(b.audit(180,{.5,1.5}).handoff());
}
TEST(ActiveResidual, PartialCursorAndEvidenceSurviveAuditCycles) {
 auto p=scene();ActiveResidualBook b;auto l=layout(*p);b.sync(l,*p,{},0,.5);auto id=b.regions.begin()->first;b.regions[id].cursor=27;b.regions[id].spent=5;
 b.sync(l,*p,{},0,.5);EXPECT_EQ(b.regions[id].cursor,27);EXPECT_EQ(b.regions[id].spent,5);
}
TEST(ActiveResidual, RelatedMapChangesReevaluateHistoricalFailures) {
 auto p=scene();ActiveResidualBook b;auto l=layout(*p);b.sync(l,*p,{},0,.5);auto id=b.regions.begin()->first;b.regions[id].cursor=27;
 auto tree=std::make_shared<octomap::OcTree>(*p->tree);tree->updateNode(octomap::point3d(3,1,.3),true);p->tree=tree;++p->version.octomap_generation;
 b.sync(l,*p,{},0,.5);EXPECT_EQ(b.regions[id].cursor,27);EXPECT_FALSE(b.regions[id].verified_enclosed);EXPECT_FALSE(b.regions[id].enumerated);
}
TEST(ActiveResidual, OneBlockedRegionDoesNotStarveAnother) {
 ActiveResidualBook b;SpatialRegion first,second;first.region.id=1;first.spent=180;second.region.id=2;b.regions={{1,first},{2,second}};
 EXPECT_EQ(b.next(180),2u);EXPECT_EQ(b.next(180),2u);
}
TEST(ActiveResidual, PureOcclusionNoRouteAndNoGainRemainDifferent) {
 ResidualAudit a;a.remaining=a.deferred=1;a.regions={{1,1,"no_route",{}}};EXPECT_EQ(a.status(),CompletionStatus::BLOCKED);
 for(auto state:{"occluded","observed_no_gain","verification_deferred","support_unverified","navigation_failed"}) {
  a.regions[0].state=state;EXPECT_EQ(a.status(),CompletionStatus::INCOMPLETE);EXPECT_FALSE(a.handoff());
 }
}
TEST(ActiveResidual, ExplicitObservedFenceCanSupportResidualCompletion) {
 auto p=scene();auto r=region(*p);auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);auto tree=std::make_shared<octomap::OcTree>(*p->tree);
 std::set<int> cells(r.region.cells.begin(),r.region.cells.end());
 for(int i:cells)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
  int j=i+dy*int(f->info.width)+dx;if(cells.count(j))continue;f->data[j]=100;
  for(int z=-2;z<10;++z)tree->updateNode(octomap::point3d((j%f->info.width+.5)*.1,(j/f->info.width+.5)*.1,(z+.5)*.1),true);
 }
 for(int i:cells) {
  tree->updateNode(octomap::point3d((i%f->info.width+.5)*.1,(i/f->info.width+.5)*.1,-.15),true);
  tree->updateNode(octomap::point3d((i%f->info.width+.5)*.1,(i/f->info.width+.5)*.1,.75),true);
 }
 p->floor=f;p->tree=tree;EXPECT_TRUE(observedClosedFence(*p,r.region,SurfaceSearchConfig{},sensor(),Clock::now()+std::chrono::seconds(5)));
 ResidualAudit a;a.remaining=a.deferred=r.region.area;r.region.state="verified_enclosed";a.regions={r.region};EXPECT_EQ(a.status(),CompletionStatus::VERIFIED_WITH_RESIDUALS);
 tree->expand(); // Remove one real full-resolution fence voxel, not a pruned parent.
 ASSERT_NE(tree->search(3.45,1.55,.25),nullptr);
 tree->deleteNode(3.45,1.55,.25); // Return value propagates parent deletion, not leaf success.
 ASSERT_EQ(tree->search(3.45,1.55,.25),nullptr);
 EXPECT_FALSE(observedClosedFence(*p,r.region,SurfaceSearchConfig{},sensor(),Clock::now()+std::chrono::seconds(5)));
}
TEST(ActiveResidual, OpenFenceAndMapInsufficiencyCannotAuthorize) {
 auto p=scene();EXPECT_FALSE(observedClosedFence(*p,region(*p).region,SurfaceSearchConfig{},sensor(),Clock::now()+std::chrono::seconds(5)));
}
TEST(ActiveResidual, ZeroResidualStillCompletes) {ResidualAudit a;EXPECT_EQ(a.status(),CompletionStatus::VERIFIED_COMPLETE);}
TEST(ActiveResidual, BookDoesNotRetainHistoricalTrees) {
 auto p=scene();std::weak_ptr<const octomap::OcTree> weak=p->tree;ActiveResidualBook b;b.sync(layout(*p),*p,{},0,.5);p.reset();EXPECT_TRUE(weak.expired());EXPECT_FALSE(b.regions.empty());
}
TEST(ActiveResidual, SourceMatchedSnapshotReusesDecodedTree) {
 auto p=scene();msg::FloorMapSnapshot message;message.octomap_generation=message.floor_map_generation=message.source_octomap_generation=1;
 message.floor_map=*p->floor;octomap_msgs::fullMapToMsg(*p->tree,message.octomap);message.octomap.header.frame_id="map";
 auto result=decodeFloorSnapshot(message,p->tree,octomapDigest(message.octomap));ASSERT_TRUE(result);EXPECT_EQ(result->tree.get(),p->tree.get());
}

TEST(ActiveResidual, UnrelatedRegionalUpdateRetainsOtherRegionsCursor) {
 auto p=scene(120);auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);f->data[15*120+100]=-1;p->floor=f;
 auto l=layout(*p);ASSERT_EQ(l.work.size(),2u);ActiveResidualBook b;b.sync(l,*p,{},0,.5);
 for(auto & r:b.regions){r.second.cursor=13;r.second.scan_remaining=7;}
 auto tree=std::make_shared<octomap::OcTree>(*p->tree);tree->updateNode(octomap::point3d(11.,1.5,.3),true);p->tree=tree;++p->version.octomap_generation;
 b.sync(l,*p,{},0,.5);int retained=0,reset=0;
 for(const auto & r:b.regions){retained+=r.second.cursor==13 && r.second.scan_remaining==7;reset+=r.second.cursor==13 && r.second.scan_remaining==-1;}
 EXPECT_EQ(retained,1);EXPECT_EQ(reset,1);
}
TEST(ActiveResidual, RemoteRouteGeometryReopensAnExhaustedTaskWithoutNewLocalMap)
{
 auto p=scene(180);
 auto l=layout(*p);
 ASSERT_EQ(l.work.size(),1u);
 ActiveResidualBook book;
 book.sync(l,*p,{},0,.5);
 auto & exhausted=book.regions.begin()->second;
 exhausted.enumerated=true;
 exhausted.spent=180.;
 const auto id=exhausted.region.id;
 exhausted.route_dependency=MapDependency{id,8.,.5,13.,2.5,0,0};
 exhausted.route_height_band=std::make_pair(-.3,.9);
 exhausted.route_dependency->octomap_hash=observedVolumeDigest(
   *p->tree,*exhausted.route_dependency,-.3,.9);
 SpatialAttempt observed;
 observed.arrived=true;observed.fresh_cloud=true;
 book.record(id,observed);
 ++p->version.octomap_generation;
 book.sync(l,*p,{},0,.5);
 EXPECT_TRUE(book.waitingForEvidence(180.));
 auto updated=std::make_shared<octomap::OcTree>(*p->tree);
 updated->updateNode(octomap::point3d(12.,1.5,.30),true);
 p->tree=updated;
 ++p->version.octomap_generation;
 book.sync(l,*p,{},0,.5);
 EXPECT_EQ(book.next(180.),id);
 EXPECT_EQ(book.history.size(),1u);
}

TEST(ActiveResidual, NewMeasuredOriginReevaluatesFailureWithoutErasingRealObservations) {
 ActiveResidualBook b;SpatialRegion r;r.region.id=1;r.enumerated=true;r.route_origin=std::make_pair(0.,0.);
 SpatialAttempt failed;failed.cell=1;failed.outcome=SpatialOutcome::NavigationFailed;r.attempts[1]=failed;
 SpatialAttempt observed;observed.cell=2;observed.outcome=SpatialOutcome::ObservedNoGain;observed.arrived=true;r.attempts[2]=observed;
 b.regions[1]=r;b.changedOrigin(1,0,180);EXPECT_FALSE(b.regions[1].enumerated);EXPECT_FALSE(b.regions[1].attempts.count(1));EXPECT_TRUE(b.regions[1].attempts.count(2));
}

TEST(ActiveResidual, ExhaustedRegionReopensOnlyAtNewMeasuredOrigin)
{
 ActiveResidualBook book;
 SpatialRegion region;region.region.id=1;region.region.area=.01;region.region.cells={5};
 region.enumerated=true;region.spent=180.;
 region.route_origin=std::make_pair(0.,0.);region.evaluated_origins.emplace(0,0);
 SpatialAttempt observation;observation.cell=5;observation.arrived=true;
 observation.outcome=SpatialOutcome::ObservedNoGain;region.attempts[5]=observation;
 book.regions.emplace(1,region);
 EXPECT_TRUE(book.waitingForEvidence(180.));
 EXPECT_FALSE(book.changedOrigin(.1,0.,180.));
 EXPECT_TRUE(book.changedOrigin(.7,0.,180.));
 EXPECT_FALSE(book.waitingForEvidence(180.));
 EXPECT_EQ(book.regions.at(1).attempts.size(),1u);
 book.regions.at(1).spent=180.;book.regions.at(1).enumerated=true;
 EXPECT_FALSE(book.changedOrigin(0.,0.,180.));
 EXPECT_TRUE(book.waitingForEvidence(180.));
 EXPECT_FALSE(book.audit(180.,{.7,0.}).handoff());
}

TEST(ActiveResidual, LocalizationRecoveryReopensOnlyLocationDependentFailures)
{
 ActiveResidualBook book;
 SpatialRegion transient;transient.region.id=1;transient.enumerated=true;transient.spent=180.;
 transient.attempts[5].outcome=SpatialOutcome::LocalizationInvalid;
 SpatialRegion unchanged=transient;unchanged.region.id=2;
 unchanged.attempts[5].outcome=SpatialOutcome::ObservedNoGain;
 book.regions.emplace(1,transient);book.regions.emplace(2,unchanged);
 EXPECT_TRUE(book.localizationRecovered());
 EXPECT_TRUE(book.regions.at(1).schedulable(180.));
 EXPECT_FALSE(book.regions.at(2).schedulable(180.));
 EXPECT_FALSE(book.localizationRecovered());
}

TEST(ActiveResidual, FinishedAsyncPlanDoesNotKeepSourceTreeAlive) {
 auto p=scene();std::weak_ptr<const octomap::OcTree> weak=p->tree;auto r=region(*p);SurfaceSearchConfig c;c.infer_flat_support=true;
 auto future=std::async(std::launch::async,[p,r,c]{return planSpatialRegion(*p,r,{.5,1.5,.21,0},c,sensor(),{},0,5,4,4,1);});
 p.reset();auto completed=future.get();EXPECT_TRUE(weak.expired());EXPECT_FALSE(completed.region.region.cells.empty());
}
TEST(ActiveResidual, SnapshotTransportPayloadHasOneOctomapAndOneFloorGrid) {
 auto p=scene();msg::FloorMapSnapshot snapshot;snapshot.octomap_generation=snapshot.source_octomap_generation=snapshot.floor_map_generation=1;
 snapshot.floor_map=*p->floor;octomap_msgs::fullMapToMsg(*p->tree,snapshot.octomap);snapshot.octomap.header.frame_id="map";
 rclcpp::SerializedMessage map_bytes,snapshot_bytes;rclcpp::Serialization<octomap_msgs::msg::Octomap> map_serializer;
 rclcpp::Serialization<msg::FloorMapSnapshot> snapshot_serializer;map_serializer.serialize_message(&snapshot.octomap,&map_bytes);snapshot_serializer.serialize_message(&snapshot,&snapshot_bytes);
 auto raw=map_bytes.size(),total=snapshot_bytes.size();EXPECT_GT(total,raw);EXPECT_LT(total-raw,p->floor->data.size()+512);
 std::cout<<"snapshot_resource_fixture: octomap_bytes="<<raw<<" snapshot_bytes="<<total<<" extra_bytes="<<total-raw<<std::endl;
}

TEST(ActiveResidual, FreeCenterIsInsufficientWhenBodyOverhangsUnknownOrMapEdge) {
 auto p=scene();OccupancyGrid2d grid(*p->floor);SurfaceSearchConfig config;
 EXPECT_FALSE(knownFreeBodyFootprint(grid,{.05,.05,0,0},config));
 EXPECT_TRUE(knownFreeBodyFootprint(grid,{.5,1.5,0,0},config));
 EXPECT_FALSE(knownFreeBodyFootprint(grid,{3.45,1.55,0,0},config));
}

TEST(ActiveResidual, BudgetYieldResumesNewWorkWithoutResettingCursorOrHistory) {
 ActiveResidualBook b;SpatialRegion r;r.region.id=1;r.spent=180;r.cursor=100;r.executions=1;
 SpatialAttempt a;a.cell=2;a.arrived=true;a.outcome=SpatialOutcome::ObservedNoGain;r.attempts[2]=a;b.regions[1]=r;
 b.recoverBudgets(10,180,60);EXPECT_FALSE(b.next(180));b.recoverBudgets(69,180,60);EXPECT_FALSE(b.next(180));
 b.recoverBudgets(70,180,60);EXPECT_EQ(b.next(180),1u);EXPECT_EQ(b.regions[1].cursor,100);EXPECT_EQ(b.regions[1].attempts.size(),1u);
 b.regions[1].spent=180;b.recoverBudgets(80,180,60);b.recoverBudgets(1000,180,60);EXPECT_FALSE(b.next(180));
}

TEST(ActiveResidual, BoundedHistoryDoesNotBecomeGeometryEvidence) {
 ActiveResidualBook book;SpatialAttempt a;a.arrived=true;a.verified_at=10;
 for(size_t i=0;i<ActiveResidualBook::history_limit+10;++i)book.record(i,a);
 ASSERT_EQ(book.history.size(),ActiveResidualBook::history_limit);
 EXPECT_EQ(book.history.front().region,10u);
 EXPECT_EQ(book.recentVisits(11,60).size(),ActiveResidualBook::history_limit);
 EXPECT_TRUE(book.recentVisits(71,60).empty());
 EXPECT_TRUE(book.regions.empty());
}

TEST(ActiveResidual, CandidateToleratesUnrelatedInventoryButNotSameGenerationConflictOrLocalObstacle) {
 auto p=scene(120);auto e=beginMapEvidence(*p,.5,1.5);sealDependency(e,{1,0,0,5,3,0,0},*p);
 auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
 floor->data[100]=-1;p->floor=floor;p->version.floor_digest=floorDigest(*floor);
 EXPECT_FALSE(spatialEvidenceCurrent(e,*p,nullptr));
 ++p->version.floor_map_generation;
 EXPECT_TRUE(spatialEvidenceCurrent(e,*p,nullptr));EXPECT_FALSE(mapEvidenceCurrent(e,*p));
 auto live=std::make_shared<octomap::OcTree>(*p->tree);
 live->updateNode(octomap::point3d(2.,1.,.35),true);
 EXPECT_FALSE(spatialEvidenceCurrent(e,*p,live.get()));
}
TEST(ActiveResidual, SplitAndMergeKeepFactsWithoutTransferringProof) {
 auto p=scene();auto l=layout(*p);ASSERT_EQ(l.work.size(),1u);
 ActiveResidualBook b;b.sync(l,*p,{},0,.5);auto original=l.work.front();
 b.regions.begin()->second.verified_enclosed=true;SpatialAttempt record;record.arrived=true;
 b.record(original.region.id,record);
 auto other=original;other.region.id++;other.region.cells.pop_back();
 l.work.front().region.id+=2;l.work.front().region.cells.erase(l.work.front().region.cells.begin());
 l.work.push_back(other);b.sync(l,*p,{},0,.5);
 ASSERT_EQ(b.regions.size(),2u);for(const auto & r:b.regions)EXPECT_FALSE(r.second.verified_enclosed);
 ASSERT_EQ(b.history.size(),1u);l.work={original};b.sync(l,*p,{},0,.5);
 EXPECT_FALSE(b.regions.at(original.region.id).verified_enclosed);
}

namespace
{
enum class Chamber { Closed, OffsetAperture, StraightAperture, UnseenAperture, MissingOverhead };
struct ChamberFixture
{
 std::shared_ptr<PairedFloorMap> pair;
 int target;
 ObservabilityModel model{.21,.10,.15,.48,.16,0,0,.31};
};
ChamberFixture chamber(Chamber type)
{
 auto pair=std::make_shared<PairedFloorMap>();
 auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>();
 floor->header.frame_id="map";floor->info.width=floor->info.height=40;
 floor->info.resolution=.05f;floor->info.origin.position.x=floor->info.origin.position.y=-1;
 floor->info.origin.orientation.w=1;floor->data.assign(1600,0);
 const int target=20*40+20;
 floor->data[target]=-1;
 auto tree=std::make_shared<octomap::OcTree>(.05);
 for(int x=-15;x<=15;++x)for(int y=-15;y<=15;++y)for(int z=-15;z<=17;++z) {
  if(!x && !y && !z)continue;
  const bool offset=type==Chamber::OffsetAperture &&
    !z && ((!y && x>=0 && x<=8) || (x==8 && y>=0));
  const bool straight=type==Chamber::StraightAperture && !z && !y && x>=0;
  const bool unseen=type==Chamber::UnseenAperture && !z && !y && x>=0;
  const bool overhead=type==Chamber::MissingOverhead && !x && !y && z>=0;
  if(unseen || overhead)continue;
  tree->updateNode(octomap::point3d((x+.5f)*.05f,(y+.5f)*.05f,(z+.5f)*.05f),!offset && !straight);
 }
 pair->floor=floor;pair->tree=tree;pair->version={1,1,1,floorDigest(*floor)};
 return {pair,target};
}
}

TEST(ObservabilityProof, FreeConnectedInteriorCanBeEnclosedButAperturesStayOpen)
{
 auto closed=chamber(Chamber::Closed);
 auto tree=std::make_shared<octomap::OcTree>(*closed.pair->tree);
 tree->setNodeValue(octomap::point3d(.075,.025,.025),-2.);
 closed.pair->tree=tree;
 EXPECT_TRUE(observedClosedVolume(*closed.pair,{closed.target},.16,.48,.24,.12,Clock::now()+std::chrono::seconds(2)));
 EXPECT_FALSE(observedClosedVolume(*closed.pair,{closed.target},.16,.48,.24,.12,
   Clock::now()+std::chrono::seconds(2),octomap::point3d(.075,.025,.025)));
 for(auto type:{Chamber::OffsetAperture,Chamber::StraightAperture,Chamber::UnseenAperture,Chamber::MissingOverhead}) {
  auto open=chamber(type);
  EXPECT_FALSE(observedClosedVolume(*open.pair,{open.target},.16,.48,.24,.12,Clock::now()+std::chrono::seconds(2)));
 }
}

TEST(ObservabilityProof, OffsetApertureBlocksAllRaysWithoutAssumingItIsSolid)
{
 auto fixture=chamber(Chamber::OffsetAperture);
 const auto result=verifyUnobservableVolume(*fixture.pair,{fixture.target},fixture.model,Clock::now()+std::chrono::seconds(2));
 ASSERT_TRUE(result.proof) << result.reason;
 EXPECT_EQ(result.unknown_voxels,1u);
 EXPECT_GT(result.tested_tiles,0u);
 const auto * aperture=fixture.pair->tree->search(.425,.525,.025);
 ASSERT_NE(aperture,nullptr);
 EXPECT_FALSE(fixture.pair->tree->isNodeOccupied(aperture));
 EXPECT_LT(fixture.pair->floor->data[fixture.target],0);
}

TEST(ObservabilityProof, UnknownPassageAndNarrowDirectRayCannotAuthorizeCompletion)
{
 for(auto type:{Chamber::StraightAperture,Chamber::UnseenAperture,Chamber::MissingOverhead}) {
  auto fixture=chamber(type);
  const auto result=verifyUnobservableVolume(*fixture.pair,{fixture.target},fixture.model,Clock::now()+std::chrono::seconds(2));
  EXPECT_FALSE(result.proof) << result.reason;
 }
 auto fixture=chamber(Chamber::OffsetAperture);
 EXPECT_FALSE(verifyUnobservableVolume(*fixture.pair,{fixture.target},fixture.model,Clock::now()).proof);
 auto unreachable=scene();
 EXPECT_FALSE(verifyUnobservableVolume(*unreachable,region(*unreachable).region.cells,fixture.model,
   Clock::now()+std::chrono::seconds(1)).proof);
}

TEST(ObservabilityProof, ImpossibleStanceDoesNotExcludeExternalLineOfSight)
{
 auto fixture=chamber(Chamber::StraightAperture);
 octomap::OcTreeKey target;
 ASSERT_TRUE(fixture.pair->tree->coordToKeyChecked(.025,.025,.025,target));
 EXPECT_TRUE(impossibleSensorTile(*fixture.pair->tree,{target[0],target[1],target[2]},fixture.model));
 EXPECT_FALSE(verifyUnobservableVolume(*fixture.pair,{fixture.target},fixture.model,Clock::now()+std::chrono::seconds(2)).proof);
}

TEST(ObservabilityProof, V5WitnessMustReproduceAndRetainResiduals)
{
 auto fixture=chamber(Chamber::OffsetAperture);
 const auto result=verifyUnobservableVolume(*fixture.pair,{fixture.target},fixture.model,Clock::now()+std::chrono::seconds(1));
 ASSERT_TRUE(result.proof) << result.reason;
 msg::FloorCompletion message;
 message.safe_start=message.complete_views=message.complete_routes=true;
 message.stable_samples=3;message.stable_seconds=10;
 message.completion_status=message.VERIFIED_WITH_RESIDUALS;
 message.region_count=1;
 message.remaining_area=message.unobservable_area=.0025;
 message.proof_collision_radius=fixture.model.collision_radius;
 message.proof_cylinder_offset=fixture.model.cylinder_offset;
 message.proof_body_bottom=fixture.model.body_bottom;
 message.proof_body_height=fixture.model.body_height;
 message.proof_support_probe=fixture.model.support_probe;
 message.proof_sensor_z=fixture.model.sensor_z;
 msg::FloorRegionEvidence evidence;
 evidence.classification=evidence.VERIFIED_UNOBSERVABLE;
 evidence.area=.0025;evidence.floor_cells={uint32_t(fixture.target)};
 evidence.region_id=mapHashSeed();mapHashMix(evidence.region_id,fixture.target);
 evidence.dependency_id=evidence.region_id;
 msg::FloorMapDependency dependency;dependency.region_id=evidence.region_id;
 dependency.min_x=dependency.min_y=-2.;dependency.max_x=dependency.max_y=2.;
 message.dependencies.push_back(dependency);
 evidence.unknown_voxels=result.proof->unknown_voxels;
 evidence.tested_tiles=result.proof->tested_tiles;evidence.witness_digest=result.proof->digest;
 message.regions.push_back(evidence);
 ASSERT_TRUE(verifyFloorCompletion(message));
 EXPECT_TRUE(completionObservabilityCurrent(message,*fixture.pair,fixture.model,Clock::now()+std::chrono::seconds(1)));
 message.regions[0].witness_digest++;
 EXPECT_FALSE(completionObservabilityCurrent(message,*fixture.pair,fixture.model,Clock::now()+std::chrono::seconds(1)));
 message.regions[0].witness_digest=evidence.witness_digest;
 auto other=chamber(Chamber::StraightAperture);
 EXPECT_FALSE(completionObservabilityCurrent(message,*other.pair,fixture.model,Clock::now()+std::chrono::seconds(1)));
 message.regions[0].floor_cells.clear();
 EXPECT_FALSE(verifyFloorCompletion(message));
}

TEST(ActiveResidual, FirstUnknownPrecedesOccupiedBlocker)
{
 octomap::OcTree tree(.1);
 for(int x:{0,1,3,4,5})tree.updateNode(octomap::point3d((x+.5)*.1,.05,.05),x==3);
 VisibilitySensor optics=sensor();optics.z=0;
 auto initial=traceObservationRay(tree,{.05,.05,.05,0},{.65,.05,.05},optics);
 ASSERT_EQ(initial.opportunity,RayOpportunity::UnknownPrefix);
 ASSERT_TRUE(initial.first_unknown);
 EXPECT_NEAR(tree.keyToCoord(*initial.first_unknown).x(),.25,.01);
 tree.updateNode(octomap::point3d(.25,.05,.05),false);
 EXPECT_EQ(traceObservationRay(tree,{.05,.05,.05,0},{.65,.05,.05},optics).opportunity,RayOpportunity::Blocked);
}

TEST(ActiveResidual, ObservationBandIgnoresUnrelatedHeightButNotMotionObstacle)
{
 auto pair=scene();
 auto evidence=beginMapEvidence(*pair,.5,1.5);
 evidence.spatial_band=std::make_pair(-.2,1.0);
 sealSpatialDependency(evidence,{0,0,0,5,3,0,0},*pair);
 auto live=std::make_shared<octomap::OcTree>(*pair->tree);
 live->updateNode(octomap::point3d(2.,1.,3.0),true);
 EXPECT_TRUE(spatialEvidenceCurrent(evidence,*pair,live.get()));
 live->updateNode(octomap::point3d(2.,1.,.35),true);
 EXPECT_FALSE(spatialEvidenceCurrent(evidence,*pair,live.get()));
}

TEST(ActiveResidual, NearVisitCanBeReusedAcrossRegionIdsUntilGeometryChanges)
{
 auto pair=scene();
 SpatialAttempt visit;
 auto cells=region(*pair).region.cells;
 visit.pose={3.2,1.5,0,0};visit.arrived=visit.fresh_cloud=true;
 visit.outcome=SpatialOutcome::ObservedNoGain;visit.visible_cells=cells;visit.expected_voxels={5,9};
 visit.observed_geometry=observationGeometryDigest(*pair,visit,.16,.55);
 ASSERT_NE(visit.observed_geometry,0u);
 auto candidate=visit;candidate.pose.x+=.04;candidate.visible_cells.pop_back();candidate.expected_voxels={5};
 EXPECT_TRUE(observationCoversCandidate(*pair,visit,candidate,.16,.55));
 candidate.expected_voxels={7};
 EXPECT_FALSE(observationCoversCandidate(*pair,visit,candidate,.16,.55));
 candidate.expected_voxels={5};
 auto updated=std::make_shared<octomap::OcTree>(*pair->tree);
 updated->updateNode(octomap::point3d(3.4,1.5,.35),true);pair->tree=updated;
 EXPECT_FALSE(observationCoversCandidate(*pair,visit,candidate,.16,.55));
}

TEST(ObservabilityProof, PartialCertificateCannotCompleteTheUnprovenRemainder)
{
 auto pair=scene();
 auto target=region(*pair);ASSERT_EQ(target.region.cells.size(),2u);
 ResidualRegion part;
 part.cells={target.region.cells.front()};part.id=sortedRegionIdentity(part.cells);
 part.area=target.region.area/2;part.state="verified_enclosed";
 target.verified_partitions={part};
 ActiveResidualBook book;book.regions[target.region.id]=target;
 const auto result=book.audit(180,{.5,1.5});
 ASSERT_EQ(result.regions.size(),2u);
 EXPECT_NEAR(result.remaining,target.region.area,1e-8);
 EXPECT_NEAR(result.pending,part.area,1e-8);
 EXPECT_FALSE(result.handoff());
 EXPECT_TRUE(book.next(180).has_value());
}

TEST(ObservabilityProof, ObservedDropOrStairTreadDoesNotExcludeUnknownSpaceBelow)
{
 auto p=scene();
 auto tree=std::make_shared<octomap::OcTree>(*p->tree);
 for(int x=31;x<=38;++x)for(int y=12;y<=19;++y) {
  const auto tread=octomap::point3d((x+.5)*.1,(y+.5)*.1,.75+(.1*(x-31)));
  tree->updateNode(tread,true);
 }
 p->tree=tree;
 ObservabilityModel optics{.21,.10,.15,.48,.16,0,0,.24};
 EXPECT_FALSE(verifyUnobservableVolume(*p,region(*p).region.cells,optics,Clock::now()+std::chrono::seconds(2)).proof);
 EXPECT_FALSE(observedClosedVolume(*p,region(*p).region.cells,.16,.48,.24,.12,Clock::now()+std::chrono::seconds(2)));
}

TEST(ObservabilityProof, ModelAndMapScopeChangesInvalidateWitness)
{
 auto fixture=chamber(Chamber::OffsetAperture);
 const auto proof=verifyUnobservableVolume(*fixture.pair,{fixture.target},fixture.model,Clock::now()+std::chrono::seconds(2));
 ASSERT_TRUE(proof.proof);
 const auto old=*fixture.pair;
 fixture.pair->version.scope.session="fresh-floor";
 EXPECT_FALSE(floorSpaceEvidenceCurrent(old,*fixture.pair));
 fixture.model.collision_radius=.06;
 EXPECT_FALSE(verifyUnobservableVolume(*fixture.pair,{fixture.target},fixture.model,Clock::now()+std::chrono::seconds(2)).proof);
}

TEST(ActiveResidual, LocalOrderCoversOriginalAnnulusOnceIncludingProjectedCells) {
 auto p=scene(120);
 auto r=region(*p);
 SurfaceSearchConfig c;c.infer_flat_support=true;
 auto result=planSpatialRegion(*p,r,{.5,1.5,.21,0},c,sensor(),{},0,5,4,4,1);
 ASSERT_TRUE(result.region.order);
 const auto & order=*result.region.order;
 std::set<int> expected;
 OccupancyGrid2d grid(p->floor);
 for(int i=0;i<120*30;++i) {
  const auto xy=grid.mapToWorld(i%120,i/120);
  for(int target:r.frontier) {
   auto t=grid.mapToWorld(target%120,target/120);
   const auto d=std::hypot(t.first-xy.first,t.second-xy.second);
   if(d>=.1 && d<=4.)expected.insert(i);
  }
 }
 EXPECT_EQ(order.size(),expected.size());
 EXPECT_EQ(std::set<int>(order.begin(),order.end()),expected);
 EXPECT_LT(order.size(),120u*30);
 auto next=planSpatialRegion(*p,result.region,{.5,1.5,.21,0},c,sensor(),{},0,5,4,4,1);
 EXPECT_EQ(result.region.order,next.region.order);
}
TEST(ActiveResidual, DispatchIsIndependentOfMovingStartAndRemoteMapEpochs) {
 auto p=scene(120);
 auto sent=beginMapEvidence(*p,.5,1.5);
 sent.start_x+=2.;
 ++p->version.source_digest;
 EXPECT_FALSE(residualExecutionCurrent(sent,*p));
 ++p->version.octomap_generation;
 ++p->version.floor_map_generation;
 ++p->version.floor_digest;
 EXPECT_TRUE(residualExecutionCurrent(sent,*p));
 ++p->version.scope.session_generation;
 EXPECT_FALSE(residualExecutionCurrent(sent,*p));
}
TEST(ActiveResidual, OriginChangeKeepsStanceFailuresAndObservedCoverage) {
 ActiveResidualBook book;
 auto & r=book.regions[1];r.region.id=1;r.enumerated=true;r.route_origin=std::make_pair(0.,0.);
 r.rejected={{2,SpatialOutcome::Occluded},{3,SpatialOutcome::NoRoute}};
 r.attempts[4].arrived=true;r.attempts[4].outcome=SpatialOutcome::ObservedNoGain;
 EXPECT_TRUE(book.changedOrigin(1.,0.,180.));
 ASSERT_EQ(r.rejected.size(),1u);
 EXPECT_EQ(r.rejected.front().first,2);
 EXPECT_TRUE(r.attempts.at(4).arrived);
 EXPECT_TRUE(r.schedulable(180.));
}
TEST(ActiveResidual, ChangedRouteKeepsLocalProgressAndRechecksFailedPaths) {
 SpatialRegion r;r.scan_remaining=9;r.cursor=17;r.spent=180;
 r.rejected={{6,SpatialOutcome::SupportUnverified},{7,SpatialOutcome::NoRoute}};
 r.attempts[8].arrived=true;r.attempts[8].outcome=SpatialOutcome::ObservedNoGain;
 r.attempts[9].outcome=SpatialOutcome::Ready;
 ActiveResidualBook::invalidateRoutes(r);
 EXPECT_EQ(r.scan_remaining,9);EXPECT_EQ(r.cursor,17);
 ASSERT_EQ(r.rejected.size(),1u);EXPECT_EQ(r.rejected.front().first,6);
 EXPECT_EQ(r.attempts.at(8).outcome,SpatialOutcome::ObservedNoGain);
 EXPECT_EQ(r.attempts.at(9).outcome,SpatialOutcome::NoRoute);
 EXPECT_TRUE(r.attempts.at(9).needsRetry(4));
 r.enumerated=true;
 EXPECT_TRUE(r.schedulable(180));EXPECT_FALSE(r.resolved());
}

TEST(ActiveResidual, LiveMapChangeRotatesOnlyOrderAndNeverTransfersProof) {
 ActiveResidualBook book;
 auto & current=book.regions[42];current.region.id=42;current.frontier={1,2};
 auto old=current;
 old.order=std::make_shared<const std::vector<int>>(std::vector<int>{2,3,4});
 old.cursor=2;old.enumerated=true;old.scan_remaining=0;
 old.attempts[4].outcome=SpatialOutcome::Ready;
 old.rejected={{3,SpatialOutcome::NoRoute}};
 ASSERT_TRUE(book.rotateSearch(old));
 EXPECT_EQ(current.cursor,2);EXPECT_EQ(current.scan_remaining,-1);
 EXPECT_FALSE(current.enumerated);EXPECT_TRUE(current.rejected.empty());EXPECT_TRUE(current.attempts.empty());
 current.frontier.push_back(5);EXPECT_FALSE(book.rotateSearch(old));
 current.frontier=old.frontier;current.region.state="verified_inaccessible";
 EXPECT_FALSE(book.rotateSearch(old));
}

TEST(ActiveResidual, LongWallAdvancesByVerifiedTransitWithoutObservingEarly) {
 constexpr int w=84;
 auto p=scene(w);
 auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
 auto tree=std::make_shared<octomap::OcTree>(*p->tree);
 for(int y=0;y<16;++y) {
  floor->data[y*w+49]=100;
  for(int z=0;z<9;++z)tree->setNodeValue(octomap::point3d(4.95,.05+.1*y,.05+.1*z),3.5f);
 }
 p->tree=tree;p->floor=floor;
 auto r=region(*p);
 const int cell=15*w+26;
 auto & view=r.attempts[cell];view.cell=cell;view.pose={2.65,1.55,0,0};
 view.outcome=SpatialOutcome::Ready;view.retries=1;
 SurfaceSearchConfig cfg;cfg.infer_flat_support=true;cfg.snap_radius=.15;
 ResidualPose body{7.05,1.15,.21,0};
 double remaining=1e6;int legs=0;
 for(int i=0;i<12;++i) {
  auto plan=planSpatialRegion(*p,r,body,cfg,sensor(),{},0,5,1,4,1);
  ASSERT_TRUE(plan.selected) << i << " timeout=" << plan.rejection.route_timeout;
  auto v=*plan.selected;ASSERT_EQ(v.cell,cell);
  EXPECT_LT(plan.route_ms,500.);
  if(!v.prefix){EXPECT_GE(legs,3);return;}
  EXPECT_FALSE(v.arrived);EXPECT_LT(v.remaining_arc,remaining);
  remaining=v.remaining_arc;
  body=*v.prefix;body.z+=cfg.support_reference_height;
  r.continuation=std::make_shared<SpatialAttempt>(v);++legs;
 }
 FAIL()<<"no final observation";
}

TEST(ActiveResidual, ReviewFailureIdentifiesMapEdgeProbeAndClearance) {
 auto p=scene();p->version.octomap_generation=42;
 SpatialAttempt v;v.pose={2.45,1.55,0,0};v.cell=774;v.ingress_review=1;v.visible_cells={784};
 const ResidualPose feet{.55,1.55,0,0},start{1.25,1.55,0,0};
 SurfaceSearchConfig c;c.infer_flat_support=false;c.clearance_margin=.04;c.narrow_clearance_margin=.01;
 auto check=[&](double x,bool hole,const char * reason,int segment) {
   octomap::OcTree live(*p->tree);
   if(hole) {
    for(double xx=x-.2;xx<=x+.2;xx+=.05)for(double y=1.2;y<1.9;y+=.05)
     live.setNodeValue(octomap::point3d(xx,y,-.05),-2.f);
   }else live.setNodeValue(octomap::point3d(x,1.55,.35),3.f);
   live.updateInnerOccupancy();
   ReviewTrace trace;trace.planned=41;
   auto failure=recheckReviewRoute(*p,live,{.55,1.55,.21,0},feet,v,{start,v.pose},c,sensor(),{},0,&trace);
   EXPECT_STREQ(failure,reason);
   EXPECT_EQ(trace.planned,41u);EXPECT_EQ(trace.current,42u);EXPECT_EQ(trace.map,1u);
   EXPECT_EQ(trace.segment,segment);EXPECT_GE(trace.motion.sample,0);
   EXPECT_NEAR(trace.motion.point.y,1.55,1e-6);
   if(hole){EXPECT_FALSE(trace.motion.center && trace.motion.probes>=3);}
 };
 check(.95,false,"start_connect_collision",0);
 check(1.85,false,"segment_collision",1);
 check(1.85,true,"segment_support",1);
 check(2.45,false,"stance_collision",-1);
}
TEST(ActiveResidual, ExpiredSearchAlwaysHasAnAttributedStage) {
 auto p=scene();auto r=region(*p);SurfaceSearchConfig c;
 auto result=planSpatialRegion(*p,r,{.5,1.5,.21,0},c,sensor(),{},0,0,4,4,1);
 ASSERT_FALSE(result.deadlines.empty());
 EXPECT_STREQ(result.deadlines.front().stage,"stance_filter");
 EXPECT_NE(result.search.first,nullptr);
 c.search_deadline=Clock::now();
 SurfaceGraph planner(*p->tree,c);
 EXPECT_THROW(planner.plan({.55,1.55,0,0},{2.,1.55,0,0}),SurfaceSearchTimeout);
 EXPECT_STREQ(planner.diagnostics().stage,"surface_snap");
 EXPECT_NE(planner.diagnostics().first,nullptr);
}

TEST(ActiveResidual, CommittedReplanDetoursAndReselectsOnLiveMapWithoutPrematureCoverage) {
 for(bool block_view:{false,true}) {
  auto p=scene();
  SpatialAttempt view;view.cell=776;view.pose={2.65,1.55,0,0};view.retries=1;
  view.ingress_review=7;view.visible_cells={784};view.remaining_arc=1.45;
  ResidualPose feet{1.25,1.55,0,0},body{1.25,1.55,.21,0};
  ResidualCommitment c{9,view,3,0};
  SurfaceSearchConfig cfg;cfg.infer_flat_support=true;cfg.support_reference_height=.21;
  auto live=std::make_shared<octomap::OcTree>(*p->tree);
  live->setNodeValue(octomap::point3d(block_view?2.65:1.95,1.55,.35),3.f);
  live->updateInnerOccupancy();
  ASSERT_NE(recheckReviewRoute(*p,*live,body,feet,view,{feet,view.pose},cfg,sensor(),{},0),nullptr);
  ProvisionalIngress proof;proof.entrances={784};
  SpatialPlan result;
  while(c.retry()) {
   SpatialRegion r;r.region.id=9;r.ingress_review=7;r.frontier={784};r.region.cells={785};
   r.continuation=std::make_shared<SpatialAttempt>(view);r.alternate=c.alternate;
   result=planSpatialRegion(*p,r,body,cfg,sensor(),{},0,5.,4,1,1,{},0.,
     {{2.05,.85,0,0}},{},live.get());
   EXPECT_TRUE(proof.observed.empty());
   if(result.selected)break;
   ASSERT_TRUE(block_view);
  }
  ASSERT_TRUE(result.selected);
  const auto & selected=*result.selected;
  EXPECT_EQ(c.alternate,block_view);
  EXPECT_EQ(selected.cell!=view.cell,block_view);
  EXPECT_TRUE(c.matches(result.region.region.id,selected.ingress_review));
  EXPECT_EQ(c.reject(selected),nullptr);
  ASSERT_FALSE(selected.prefix);
  ASSERT_EQ(recheckReviewRoute(*p,*live,body,feet,selected,result.selected_path,cfg,sensor(),{},0),nullptr);
  ASSERT_FALSE(result.selected_path.empty());
  auto last=result.selected_path.back();
  EXPECT_LT(std::hypot(last.x-selected.pose.x,last.y-selected.pose.y),1e-5);
  ASSERT_TRUE(ingressReviewRay(*live,selected.pose,OccupancyGrid2d(p->floor),784,sensor(),cfg));
  proof.recordScan({784});EXPECT_TRUE(proof.covered());
 }
}

TEST(ActiveResidual, FinalLegRechecksContinuousStanceInsteadOfArtificialVerticalEdge) {
 auto p=scene();
 SpatialAttempt v;v.pose={2.45,1.55,.008,0};v.cell=774;v.ingress_review=1;v.visible_cells={784};
 const ResidualPose feet{.55,1.55,0,0};
 SurfaceSearchConfig c;c.infer_flat_support=true;c.clearance_margin=.04;c.narrow_clearance_margin=.01;
 ASSERT_TRUE(configureSupportPlane(c,*p->tree,{.55,1.55,.21,0}));
 const auto path=SurfaceGraph(*p->tree,c).plan(feet,v.pose);
 ASSERT_GE(path.size(),2u);
 ASSERT_NEAR(v.pose.x,path.back().x,1e-8);
 ASSERT_NEAR(v.pose.y,path.back().y,1e-8);
 ASSERT_GT(std::abs(path.back().z-v.pose.z),1e-8);
 auto check=[&](const std::vector<ResidualPose> & route,const octomap::OcTree & live) {
  return recheckReviewRoute(*p,live,{.55,1.55,.21,0},feet,v,route,c,sensor(),{},0);
 };
 EXPECT_EQ(check(path,*p->tree),nullptr);
 auto stacked=path;stacked.back().z+=.10;
 EXPECT_NE(check(stacked,*p->tree),nullptr);
 octomap::OcTree obstacle(*p->tree);
 obstacle.setNodeValue(octomap::point3d(1.85,1.55,.35),3.f);
 obstacle.updateInnerOccupancy();
 EXPECT_STREQ(check(path,obstacle),"segment_collision");
}

TEST(ActiveResidual, PendingRefreshRetainsOnlyIdentityAndCountsCompletedInventories) {
 SpatialAttempt view;view.cell=42;view.ingress_review=8;view.visible_cells={55};
 ResidualCommitment lock{12,view,2,1.};
 using B=ResidualCommitment::Binding;
 EXPECT_EQ(lock.bind(false,true,false,true),B::Pending);
 EXPECT_TRUE(lock.region_only && lock.matches(12,8));EXPECT_TRUE(lock.view.visible_cells.empty());
 for(int i=0;i<20;++i)EXPECT_EQ(lock.bind(false,true,false,false),B::Pending);
 EXPECT_EQ(lock.bind(false,true,false,true),B::Pending);
 EXPECT_EQ(lock.bind(true,false,false,true),B::Ready);
 EXPECT_FALSE(lock.pending_refresh);EXPECT_EQ(lock.reached,2u);
 EXPECT_EQ(lock.bind(false,false,false,true),B::Retired);
 EXPECT_EQ(lock.bind(false,true,true,false),B::Terminal);
 EXPECT_EQ(lock.bind(false,true,false,false),B::Pending);
 EXPECT_EQ(lock.bind(false,true,false,true),B::Pending);
 EXPECT_EQ(lock.bind(false,true,false,true),B::Expired);
}

TEST(ActiveResidual, LockedViewPrefilterReportsDistinctFailures) {
 const std::vector<int> prior{11,12};
 EXPECT_STREQ(reviewViewFailure(true,{},&prior),"excluded_cell");
 EXPECT_STREQ(reviewViewFailure(false,{},&prior),"empty_visible_set");
 EXPECT_STREQ(reviewViewFailure(false,{13},&prior),"no_common_entrance");
 EXPECT_EQ(reviewViewFailure(false,{13,12},&prior),nullptr);
}

TEST(ActiveResidual, TemporaryVetoSkipsOnlyStationAndRetainsDualMapChecks) {
 auto p=scene();
 SpatialRegion task;task.region.id=9;task.ingress_review=7;
 task.region.cells={785};task.frontier={784};
 task.order=std::make_shared<const std::vector<int>>(std::initializer_list<int>{776,774});
 ResidualPose feet{1.25,1.55,0,0},body{1.25,1.55,.21,0};
 SurfaceSearchConfig cfg;cfg.infer_flat_support=true;cfg.support_reference_height=.21;
 auto live=std::make_shared<octomap::OcTree>(*p->tree);
 auto plan=[&]{return planSpatialRegion(*p,task,body,cfg,sensor(),{},0,5.,4,1,1,{},0.,{},{},live.get());};
 auto first=plan();
 ASSERT_TRUE(first.selected);
 ASSERT_TRUE(first.selected->cell==776 || first.selected->cell==774);
 const auto & pose=first.selected->pose;
 live->setNodeValue(octomap::point3d(pose.x,pose.y,.35),3.f);
 live->updateInnerOccupancy();
 ASSERT_NE(recheckReviewRoute(*p,*live,body,feet,*first.selected,first.selected_path,cfg,sensor(),{},0),nullptr);
 task.station_vetoes.insert(first.selected->cell);
 live=std::make_shared<octomap::OcTree>(*p->tree);
 auto next=plan();
 ASSERT_TRUE(next.selected);
 EXPECT_NE(next.selected->cell,first.selected->cell);
 EXPECT_EQ(next.region.attempts.count(first.selected->cell),0u);
 EXPECT_EQ(recheckReviewRoute(*p,*live,body,feet,*next.selected,next.selected_path,cfg,sensor(),{},0),nullptr);
}

TEST(ActiveResidual, DispatchTfUsesQueryCompletionTime) {
 const int64_t early=1000000000, latest=1200000000, after=1230000000;
 EXPECT_FALSE(dispatchTfFresh(early-latest));
 EXPECT_TRUE(dispatchTfFresh(after-latest));
 EXPECT_TRUE(dispatchTfFresh(-100000000));
 EXPECT_TRUE(dispatchTfFresh(500000000));
 EXPECT_FALSE(dispatchTfFresh(500000001));
 EXPECT_FALSE(dispatchTfFresh(-100000001));
}

TEST(ActiveResidual, DispatchBudgetAndSafety) {
 ResidualCommitment c;c.view.ingress_review=3;c.stations=1;
 EXPECT_FALSE(c.retryDispatch(false));
 EXPECT_TRUE(c.retryDispatch(true));EXPECT_TRUE(c.region_only);
 EXPECT_EQ(c.view.ingress_review,3);
 EXPECT_TRUE(c.retryDispatch(true));EXPECT_FALSE(c.retryDispatch(true));
}

TEST(ActiveResidual, EleventhLegRebindsOnlyTheSameLiveReview)
{
 SpatialAttempt v;v.ingress_review=8;v.cell=41;v.remaining_arc=1.8;
 ResidualCommitment lock{33,v,11,0};
 uint64_t epoch=4;
 auto p=scene();
 ProvisionalIngress r;r.cells={785,835};r.entrances={784,786};r.observed.insert(784);
 const FloorIngressModel model{.21,.10,.15,.48,.12,.16};
 const auto identity=reviewInputs(*p,r,model).identity;
 auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
 p->floor=f;f->data[1]=-1;
 auto next=v;next.prefix.reset();
 EXPECT_TRUE(lock.rebindCandidate(33,8,{786},{786},identity==reviewInputs(*p,r,model).identity,next,5,epoch));
 EXPECT_EQ(epoch,5u);EXPECT_EQ(lock.reached,11u);
 EXPECT_FALSE(lock.rebindCandidate(33,8,{786},{},true,next,6,epoch));
 EXPECT_FALSE(lock.rebindCandidate(33,8,{786},{787},true,next,6,epoch));
 f->data[785]=f->data[835]=0;
 EXPECT_FALSE(lock.rebindCandidate(33,8,{786},{786},identity==reviewInputs(*p,r,model).identity,next,6,epoch));
 EXPECT_EQ(epoch,5u);
 EXPECT_EQ(lock.bind(false,false,true,true),ResidualCommitment::Binding::Terminal);
}

TEST(ActiveResidual, OpenStraightTransitUsesLongerVerifiedPrefix)
{
 constexpr int w=84;
 auto p=scene(w);auto r=region(*p);
 const int cell=15*w+26;
 auto & view=r.attempts[cell];view.cell=cell;view.pose={2.65,1.55,0,0};
 view.outcome=SpatialOutcome::Ready;view.retries=1;
 SurfaceSearchConfig cfg;cfg.infer_flat_support=true;cfg.snap_radius=.15;
 ResidualPose body{7.05,1.15,.21,0};
 auto plan=planSpatialRegion(*p,r,body,cfg,sensor(),{},0,5,1,4,1);
 ASSERT_TRUE(plan.selected);ASSERT_TRUE(plan.selected->prefix);
 auto stop=*plan.selected->prefix;
 EXPECT_GT(std::hypot(stop.x-body.x,stop.y-body.y),1.);
 EXPECT_LE(std::hypot(stop.x-body.x,stop.y-body.y),1.8+1e-6);
 SurfaceGraph graph(*p->tree,cfg);
 auto path=graph.plan({body.x,body.y,0,body.yaw},stop);
 ASSERT_FALSE(path.empty());
 auto live=std::make_shared<octomap::OcTree>(*p->tree);
 EXPECT_TRUE(verifySurfacePath({{p->tree.get(),cfg},{live.get(),cfg}},path).effective_margin);
}

TEST(ActiveResidual, VisitedStartDoesNotBlockReviewDetourAcrossNearbyWall)
{
 constexpr int w=50;
 auto p=scene(w);
 auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
 auto tree=std::make_shared<octomap::OcTree>(*p->tree);
 for(int y=0;y<24;++y){
   floor->data[y*w+20]=100;
   for(int z=0;z<9;++z)
     tree->setNodeValue(octomap::point3d(2.05,.05+.1*y,.05+.1*z),3.5f);
 }
 tree->updateInnerOccupancy();p->tree=tree;p->floor=floor;
 SpatialRegion r;r.region.id=1;r.ingress_review=7;
 r.region.cells={15*w+35};r.frontier={15*w+34};
 constexpr int start=15*w+14,tried=15*w+25,goal=15*w+26;
 r.station_vetoes={start,tried};
 r.order=std::make_shared<std::vector<int>>(std::initializer_list<int>{tried,goal,goal+1});
 SurfaceSearchConfig c;c.infer_flat_support=true;c.snap_radius=.15;
 c.support_reference_height=.21;c.clearance_margin=.04;c.narrow_clearance_margin=.01;
 const ResidualPose body{1.45,1.55,.21,M_PI/2};
 auto plan=planSpatialRegion(*p,r,body,c,sensor(),{},0,5,1,1,1);
 ASSERT_TRUE(plan.selected);
 EXPECT_EQ(plan.selected->cell,goal);
 ASSERT_TRUE(plan.selected->prefix);
 EXPECT_GT(plan.selected->prefix->y,body.y);
 EXPECT_TRUE(plan.deadlines.empty());
 EXPECT_LT(plan.search.guide_nodes,1000u);
 EXPECT_EQ(recheckReviewRoute(*p,*tree,body,{body.x,body.y,0,body.yaw},*plan.selected,
   plan.selected_path,c,sensor(),{},0),nullptr);
 auto blocked=std::make_shared<octomap::OcTree>(*tree);
 const auto mid=plan.selected_path.at(plan.selected_path.size()/2);
 blocked->setNodeValue(octomap::point3d(mid.x,mid.y,.25),3.5f);
 blocked->updateInnerOccupancy();
 EXPECT_NE(recheckReviewRoute(*p,*blocked,body,{body.x,body.y,0,body.yaw},*plan.selected,
   plan.selected_path,c,sensor(),{},0),nullptr);
}

TEST(ActiveResidual, AlternateOwnsDispatchRetriesWithoutCreditingUnreachedPrefix)
{
 SpatialAttempt old;old.cell=10;old.ingress_review=2;old.remaining_arc=5.;
 ResidualCommitment lock{1,old,2,0};
 for(unsigned i=0;i<ResidualCommitment::max_reselections;++i) {
  ASSERT_TRUE(lock.retry());ASSERT_TRUE(lock.retry());
  ASSERT_TRUE(lock.retry());ASSERT_TRUE(lock.alternate);
  auto next=old;next.cell=20+i;next.prefix=ResidualPose{};next.remaining_arc=4.;
  ASSERT_TRUE(lock.adoptAlternate(next));
  EXPECT_TRUE(lock.station_vetoes.count(old.cell));
  EXPECT_FALSE(lock.alternate);EXPECT_EQ(lock.replans,0u);
  EXPECT_EQ(lock.view.cell,next.cell);EXPECT_EQ(lock.reached,2u);
  EXPECT_EQ(lock.reject(next),nullptr);
  EXPECT_TRUE(lock.matches(1,2));
 }
 ASSERT_TRUE(lock.retry());EXPECT_EQ(lock.view.cell,22);
 EXPECT_TRUE(lock.retry());EXPECT_FALSE(lock.retry());
}

TEST(ActiveResidual, LongJourneyOnlyCreditsDecreasingArcUntilFinalView)
{
 SpatialAttempt view;view.cell=22;view.prefix=ResidualPose{};view.remaining_arc=26.;
 ResidualCommitment lock{1,view,1,0};
 for(unsigned leg=2;leg<=24;++leg){
  ASSERT_LT(lock.reached,ResidualCommitment::max_prefixes);
  auto next=lock.view;
  EXPECT_STREQ(lock.reject(next),"arc_not_decreasing");
  next.remaining_arc-=.1;
  EXPECT_STREQ(lock.reject(next),"arc_not_decreasing");
  next.remaining_arc-=.9;
  ASSERT_EQ(lock.reject(next),nullptr);
  lock.view=next;++lock.reached;
 }
 auto final=lock.view;final.prefix.reset();
 EXPECT_EQ(lock.reject(final),nullptr);
}

TEST(ActiveResidual, LargeReviewRanksVisibleComponentWithoutDroppingTheTail) {
 auto p=scene(120);
 SpatialRegion r;r.region.id=1;r.ingress_review=3;
 r.frontier={15*120+34};r.region.cells={15*120+35};
 const ResidualPose body{1.95,1.55,.21,0},feet{1.95,1.55,0,0};
 SurfaceSearchConfig c;c.infer_flat_support=true;c.snap_radius=.15;
 c.clearance_margin=.04;c.narrow_clearance_margin=.01;
 auto mount=sensor();
 // Only the top ray can reach the far edge of this narrow viewing band.
 mount.min_pitch=std::atan(.28/.91);
 mount.max_pitch=std::atan(.28/.85);
 auto result=planSpatialRegion(*p,r,body,c,mount,{},0,5,4,1,1);
 ASSERT_TRUE(result.region.order);
 const auto & order=*result.region.order;
 ASSERT_GT(order.size(),2000u);
 EXPECT_EQ(std::set<int>(order.begin(),order.end()).size(),order.size());
 ASSERT_TRUE(result.selected);
 ASSERT_GT(result.gain_stances,0u);
 EXPECT_LT(result.gain_stances,order.size()/10);
 EXPECT_EQ(result.region.cursor,1);
 EXPECT_TRUE(result.deadlines.empty());
 const OccupancyGrid2d grid(p->floor);
 ASSERT_TRUE(configureSupportPlane(c,*p->tree,body));
 // Brute-force every center in the annulus, without the component or ray cache.
 // On this flat floor the nearest visible center is also straight-line reachable.
 double best=INFINITY;int winner=-1;size_t visible=0;
 for(int cell:order) {
   auto [x,y]=grid.mapToWorld(cell%120,cell/120);
   ResidualPose candidate{x,y,0,std::atan2(1.55-y,3.45-x)};
   if(!ingressReviewRay(*p->tree,candidate,grid,r.frontier.front(),mount,c))continue;
   if(!knownFreeBodyFootprint(grid,candidate,c))continue;
   ++visible;
   double distance=std::hypot(x-body.x,y-body.y);
   if(distance<best){best=distance;winner=cell;}
 }
 EXPECT_GT(visible,10u);
 EXPECT_EQ(winner,result.selected->cell);
 EXPECT_EQ(recheckReviewRoute(*p,*p->tree,body,feet,*result.selected,result.selected_path,
   c,mount,{},0),nullptr);
 auto changed=std::make_shared<octomap::OcTree>(*p->tree);
 changed->setNodeValue(octomap::point3d(result.selected->pose.x,result.selected->pose.y,.25),3.f);
 changed->updateInnerOccupancy();
 EXPECT_NE(recheckReviewRoute(*p,*changed,body,feet,*result.selected,result.selected_path,
   c,mount,{},0),nullptr);
}

TEST(ActiveResidual, ReviewComponentIsOnlyAPriorityNeverAnExclusion) {
 auto p=scene();
 auto grid=std::make_shared<nav_msgs::msg::OccupancyGrid>(*p->floor);
 for(int y=0;y<30;++y)grid->data[y*50+20]=100;
 p->floor=grid;p->version.floor_digest=floorDigest(*grid);
 SpatialRegion r;r.region.id=9;r.ingress_review=1;r.frontier={784};r.region.cells={785};
 SurfaceSearchConfig c;c.infer_flat_support=true;
 const auto result=planSpatialRegion(*p,r,{.55,1.55,.21,0},c,sensor(),{},0,5,1,1,1);
 ASSERT_TRUE(result.region.order);
 const auto & order=*result.region.order;
 EXPECT_NE(std::find(order.begin(),order.end(),774),order.end());
}
