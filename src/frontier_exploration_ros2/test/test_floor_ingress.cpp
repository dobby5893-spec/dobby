#include <gtest/gtest.h>
#include "frontier_exploration_ros2/floor_ingress_diagnostics.hpp"
#include <thread>

#include "frontier_exploration_ros2/active_residual.hpp"
#include "frontier_exploration_ros2/floor_termination.hpp"
#include "frontier_exploration_ros2/floor_inventory.hpp"
#include "frontier_exploration_ros2/floor_completion_v5.hpp"

namespace frontier_exploration_ros2
{
namespace
{
using Clock=std::chrono::steady_clock;

struct ObservedEntrance
{
  static constexpr int width=50, height=36;
  const std::pair<double,double> start{.45,.85};
  const FloorIngressModel model{.21,.10,.15,.48,.12,.16};
  nav_msgs::msg::OccupancyGrid::SharedPtr floor=std::make_shared<nav_msgs::msg::OccupancyGrid>();
  std::shared_ptr<octomap::OcTree> tree=std::make_shared<octomap::OcTree>(.05);

  // Only returns from the visible faces are inserted. There is no scene mesh;
  // the entire interior and the space above it are unobserved.
  explicit ObservedEntrance(int gap=0,bool spatial_hits=true)
  {
    floor->info.width=width;floor->info.height=height;floor->info.resolution=.05;
    floor->info.origin.orientation.w=1.;
    floor->data.assign(width*height,0);
    for(int y=9;y<=26;++y)for(int x=20;x<=40;++x) {
      const bool border=x==20 || x==40 || y==9 || y==26;
      floor->data[y*width+x]=border?100:-1;
      if(spatial_hits && border)wall(x,y,true);
    }
    open(gap);
  }

  void wall(int x,int y,bool occupied)
  {
    for(int layer=2;layer<9;++layer)
      tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(layer+.5)*.05),occupied?3.f:-2.f);
  }

  void open(int count)
  {
    for(int y=18-count/2;y<18-count/2+count;++y) {
      floor->data[y*width+20]=0;wall(20,y,false);
    }
  }

  PairedFloorMap pair() const
  {
    PairedFloorMap map;map.floor=floor;map.tree=tree;map.version={1,1,1,floorDigest(*floor)};
    return map;
  }

  ResidualLayout classified() const
  {
    const auto map=pair();
    OccupancyGrid2d grid(floor);
    const auto deadline=Clock::now()+std::chrono::seconds(1);
    auto layout=extractResidualLayout(grid,start,{},0,deadline);
    const auto ingress=inspectFloorIngress(map,start,model,deadline);
    EXPECT_TRUE(ingress.complete);
    classifyResidualIngress(layout,grid,ingress);
    return layout;
  }
};

TEST(FloorTermination, SplitsAConnectedUnknownComponentWithoutWideningTheRecord)
{
  ObservedEntrance fixture;
  std::fill(fixture.floor->data.begin(),fixture.floor->data.end(),0);
  const int cell=18*fixture.width+22;
  fixture.floor->data[cell]=fixture.floor->data[cell+1]=-1;
  const auto raw=fixture.floor->data;
  FloorTerminationMask terminal;
  terminal.reset("task-1",floorSchemaDigest(*fixture.floor),raw.size());
  terminal.accept({cell});
  const auto layout=extractResidualLayout(OccupancyGrid2d(fixture.floor),fixture.start,{},0,
    Clock::now()+std::chrono::seconds(1),{},[&](int x,int y) {
      return terminal.contains(y*fixture.width+x)?-1:0;
    });
  ASSERT_EQ(layout.work.size(),2u);
  EXPECT_EQ(layout.work[0].region.cells,std::vector<int>{cell});
  EXPECT_EQ(layout.work[0].proof,-1);
  EXPECT_EQ(layout.work[1].region.cells,std::vector<int>{cell+1});
  EXPECT_EQ(layout.work[1].proof,0);
  EXPECT_EQ(raw,fixture.floor->data);
  terminal.reset("task-2",floorSchemaDigest(*fixture.floor),raw.size());
  EXPECT_FALSE(terminal.contains(cell));
}

TEST(FloorTermination, RestoresOriginalGeometryAfterCurrentEntranceChanges)
{
  ObservedEntrance fixture;
  auto pair=std::make_shared<PairedFloorMap>(fixture.pair());
  pair->version.scope={"task-1","floor-session","slice",1};
  fixture.floor->header.frame_id="map";
  pair->version.floor_digest=floorDigest(*pair->floor);
  octomap_msgs::msg::Octomap message;
  ASSERT_TRUE(octomap_msgs::fullMapToMsg(*pair->tree,message));
  message.header.frame_id="map";
  pair->version.source_digest=octomapDigest(message);
  pair->source_stamp_ns=1000;
  const auto cells=fixture.classified().work.front().region.cells;
  const auto entrances=ingressReviewEntrances(OccupancyGrid2d(pair->floor),cells);
  const auto schema=floorSchemaDigest(*pair->floor);
  const auto root=std::filesystem::temp_directory_path()/
    ("go2-termination-test-"+std::to_string(Clock::now().time_since_epoch().count()));
  const FloorTerminationRecord first{pair,fixture.model,fixture.start,cells,entrances,pair->version.source_digest,0};
  ASSERT_TRUE(writeFloorTermination(root,first));
  ASSERT_TRUE(writeFloorTermination(root,{pair,fixture.model,fixture.start,cells,entrances,pair->version.source_digest,1000,terminationRecordName(first)}));
  const auto paths=floorTerminationFiles({root},"task-1",schema);
  ASSERT_EQ(paths.size(),1u);
  const auto persisted=readFloorTermination(paths.front(),"task-1",schema,fixture.model);
  ASSERT_TRUE(persisted);
  fixture.open(12);
  EXPECT_EQ(persisted->cells,cells);
  EXPECT_EQ(persisted->entrances,entrances);
  EXPECT_EQ(persisted->review_stamp,1000);
  EXPECT_FALSE(readFloorTermination(paths.front(),"task-2",schema,fixture.model));
  const auto current=inspectFloorIngress(fixture.pair(),fixture.start,fixture.model,
    Clock::now()+std::chrono::seconds(1));
  EXPECT_FALSE(current.excludes(cells));
  std::filesystem::remove(paths.front());
  std::filesystem::remove(root/terminationRecordName(first));
  std::filesystem::remove(root);
}

TEST(FloorTermination, IndependentVerifierLoadsFinalCertificateAndExactCells)
{
  ObservedEntrance fixture;
  fixture.floor->header.frame_id="map";
  auto pair=std::make_shared<PairedFloorMap>(fixture.pair());
  pair->version.scope={"verified-task","original-session","slice",1};
  octomap_msgs::msg::Octomap message;
  ASSERT_TRUE(octomap_msgs::fullMapToMsg(*pair->tree,message));
  message.header.frame_id="map";
  pair->version.source_digest=octomapDigest(message);
  pair->source_stamp_ns=1000;
  const auto cells=fixture.classified().work.front().region.cells;
  const auto entrances=ingressReviewEntrances(OccupancyGrid2d(pair->floor),cells);
  const auto directory=std::filesystem::temp_directory_path()/
    ("go2-verifier-test-"+std::to_string(Clock::now().time_since_epoch().count()));
  const FloorTerminationRecord first{pair,fixture.model,fixture.start,cells,entrances,pair->version.source_digest,0};
  ASSERT_TRUE(writeFloorTermination(directory,first));
  ASSERT_TRUE(writeFloorTermination(directory,{pair,fixture.model,fixture.start,cells,entrances,pair->version.source_digest,1000,terminationRecordName(first)}));
  fixture.open(12);
  FloorTerminationVerifier verifier;
  verifier.poll(*pair,fixture.model,{directory});
  EXPECT_FALSE(verifier.contains(cells.front()));
  for(int attempt=0;attempt<150 && !verifier.contains(cells.front());++attempt) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    verifier.poll(*pair,fixture.model,{directory});
  }
  EXPECT_TRUE(verifier.contains(cells.front()));
  EXPECT_FALSE(verifier.contains(1));
  pair->version.scope.task="new-task";
  verifier.poll(*pair,fixture.model,{directory});
  EXPECT_FALSE(verifier.contains(cells.front()));
  for(const auto & entry:std::filesystem::directory_iterator(directory))
    std::filesystem::remove(entry.path());
  std::filesystem::remove(directory);
}

TEST(FloorTermination, ProvisionalCellsPauseWorkWithoutAuthorizingHandoff)
{
  ObservedEntrance fixture;
  auto pair=fixture.pair();
  const auto schema=floorSchemaDigest(*pair.floor);
  FloorTerminationMask mask;
  mask.reset("task-1",schema,pair.floor->data.size());
  auto layout=fixture.classified();
  ASSERT_EQ(layout.work.size(),1u);
  auto & work=layout.work.front();
  const auto cells=work.region.cells;
  ProvisionalIngress review;
  review.cells=cells;
  review.entrances=ingressReviewEntrances(OccupancyGrid2d(pair.floor),cells);
  ASSERT_GT(review.entrances.size(),1u);
  const int id=mask.provision(review);
  ASSERT_GT(id,0);
  const auto original=pair.floor->data;
  mask.reset("task-1",schema,pair.floor->data.size());
  EXPECT_TRUE(mask.excluded(cells.front()));
  EXPECT_FALSE(mask.contains(cells.front()));
  EXPECT_EQ(mask.reviewOf(cells.front()),id);
  work.region.state="provisional_inaccessible";
  ActiveResidualBook book;
  book.sync(layout,pair,{},0.,.5);
  EXPECT_FALSE(book.next(30));
  EXPECT_FALSE(book.audit(30,fixture.start,fixture.model).handoff());
  EXPECT_FALSE(book.waitingForEvidence(30));
  auto & active=mask.reviews().at(id);
  active.recordScan({active.entrances.front()});
  EXPECT_FALSE(active.covered());
  active.recordScan(active.entrances);
  EXPECT_TRUE(active.covered());
  mask.release(id);
  EXPECT_FALSE(mask.excluded(cells.front()));
  EXPECT_EQ(original,pair.floor->data);
}

TEST(FloorTermination, CheckpointPreservesPartialReviewAndRejectsCorruption)
{
  const auto root=std::filesystem::temp_directory_path()/
    ("go2-review-progress-"+std::to_string(Clock::now().time_since_epoch().count()));
  const FloorIngressModel model{.21,.10,.15,.48,.12,.16};
  FloorTerminationMask original;
  original.reset("review-task",42,100);
  ProvisionalIngress value;
  value.cells={14,15};
  value.entrances={4,5};
  value.source_digest=22;
  value.source_generation=3;
  value.recordScan({4});
  value.last_scan=123;
  value.attempts=1;
  value.tried={22};
  value.witness="go2-ingress-review-task_42_provisional_123.cdr";
  ASSERT_GT(original.provision(value),0);
  ASSERT_TRUE(original.saveReviews(root,model));
  const auto path=root/"go2-ingress-review-task_42_reviews.cdr";
  FloorTerminationMask restored;
  restored.reset("review-task",42,100);
  ASSERT_TRUE(restored.loadReviews(path,model));
  ASSERT_EQ(restored.reviews().size(),1u);
  const auto & review=restored.reviews().begin()->second;
  EXPECT_EQ(review.attempts,1u);
  EXPECT_EQ(review.observed,std::set<int>{4});
  EXPECT_FALSE(review.covered());
  EXPECT_TRUE(restored.excluded(14));
  EXPECT_FALSE(restored.contains(14));
  {std::ofstream invalid(path,std::ios::app);invalid<<'x';}
  EXPECT_FALSE(restored.loadReviews(path,model));
  std::filesystem::remove(path);
  std::filesystem::remove(root);
}

TEST(FloorTermination, ATransientObservationDoesNotSealARegion)
{
  FloorTerminationMask terminal;
  terminal.reset("task-1",7,100);
  EXPECT_FALSE(terminal.observe(5,1,1.));
  EXPECT_FALSE(terminal.observe(5,1,2.));
  EXPECT_FALSE(terminal.observe(5,2,5.));
  terminal.retainObservations({});
  EXPECT_FALSE(terminal.observe(5,3,9.));
  EXPECT_FALSE(terminal.observe(5,4,13.));
  EXPECT_FALSE(terminal.observe(5,5,17.));
  EXPECT_TRUE(terminal.observe(5,6,21.));
}

TEST(FloorIngress, KnownFreeIslandWithUnobservedVolumeRemainsAnExplorationTask)
{
 ObservedEntrance fixture;
 std::fill(fixture.floor->data.begin(),fixture.floor->data.end(),0);
 fixture.tree->clear();
 for(int y=0;y<fixture.height;++y)for(int x=0;x<fixture.width;++x) {
  if(x==19)fixture.floor->data[y*fixture.width+x]=100;
  fixture.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,-.025),3.f);
  if(x<19)fixture.wall(x,y,false);
 }
 const auto pair=fixture.pair();
 const auto original=pair.floor->data;
 const auto deadline=Clock::now()+std::chrono::seconds(2);
 auto layout=extractResidualLayout(OccupancyGrid2d(pair.floor),fixture.start,{},0.,deadline);
 ASSERT_TRUE(layout.work.empty());
 const auto ingress=inspectFloorIngress(pair,fixture.start,fixture.model,deadline);
 ASSERT_TRUE(appendProjectionObservationTasks(layout,pair,ingress,{}, {},0.,deadline));
 ASSERT_FALSE(layout.work.empty());
 EXPECT_TRUE(std::all_of(layout.work.begin(),layout.work.end(),[](const auto & w){return w.projection_only;}));
 EXPECT_DOUBLE_EQ(layout.remaining,0.);
 EXPECT_EQ(pair.floor->data,original);
 msg::FloorCompletion claimed_complete;
 claimed_complete.start_x=fixture.start.first;claimed_complete.start_y=fixture.start.second;
 EXPECT_FALSE(physicalFloorInventoryCurrent(claimed_complete,pair,{},
   Clock::now()+std::chrono::seconds(1)));
 ActiveResidualBook book;
 book.sync(layout,pair,{},0.,.3);
 EXPECT_EQ(book.audit(10.,fixture.start).status(),CompletionStatus::INCOMPLETE);
}

TEST(FloorIngress, ProjectionInventoryRetainsObservedLandingWithoutAValidHeading)
{
 ObservedEntrance fixture;
 std::fill(fixture.floor->data.begin(),fixture.floor->data.end(),0);
 fixture.tree->clear();
 const int x=20,y=18;
 const int cell=y*fixture.width+x;
 fixture.floor->data[cell]=100;
 const octomap::point3d landing((x+.5)*.05,(y+.5)*.05,.275);
 fixture.tree->setNodeValue(landing,3.f);
 fixture.tree->setNodeValue(octomap::point3d(landing.x(),landing.y(),.325),-2.f);
 const auto pair=fixture.pair();
 const auto deadline=Clock::now()+std::chrono::seconds(2);
 auto layout=extractResidualLayout(OccupancyGrid2d(pair.floor),fixture.start,{},0.,deadline);
 const auto ingress=inspectFloorIngress(pair,fixture.start,fixture.model,deadline);
 ASSERT_TRUE(appendProjectionObservationTasks(layout,pair,ingress,{}, {},0.,deadline));
 ASSERT_EQ(layout.work.size(),1u);
 EXPECT_EQ(layout.work.front().frontier,std::vector<int>{cell});
 EXPECT_TRUE(layout.work.front().projection_only);
 EXPECT_DOUBLE_EQ(layout.remaining,0.);
 EXPECT_EQ(pair.floor->data[cell],100);
}

TEST(FloorIngress, StairHintRequiresIndependentLowerFloorExclusion)
{
 ObservedEntrance fixture;
 const auto layout=fixture.classified();
 ASSERT_EQ(layout.work.size(),1u);
 const auto & region=layout.work.front().region;
 auto mask=*fixture.floor;
 mask.data.assign(mask.data.size(),0);
 for(int cell:region.cells)mask.data[cell]=100;

 msg::FloorCompletion report;
 report.start_x=fixture.start.first;report.start_y=fixture.start.second;
 report.transition_area=report.remaining_area=region.area;report.transition_digest=floorDigest(mask);
 report.ingress_radius=fixture.model.radius;report.ingress_offset=fixture.model.offset;
 report.ingress_bottom=fixture.model.bottom;report.ingress_height=fixture.model.height;
 report.ingress_step=fixture.model.step;report.ingress_support_probe=fixture.model.support_probe;
 msg::FloorRegionEvidence proof;
 proof.region_id=region.id;proof.area=region.area;proof.classification=msg::FloorRegionEvidence::TRANSITION;
 proof.floor_cells.assign(region.cells.begin(),region.cells.end());
 report.regions.push_back(proof);
 const auto deadline=[] {return Clock::now()+std::chrono::seconds(1);};
 EXPECT_FALSE(completionIngressCurrent(report,fixture.pair(),fixture.model,deadline()));
 EXPECT_TRUE(completionIngressCurrent(report,fixture.pair(),fixture.model,deadline(),&mask));
 const auto historical=[](int){return true;};
 EXPECT_TRUE(completionIngressCurrent(report,fixture.pair(),fixture.model,deadline(),&mask,nullptr,historical));

 fixture.open(12);
 EXPECT_FALSE(completionIngressCurrent(report,fixture.pair(),fixture.model,deadline(),&mask));
 EXPECT_FALSE(completionIngressCurrent(report,fixture.pair(),fixture.model,deadline(),&mask,nullptr,historical));
}

TEST(FloorIngress, UncorroboratedCompletionCannotPassIndependentInventory)
{
 ObservedEntrance fixture(12);
 msg::FloorCompletion claimed_complete;
 claimed_complete.start_x=fixture.start.first;claimed_complete.start_y=fixture.start.second;
 const auto deadline=[] {return Clock::now()+std::chrono::seconds(1);};
 EXPECT_FALSE(physicalFloorInventoryCurrent(claimed_complete,fixture.pair(),{},deadline()));
 auto closed_without_proof=claimed_complete;
 closed_without_proof.remaining_area=.01;
 msg::FloorRegionEvidence claimed;
 claimed.classification=msg::FloorRegionEvidence::VERIFIED_ENCLOSED;
 claimed.area=.01;closed_without_proof.regions.push_back(claimed);
 EXPECT_FALSE(physicalFloorInventoryCurrent(closed_without_proof,fixture.pair(),{},deadline()));
}

TEST(FloorIngress, ObservedSolidBaseNeedsNoInteriorOrRoofEvidence)
{
  ObservedEntrance fixture;
  const auto layout=fixture.classified();
  ASSERT_EQ(layout.work.size(),1u);
  const auto & work=layout.work.front();
  EXPECT_EQ(work.region.state,"verified_inaccessible");
  EXPECT_TRUE(work.frontier.empty());
  for(int cell:work.region.cells)EXPECT_LT(fixture.floor->data[cell],0);
  EXPECT_EQ(fixture.tree->search(1.5,.85,.7),nullptr);
}

TEST(FloorIngress, CabinetOpeningNarrowerThanBodyCannotBeEntered)
{
  ObservedEntrance fixture(3);
  const auto layout=fixture.classified();
  ASSERT_EQ(layout.work.size(),1u);
  EXPECT_EQ(layout.work.front().region.state,"verified_inaccessible");
}

TEST(FloorIngress, WideOpeningKeepsRoomOrSpaceUnderTreadsInExploration)
{
  ObservedEntrance fixture(12);
  // Overhead hit projects into Floor Map; it cannot close the body passage.
  fixture.floor->data[18*fixture.width+20]=100;
  fixture.tree->setNodeValue(octomap::point3d(1.025,.925,.775),3.f);
  const auto layout=fixture.classified();
  ASSERT_EQ(layout.work.size(),1u);
  EXPECT_NE(layout.work.front().region.state,"verified_inaccessible");
  EXPECT_FALSE(layout.work.front().frontier.empty());
}

TEST(FloorIngress, EntranceOnOppositeSideCannotBeExcludedFromCurrentApproach)
{
  ObservedEntrance fixture;
  for(int y=12;y<24;++y) {
    fixture.floor->data[y*fixture.width+40]=0;fixture.wall(40,y,false);
  }
  const auto layout=fixture.classified();
  ASSERT_EQ(layout.work.size(),1u);
  EXPECT_NE(layout.work.front().region.state,"verified_inaccessible");
  ASSERT_FALSE(layout.work.front().frontier.empty());
  for(int cell:layout.work.front().frontier)EXPECT_EQ(cell%fixture.width,39);
}

TEST(FloorIngress, LowObstacleCannotCloseAllFeetHeights)
{
 ObservedEntrance fixture(0,false);
 for(int y=9;y<=26;++y)for(int x=20;x<=40;++x) {
   if(x!=20 && x!=40 && y!=9 && y!=26)continue;
   // The hit at z=.325 blocks the nominal cross-section. A continuous
   // alternative height just above it remains physically unruled out.
   for(int layer=2;layer<7;++layer)
     fixture.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(layer+.5)*.05),3.f);
 }
 const auto layout=fixture.classified();
 ASSERT_EQ(layout.work.size(),1u);
 EXPECT_NE(layout.work.front().region.state,"verified_inaccessible");
}

TEST(FloorIngress, RaisedObservedGroundReopensInsufficientHeightBarrier)
{
 ObservedEntrance fixture;
 for(int y=13;y<21;++y)for(int x=8;x<18;++x) {
   const float px=(x+.5)*.05f,py=(y+.5)*.05f;
   fixture.tree->setNodeValue(octomap::point3d(px,py,.275f),3.f);
   for(int layer=6;layer<17;++layer)
     fixture.tree->setNodeValue(octomap::point3d(px,py,(layer+.5)*.05f),-2.f);
 }
 const auto map=fixture.pair();
 const auto terrain=inspectFloorIngress(map,fixture.start,fixture.model,Clock::now()+std::chrono::seconds(2));
 EXPECT_TRUE(terrain.complete);
 EXPECT_TRUE(terrain.height_context_unverified);
 // The original wall is solid through .45 m. At .30 m the body clears
 // it, but the entire foot probe lies inside a solid column.
 EXPECT_TRUE(terrain.excludes({18*fixture.width+28}));
 // Expose a real .30 m top in the crossing. The raised approach must
 // now restore the route, even though the 2D projection stays occupied.
 for(int layer=6;layer<9;++layer)
   fixture.tree->setNodeValue(octomap::point3d(20.5*.05,18.5*.05,(layer+.5)*.05),-2.f);
 const auto reopened=inspectFloorIngress(fixture.pair(),fixture.start,fixture.model,
   Clock::now()+std::chrono::seconds(2));
 ASSERT_TRUE(reopened.complete);
 EXPECT_FALSE(reopened.excludes({18*fixture.width+28}));
}

TEST(FloorIngress, RaisedTerrainDoesNotInvalidateAClosedBarrierAcrossTheExpandedBand)
{
 ObservedEntrance fixture;
 for(int y=13;y<21;++y)for(int x=8;x<18;++x) {
   const float px=(x+.5)*.05f,py=(y+.5)*.05f;
   fixture.tree->setNodeValue(octomap::point3d(px,py,.275f),3.f);
   for(int layer=6;layer<17;++layer)
     fixture.tree->setNodeValue(octomap::point3d(px,py,(layer+.5)*.05f),-2.f);
 }
 for(int y=9;y<=26;++y)for(int x=20;x<=40;++x) {
   if(x!=20 && x!=40 && y!=9 && y!=26)continue;
   fixture.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,.475),3.f);
 }
 const auto terrain=inspectFloorIngress(fixture.pair(),fixture.start,fixture.model,
   Clock::now()+std::chrono::seconds(2));
 ASSERT_TRUE(terrain.complete);
 EXPECT_TRUE(terrain.height_context_unverified);
 EXPECT_TRUE(terrain.excludes({18*fixture.width+28}));
}

TEST(FloorIngress, RefinedCropCanCloseAThinGapWithoutRulingOutAnotherEntrance)
{
 ObservedEntrance fixture(7);
 auto pair=fixture.pair();
 const auto deadline=[] {return Clock::now()+std::chrono::seconds(2);};
 const OccupancyGrid2d grid(pair.floor);
 auto layout=extractResidualLayout(grid,fixture.start,{},0.,deadline());
 ASSERT_EQ(layout.work.size(),1u);
 const auto cells=layout.work.front().region.cells;
 auto ingress=inspectFloorIngress(pair,fixture.start,fixture.model,deadline());
 ASSERT_TRUE(ingress.complete);
 EXPECT_FALSE(ingress.excludes(cells));
 EXPECT_TRUE(refinedFloorIngressExcludes(pair,fixture.start,fixture.model,ingress,cells,deadline()));
 EXPECT_FALSE(refinedFloorIngressExcludes(pair,fixture.start,fixture.model,ingress,cells,Clock::now()));
 for(int y=13;y<23;++y) {
   fixture.floor->data[y*fixture.width+40]=0;
   fixture.wall(40,y,false);
 }
 pair=fixture.pair();
 ingress=inspectFloorIngress(pair,fixture.start,fixture.model,deadline());
 EXPECT_FALSE(refinedFloorIngressExcludes(pair,fixture.start,fixture.model,ingress,cells,deadline()));
}

TEST(FloorIngress, OrientationProofKeepsStraightTransitAndRejectsAnInsufficientWidth)
{
 ObservedEntrance fixture(6);
 auto model=fixture.model;
 model.radius=.22;model.offset=.17;
 auto pair=fixture.pair();
 const auto deadline=[] {return Clock::now()+std::chrono::seconds(2);};
 auto layout=extractResidualLayout(OccupancyGrid2d(pair.floor),fixture.start,{},0.,deadline());
 ASSERT_EQ(layout.work.size(),1u);
 const auto cells=layout.work.front().region.cells;
 auto ingress=inspectFloorIngress(pair,fixture.start,model,deadline());
 ASSERT_TRUE(ingress.complete);
 EXPECT_FALSE(ingress.excludes(cells));
 EXPECT_TRUE(refinedFloorIngressExcludes(pair,fixture.start,model,ingress,cells,deadline()));

 fixture.open(11);
 pair=fixture.pair();
 ingress=inspectFloorIngress(pair,fixture.start,model,deadline());
 EXPECT_FALSE(refinedFloorIngressExcludes(pair,fixture.start,model,ingress,cells,deadline()));
}

TEST(FloorIngress, OpeningBetweenCellCentresRemainsPossible)
{
 // A 40 cm opening exceeds the orientation-independent inner body width.
 // A coarse centre sample cannot certify this gap as blocked.
 ObservedEntrance fixture(8);
 const auto layout=fixture.classified();
 ASSERT_EQ(layout.work.size(),1u);
 EXPECT_NE(layout.work.front().region.state,"verified_inaccessible");
}

TEST(FloorIngress, ProjectionWithoutBodyHeightReturnsAndTimeoutStayUnverified)
{
  ObservedEntrance fixture(0,false);
  const auto layout=fixture.classified();
  ASSERT_EQ(layout.work.size(),1u);
  EXPECT_NE(layout.work.front().region.state,"verified_inaccessible");
  EXPECT_FALSE(layout.work.front().frontier.empty());
  const auto interrupted=inspectFloorIngress(fixture.pair(),fixture.start,fixture.model,Clock::now());
  EXPECT_FALSE(interrupted.excludes(layout.work.front().region.cells));
}

TEST(FloorIngress, ObservedDropDiffersFromUnknownSupport)
{
  ObservedEntrance fixture(12);
  fixture.floor->info.origin.position.z=-.31;
  // A shallow observed void alone does not cover the entire support
  // height range. Confirm that enlarging the observed volume adds proof.
  for(int x=32;x<48;++x)for(int y=16;y<32;++y)for(int z=-16;z<0;++z)
    fixture.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(z+.5)*.05),-2.f);
  fixture.tree->prune();
  auto insufficient=inspectFloorIngress(fixture.pair(),fixture.start,fixture.model,
    Clock::now()+std::chrono::seconds(1));
  ASSERT_TRUE(insufficient.complete);
  EXPECT_NE(insufficient.blocked[20*fixture.width+36],FloorIngress::ObservedDrop);
  EXPECT_EQ(insufficient.blocked[20*fixture.width+36],FloorIngress::NoPotentialSupport);
  for(int x=32;x<64;++x)for(int y=0;y<32;++y)for(int z=-32;z<0;++z)
    fixture.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(z+.5)*.05),-2.f);
  fixture.tree->prune();
  const auto ingress=inspectFloorIngress(fixture.pair(),fixture.start,fixture.model,Clock::now()+std::chrono::seconds(1));
  ASSERT_TRUE(ingress.complete);
  EXPECT_EQ(ingress.blocked[20*fixture.width+36],FloorIngress::ObservedDrop);
  EXPECT_NE(ingress.blocked[15*fixture.width+27],FloorIngress::ObservedDrop);
}

TEST(FloorIngress, NavigationFailureAndMissingSupportDoNotAuthorizeCompletion)
{
  ObservedEntrance fixture(12);
  const auto layout=fixture.classified();
  ActiveResidualBook book;book.sync(layout,fixture.pair(),{},0,.5);
  ASSERT_EQ(book.regions.size(),1u);
  auto & region=book.regions.begin()->second;
  region.enumerated=true;
  region.rejected.push_back({1,SpatialOutcome::SupportUnverified});
  EXPECT_FALSE(book.audit(180,fixture.start,fixture.model).handoff());
  region.attempts[1].outcome=SpatialOutcome::NavigationFailed;
  EXPECT_FALSE(book.audit(180,fixture.start,fixture.model).handoff());
}

TEST(FloorIngress, WidenedEntranceRestoresSchedulingAndInvalidatesReportWitness)
{
  ObservedEntrance fixture;
  ActiveResidualBook book;book.sync(fixture.classified(),fixture.pair(),{},0,.5);
  const auto audit=book.audit(180,fixture.start,fixture.model);
  ASSERT_EQ(audit.status(),CompletionStatus::VERIFIED_WITH_RESIDUALS);
  EXPECT_FALSE(book.next(180));

  msg::FloorCompletion report;
  report.protocol_version=5;
  report.completion_status=msg::FloorCompletion::VERIFIED_WITH_RESIDUALS;
  report.safe_start=report.complete_views=report.complete_routes=true;
  report.stable_samples=3;report.stable_seconds=10;
  report.remaining_area=audit.remaining;report.residual_area=audit.deferred;
  report.ingress_radius=fixture.model.radius;report.ingress_offset=fixture.model.offset;
  report.ingress_bottom=fixture.model.bottom;report.ingress_height=fixture.model.height;report.ingress_step=fixture.model.step;report.ingress_support_probe=fixture.model.support_probe;
  auto sealed=audit;
  sealResidualAudit(sealed,fixture.pair(),{},0,.5);
  setCompletionMapEvidence(report,sealed.map_evidence);
  report.region_count=1;
  auto & wire=report.regions.emplace_back();
  const auto & region=audit.regions.front();
  wire.classification=msg::FloorRegionEvidence::VERIFIED_INACCESSIBLE;
  wire.floor_cells.assign(region.cells.begin(),region.cells.end());
  wire.region_id=wire.dependency_id=region.id;wire.area=region.area;
  ASSERT_TRUE(verifyFloorCompletion(report));
  ASSERT_TRUE(completionMapEvidence(report));
  ASSERT_TRUE(completionIngressCurrent(report,fixture.pair(),fixture.model,Clock::now()+std::chrono::seconds(1)));

  auto wrong_model=fixture.model;wrong_model.radius+=.01;
  EXPECT_FALSE(completionIngressCurrent(report,fixture.pair(),wrong_model,Clock::now()+std::chrono::seconds(1)));
  fixture.open(12);
  EXPECT_FALSE(completionIngressCurrent(report,fixture.pair(),fixture.model,Clock::now()+std::chrono::seconds(1)));
  const auto historically_terminated=[&](int cell) {
    return std::binary_search(region.cells.begin(),region.cells.end(),cell);
  };
  EXPECT_TRUE(completionIngressCurrent(report,fixture.pair(),fixture.model,
    Clock::now()+std::chrono::seconds(1),nullptr,nullptr,historically_terminated));
  EXPECT_FALSE(completionIngressCurrent(report,fixture.pair(),fixture.model,
    Clock::now()+std::chrono::seconds(1),nullptr,nullptr,[](int){return false;}));
  fixture.floor->data[1]=-1;
  EXPECT_FALSE(completionIngressCurrent(report,fixture.pair(),fixture.model,
    Clock::now()+std::chrono::seconds(1),nullptr,nullptr,historically_terminated));
  fixture.floor->data[1]=0;
  book.sync(fixture.classified(),fixture.pair(),{},0,.5);
  EXPECT_TRUE(book.next(180));
  EXPECT_FALSE(book.audit(180,fixture.start,fixture.model).handoff());
}
TEST(FloorTermination, StableWitnessWaitDoesNotScanOrAuthorize)
{
  ObservedEntrance fixture;
  auto layout=fixture.classified();
  ASSERT_EQ(layout.work.size(),1u);
  auto & work=layout.work.front();
  work.region.state="awaiting_ingress";
  ActiveResidualBook book;
  book.sync(layout,fixture.pair(),{},0.,.5);
  EXPECT_FALSE(book.next(180.));
  EXPECT_TRUE(book.waitingForEvidence(180.));
  EXPECT_FALSE(book.audit(180.,fixture.start,fixture.model).handoff());
  fixture.open(12);
  book.sync(fixture.classified(),fixture.pair(),{},0.,.5);
  EXPECT_TRUE(book.next(180.));
}

TEST(FloorIngress, MeasuredTreadsCutAnUnmarkedPocketUntilSideEntranceOpens)
{
  ObservedEntrance f;
  auto hint=*f.floor;
  hint.data.assign(hint.data.size(),0);
  // Leave one unmarked unknown behind an elevated entrance. The other
  // three sides remain solid above the highest measured tread.
  for(auto & cost:f.floor->data)if(cost<0)cost=0;
  const int target=18*f.width+30;
  f.floor->data[target]=-1;
  const auto voxel=[&](int x,int y,int z,bool occupied) {
    f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(z+.5)*.05),occupied?3.f:-2.f);
  };
  for(int y=9;y<=26;++y) {
    for(int x=20;x<=40;++x)if(y==9 || y==26 || x==40)
      for(int z=9;z<=20;++z)voxel(x,y,z,true);
    if(y==9 || y==26)continue;
    for(int x:{15,20}) {
      const int top=x==15?7:9;
      voxel(x,y,top-1,true);
      for(int z=top;z<=top+10;++z)voxel(x,y,z,false);
      hint.data[y*f.width+x]=100;
    }
  }
  const auto deadline=[](){return Clock::now()+std::chrono::seconds(2);};
  const auto ingress=inspectFloorIngress(f.pair(),f.start,f.model,deadline(),&hint);
  ASSERT_TRUE(ingress.complete);
  EXPECT_EQ(hint.data[target],0);
  EXPECT_TRUE(verifiedTransitionCell(*f.floor,hint,ingress,target));
  const auto layout=extractFloorInventory(f.pair(),f.start,{},0,&hint,
    std::vector<int>(hint.data.size()),ingress,false,deadline());
  ASSERT_EQ(layout.work.size(),1u);
  ASSERT_TRUE(layout.work.front().stair);
  const auto & region=layout.work.front().region;
  msg::FloorCompletion report;
  report.start_x=f.start.first;report.start_y=f.start.second;
  report.transition_area=report.remaining_area=region.area;report.transition_digest=floorDigest(hint);
  report.ingress_radius=f.model.radius;report.ingress_offset=f.model.offset;
  report.ingress_bottom=f.model.bottom;report.ingress_height=f.model.height;
  report.ingress_step=f.model.step;report.ingress_support_probe=f.model.support_probe;
  msg::FloorRegionEvidence proof;
  proof.region_id=region.id;proof.area=region.area;proof.classification=msg::FloorRegionEvidence::TRANSITION;
  proof.floor_cells.assign(region.cells.begin(),region.cells.end());
  report.regions.push_back(proof);
  EXPECT_TRUE(completionIngressCurrent(report,f.pair(),f.model,deadline(),&hint));
  for(int y=12;y<24;++y) {
    for(int z=2;z<=20;++z)voxel(40,y,z,false);
    f.floor->data[y*f.width+40]=0;
  }
  EXPECT_FALSE(completionIngressCurrent(report,f.pair(),f.model,deadline(),&hint));
}

TEST(FloorInventory, RuntimeRebindCannotCertifyAuditOrHideAnEntranceChange)
{
  ObservedEntrance fixture;
  auto p=fixture.pair();
  const auto model=fixture.model;
  auto local=[&]() {return runtimeInventoryGeometry(p,fixture.start,model,{},0.);};
  auto full=[&]() {return floorInventoryGeometry(p,model);};
  FloorInventory entry;
  entry.layout.complete=entry.layout.projection_complete=true;
  entry.origin=fixture.start;
  entry.source=entry.runtime_version=p.version;
  entry.key=full();entry.runtime_key=local();entry.epoch=4;
  auto check=[&](){return inventoryUse(entry,p,model,fixture.start,4,full(),local());};
  EXPECT_EQ(check(),InventoryUse::Exact);
  fixture.tree->updateNode(octomap::point3d(.075,.075,.3),true);
  ++p.version.source_digest; ++p.version.octomap_generation;
  EXPECT_NE(full(),entry.key);
  EXPECT_EQ(check(),InventoryUse::Runtime);
  EXPECT_EQ(inventoryUse(entry,p,model,{.451,.851},4,full(),local()),InventoryUse::Runtime);
  EXPECT_EQ(inventoryUse(entry,p,model,fixture.start,5,full(),local()),InventoryUse::Miss);
  EXPECT_EQ(inventoryUse(entry,p,model,fixture.start,4,full(),local()+1),InventoryUse::Miss);
  entry.runtime_version=p.version;
  ++p.version.source_digest;
  EXPECT_EQ(check(),InventoryUse::Miss);
  ++p.version.octomap_generation;
  fixture.wall(20,18,false);
  EXPECT_EQ(check(),InventoryUse::Miss);
}
TEST(FloorInventory, OneChangedEntranceLeavesOtherSearchAndReviewRunnableOnly)
{
  ObservedEntrance f;
  f.floor->data.assign(f.width*f.height,0);
  f.tree->clear();
  FloorInventory item;
  std::vector<int> proofs(f.floor->data.size());
  for(int x:{4,24,44}) {
    const int i=f.width*18+x;
    f.floor->data[i]=-1;
    proofs[i]=x==44?7:0;
    item.layout.work.push_back({{uint64_t(i),.0025,proofs[i]?"provisional_inaccessible":"unverified",{i}},
      {i-1},false,proofs[i]});
  }
  auto p=f.pair();
  auto reach=auditReachability(OccupancyGrid2d(p.floor),beginMapEvidence(p,f.start.first,f.start.second));
  item.regional_keys=inventoryRegionKeys(item.layout,p,f.model,reach,nullptr,proofs);
  item.origin=f.start;item.source=item.runtime_version=p.version;
  item.key=11;item.runtime_key=5;
  auto select=[&](){return selectInventoryRegions(item,p,f.model,f.start,{},0.,nullptr,proofs);};
  f.wall(2,2,true);
  ++p.version.source_digest;++p.version.octomap_generation;
  EXPECT_EQ(select().layout.work.size(),3u);
  f.wall(5,18,true);
  ++p.version.source_digest;++p.version.octomap_generation;
  EXPECT_EQ(select().layout.work.size(),3u);  // 3D alone cannot revoke scheduling
  f.floor->data[18*f.width+5]=100;  // actual change of ingress topology
  ++p.version.floor_map_generation;p.version.floor_digest=floorDigest(*f.floor);
  auto view=select();
  EXPECT_EQ(view.pending,1u);
  ASSERT_EQ(view.layout.work.size(),2u);
  EXPECT_EQ(view.layout.work.back().proof,7);
  ActiveResidualBook book;
  book.sync(view.layout,p,{},0.,.4);
  EXPECT_EQ(book.next(5.),std::optional<uint64_t>(18*f.width+24));
  EXPECT_TRUE(reviewSlot(true,true,false));
  EXPECT_FALSE(view.layout.complete);
  EXPECT_EQ(inventoryUse(item,p,f.model,f.start,0,11,5),InventoryUse::Runtime);
  EXPECT_EQ(inventoryUse(item,p,f.model,f.start,0,11,0),InventoryUse::Miss);
  f.floor->data[18*f.width+25]=100;
  EXPECT_EQ(select().pending,2u);
  EXPECT_EQ(item.layout.work.size(),3u);
}

TEST(FloorInventory, RemoteOpeningAndNewProjectionInvalidateLocalBinding)
{
  ObservedEntrance f;
  auto p=f.pair();
  auto key=[&](){return runtimeInventoryGeometry(p,f.start,f.model,{},0.);};
  for(int y=0;y<f.height;++y)f.floor->data[y*f.width+12]=100;
  const auto closed=key();
  f.floor->data[12]=0;
  EXPECT_NE(closed,key());
  const auto open=key();
  f.floor->data[18*f.width+6]=-1;
  EXPECT_NE(open,key());
}

TEST(FloorIngress, RemoteJitterReusesOnlyUnchangedRefinementSeeds)
{
  ObservedEntrance fixture;
  auto pair=fixture.pair();
  FloorInventory inv;
  inv.layout=fixture.classified();
  inv.refinements.emplace(1,true);
  inv.origin={.061,.86};
  EXPECT_TRUE(inventoryOriginCurrent(inv,pair,fixture.model,{.093,.86}));
  EXPECT_FALSE(inventoryOriginCurrent(inv,pair,fixture.model,{.112,.86}));
  inv.origin={.811,.86};
  EXPECT_FALSE(inventoryOriginCurrent(inv,pair,fixture.model,{.84,.86}));
}

TEST(FloorIngress, DiagnosticSeparatesBoundaryDetourAndExternalSeedsWithoutChangingCut) {
  FloorIngress g;g.complete=g.bounded_complete=true;
  g.possible.assign(35,0);
  for(int i:{14,15,16,17,18,19})g.possible[i]=1;
  g.nominal_possible=g.ordinary_possible=g.possible;
  detail::HeightDomains domains(35,{{0.,0.}});
  std::vector<int8_t> mask(35);
  std::vector<uint8_t> inside(35,1);inside[17]=0;
  auto run=[&]{return diagnoseIngressSources(g,domains,7,5,15,0.,.12,mask,inside);};
  auto d=run();
  std::ostringstream rows;d.csv(rows);
  const auto csv=rows.str();
  EXPECT_EQ(std::count(csv.begin(),csv.end(),'\n'),36);
  EXPECT_NE(csv.find("\n19,0,1,1\n"),std::string::npos);
  EXPECT_FALSE(d.in_bounds_only[19]);EXPECT_TRUE(d.out_of_bounds_bypass[19]);
  EXPECT_TRUE(d.border_seed[19]);EXPECT_TRUE(d.in_bounds_only[16]);
  EXPECT_TRUE(d.out_of_bounds_bypass[16]);
  g.possible[14]=0;
  EXPECT_FALSE(run().border_seed[19]);
  domains[17]={{.3,.4}};
  EXPECT_FALSE(run().out_of_bounds_bypass[19]);
  domains[17]={{0.,0.}};mask[17]=90;
  EXPECT_FALSE(run().out_of_bounds_bypass[19]);
  EXPECT_TRUE(g.behind_stairs.empty());
}

TEST(FloorIngress, UnmarkedUpperLandingRequiresEveryEntranceToCrossMeasuredStairs)
{
  FloorIngress g;
  g.complete=g.bounded_complete=true;
  g.possible.resize(35);g.nominal_possible.resize(35);g.ordinary_possible.resize(35);
  for(int i=15;i<=19;++i)g.possible[i]=1;
  g.ordinary_possible[15]=g.nominal_possible[15]=1;
  std::vector<uint8_t> steps(35);
  steps[17]=1;
  nav_msgs::msg::OccupancyGrid floor,mask;
  floor.data.assign(35,-1);mask.data.assign(35,0);mask.data[17]=100;
  auto landing=[&](){
    g.behind_stairs=stairCut(g,7,5,15,steps);
    return verifiedTransitionCell(floor,mask,g,19);
  };
  EXPECT_TRUE(landing());
  EXPECT_FALSE(verifiedStairColumn(floor,mask,g,19));
  g.possible[10]=1;EXPECT_FALSE(landing());  // diagonal detour
  steps[10]=1;EXPECT_TRUE(landing());       // second stair entrance
  g.nominal_possible[10]=1;EXPECT_FALSE(landing()); // underneath
  g.nominal_possible[10]=0;g.ordinary_possible[19]=1;EXPECT_FALSE(landing());
  g.ordinary_possible[19]=0;g.possible[20]=1;EXPECT_FALSE(landing()); // grid edge
  g.possible[20]=0;g.possible[18]=0;EXPECT_FALSE(landing()); // disconnected
  g.possible[18]=1;g.complete=false;EXPECT_FALSE(landing());
}

TEST(FloorIngress, PortalNeedsMeasuredCollisionAcrossWholeHeightBand)
{
  detail::StairPortals gates;gates.reset(5,5);
  // East and north cells meet at vertex (2,2); both centres may be free.
  gates.add(12,.22,.22,.04,.04,.18*.18,-.3,.3);
  EXPECT_FALSE(gates.open(7,-1,1,{0,0},{0,.1},.12));
  EXPECT_FALSE(gates.open(11,1,-1,{0,0},{0,.1},.12));
  EXPECT_TRUE(gates.open(7,-1,1,{.35,.4},{.4,.5},.12));
  EXPECT_TRUE(gates.open(11,1,0,{0,0},{0,0},.12));
}

TEST(FloorIngress, MeasuredSectionAndSolidFacesKeepUnknownInteriorButNeverSealOpenRooms)
{
  for(int variant=0;variant<4;++variant) {
    ObservedEntrance f(14,false);
    for(int y=0;y<f.height;++y)for(int x=0;x<f.width;++x) {
      if(x<20 || x>40 || y<9 || y>26)continue;
      if(x!=40 && y!=9 && y!=26)continue;
      if(variant==1 && x==40 && y>10 && y<25)continue;
      if(variant==2 && y==26 && x>21 && x<39)continue;
      if(variant==3 && x==40) {
        f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,1.025),3.f);
      }else f.wall(x,y,true);
    }
    auto hint=*f.floor;hint.data.assign(f.width*f.height,0);
    for(int y=9;y<=26;++y)hint.data[y*f.width+20]=90;
    const int landing=18*f.width+30;
    hint.data[landing]=100;
    auto check=[&] {
      const auto g=inspectFloorIngress(f.pair(),f.start,f.model,Clock::time_point::max(),&hint);
      EXPECT_TRUE(g.complete);
      return verifiedTransitionCell(*f.floor,hint,g,landing);
    };
    EXPECT_EQ(check(),variant==0)<<variant;
    EXPECT_EQ(f.floor->data[landing],-1);
  }
}

TEST(FloorIngress, LowMeasuredSectionSeparatesLandingButNotFlatSidePassage)
{
  FloorIngress g;
  g.complete=g.bounded_complete=true;
  g.possible.resize(63);
  for(int i=28;i<=34;++i)g.possible[i]=1;
  g.nominal_possible=g.ordinary_possible=g.possible;
  std::vector<uint8_t> mask(63);
  mask[31]=2;
  const auto cut=[&](){return stairCut(g,9,7,28,mask);};
  EXPECT_TRUE(cut()[34]);
  EXPECT_FALSE(cut()[29]);
  g.possible[22]=1;
  EXPECT_FALSE(cut()[34]);
  g.possible[22]=0;
  mask[31]=1;
  EXPECT_FALSE(cut()[34]);
}

TEST(FloorIngress, ZeroFrontierRingRequiresContinuousThreeDimensionalBarrier)
{
  ObservedEntrance f;
  const auto pair=f.pair();
  FloorIngress g;g.complete=true;g.low_feet=-.24;g.high_feet=.24;
  std::vector<int> cells;
  for(int y=10;y<26;++y)for(int x=21;x<40;++x)cells.push_back(y*f.width+x);
  auto closed=[&]{return closedIngressRing(pair,f.start,f.model,g,cells,Clock::time_point::max());};
  EXPECT_TRUE(closed());
  EXPECT_FALSE(closedIngressRing(pair,{1.5,.8},f.model,g,cells,Clock::time_point::max()));
  for(int y=11;y<25;++y)f.wall(20,y,false);
  EXPECT_FALSE(closed());
}

TEST(FloorIngress, ProjectionClosesOnlyWithObservedCollisionAcrossWholeCell)
{
 ObservedEntrance f;
 f.tree->clear();
 std::fill(f.floor->data.begin(),f.floor->data.end(),0);
 f.floor->data[18*f.width+20]=100;
 for(float z:{-.025f,.025f})f.tree->setNodeValue(octomap::point3d(1.025,.925,z),z<0?3.f:-2.f);
 auto count=[&]{
   const auto pair=f.pair();
   auto deadline=Clock::now()+std::chrono::seconds(2);
   auto layout=extractResidualLayout(OccupancyGrid2d(pair.floor),f.start,{},0.,deadline);
   FloorIngress ingress;ingress.complete=true;ingress.possible.assign(f.floor->data.size(),1);
   go2_surface_3d_planner::SurfaceSearchConfig cfg;
   cfg.collision_radius=f.model.radius;cfg.cylinder_offset=f.model.offset;
   EXPECT_TRUE(appendProjectionObservationTasks(layout,pair,ingress,cfg,{},0.,deadline));
   return layout.work.size();
 };
 EXPECT_EQ(count(),1u);
 f.tree->updateNode(octomap::point3d(1.075,.925,.325),true);
 EXPECT_EQ(count(),0u);
}

TEST(FloorInventory, UpperStoreyNoiseReusesSchedulingOnly)
{
  ObservedEntrance f;
  auto p=f.pair();
  auto local=[&]{return runtimeInventoryGeometry(p,f.start,f.model,{},0.);};
  FloorInventory inv;
  inv.source=inv.runtime_version=p.version;
  inv.key=floorInventoryGeometry(p,f.model);
  inv.runtime_key=local();inv.origin=f.start;
  f.tree->updateNode(octomap::point3d(1.025,.925,4.),true);
  ++p.version.source_digest;++p.version.octomap_generation;
  EXPECT_EQ(inv.runtime_key,local());
  EXPECT_EQ(InventoryUse::Runtime,inventoryUse(inv,p,f.model,f.start,0,inv.key,local()));
  EXPECT_FALSE(reviewSlot(false,false,false));
  EXPECT_TRUE(reviewSlot(true,true,false));
  EXPECT_FALSE(reviewSlot(true,true,true));
  EXPECT_TRUE(reviewSlot(true,false,true));
}

TEST(FloorIngress, ReviewReservationOwnsMeasuredTransitionEdge)
{
  ObservedEntrance f;
  auto hint=*f.floor;
  const auto edge=std::find(f.floor->data.begin(),f.floor->data.end(),-1);
  ASSERT_NE(edge,f.floor->data.end());
  const int cell=edge-f.floor->data.begin();
  FloorIngress g;
  g.complete=g.bounded_complete=true;
  g.possible.assign(hint.data.size(),1);
  g.nominal_possible.assign(hint.data.size(),0);
  g.ordinary_possible.assign(hint.data.size(),0);
  hint.data.assign(hint.data.size(),0);
  hint.data[cell]=100;
  const bool raw=verifiedTransitionCell(*f.floor,hint,g,cell);
  ASSERT_TRUE(raw);
  for(int owner:{0,1,-1}) {
    std::vector<int> proofs(hint.data.size());
    proofs[cell]=owner;
    auto layout=extractFloorInventory(f.pair(),f.start,{},0,&hint,proofs,g,false,
      Clock::now()+std::chrono::seconds(2));
    ASSERT_TRUE(layout.complete);
    const auto it=std::find_if(layout.work.begin(),layout.work.end(),[&](const auto & w){
      return std::find(w.region.cells.begin(),w.region.cells.end(),cell)!=w.region.cells.end();
    });
    ASSERT_NE(it,layout.work.end());
    EXPECT_EQ(it->stair,transitionOwner(raw,owner!=0));
    EXPECT_EQ(it->proof,owner);
  }
}

TEST(FloorIngress, UpperProjectionCannotHideOrdinaryBypass)
{
  auto floor=nav_msgs::msg::OccupancyGrid{};
  floor.data={-1,-1,100};
  auto hint=floor;hint.data={100,100,100};
  FloorIngress ingress;
  ingress.complete=ingress.bounded_complete=true;
  ingress.possible={1,1,1};
  ingress.nominal_possible={0,0,0};
  ingress.ordinary_possible={1,0,0};
  EXPECT_FALSE(verifiedTransitionCell(floor,hint,ingress,0));
  EXPECT_TRUE(verifiedTransitionCell(floor,hint,ingress,1));
  EXPECT_FALSE(verifiedTransitionCell(floor,hint,ingress,2));
  EXPECT_TRUE(verifiedStairColumn(floor,hint,ingress,2));
  ingress.nominal_possible[2]=1;
  EXPECT_FALSE(verifiedStairColumn(floor,hint,ingress,2));
}

}  // namespace
}  // namespace frontier_exploration_ros2

namespace frontier_exploration_ros2 {
TEST(FloorIngress, AdjacentBandsRequireAnActualStepNotAnXYOrYawShortcut)
{
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(1);
  detail::HeightDomains cells{{{0,0}},{{.10,.10},{.40,.45}},{{.48,.48}}};
  auto run=[&](){return detail::floodFeet(cells,3,1,1,0,0.,.12,false,
    [](int){return true;},deadline);};
  EXPECT_EQ(run(),(std::vector<uint8_t>{1,1,0}));
  cells[2]={{.20,.20}};
  EXPECT_EQ(run(),(std::vector<uint8_t>{1,1,1}));
  cells={{{0.,0.}},{{.10,.10}},{{.20,.20}},{{.20,.20}}};
  EXPECT_EQ(detail::floodFeet(cells,2,1,2,0,0.,.12,false,
    [](int){return true;},deadline),(std::vector<uint8_t>{1,0}));
}

TEST(FloorIngress, OverheadProjectionAdmitsFlatTransitButNotDiscontinuousRaisedExit)
{
  auto floor=std::make_shared<nav_msgs::msg::OccupancyGrid>();
  floor->info.resolution=.05;floor->info.width=21;floor->info.height=11;
  floor->info.origin.orientation.w=1.;floor->data.assign(231,100);
  const FloorIngressModel model{.04,0.,.15,.48,.12,.16};
  auto run=[&](int rise){
    auto tree=std::make_shared<octomap::OcTree>(.05);
    auto put=[&](int x,int y,int z,bool occupied){
      tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(z+.5)*.05),occupied?3.f:-2.f);
    };
    for(int y=0;y<11;++y)for(int x=0;x<21;++x) {
      if(!x || !y || x==20 || y==10){
        for(int z=0;z<=22;++z)put(x,y,z,true);
        continue;
      }
      if(x<10){put(x,y,-1,true);put(x,y,10,true);}
      else {
        const int top=x==17 && rise==9?7:rise;
        for(int z=0;z<top;++z)put(x,y,z,true);
        for(int z=top;z<=20;++z)put(x,y,z,false);
      }
    }
    tree->updateInnerOccupancy();
    PairedFloorMap pair;pair.floor=floor;pair.tree=tree;
    return inspectFloorIngress(pair,{.175,.275},model,
      std::chrono::steady_clock::now()+std::chrono::seconds(1));
  };
  auto small=run(2),high=run(9);
  ASSERT_TRUE(small.complete && high.complete);
  EXPECT_TRUE(small.possible[5*21+14]);
  EXPECT_TRUE(high.possible[5*21+8]);
  EXPECT_GT(high.high_feet,.40);
  EXPECT_FALSE(high.blocked[5*21+14]);
  EXPECT_FALSE(high.possible[5*21+14]);
}
}

namespace frontier_exploration_ros2 {
TEST(FloorInventory, PeripheralRayAndTreeDepthDoNotCertifyOrStarveReview)
{
  ObservedEntrance f;
  auto p=f.pair();
  const int i=18*f.width+21;
  std::vector<int> proofs(p.floor->data.size());proofs[i]=7;
  FloorInventory item;
  item.layout.work.push_back({{uint64_t(i),.0025,"provisional_inaccessible",{i}},{i-1},false,7});
  auto reach=auditReachability(OccupancyGrid2d(p.floor),beginMapEvidence(p,f.start.first,f.start.second));
  item.regional_keys=inventoryRegionKeys(item.layout,p,f.model,reach,nullptr,proofs,false,&item.binding_cells);
  item.origin=f.start;item.source=item.runtime_version=p.version;
  item.key=11;item.runtime_key=5;
  auto select=[&](){return selectInventoryRegions(item,p,f.model,f.start,{},0.,nullptr,proofs);};
  f.wall(18,17,false);f.tree->expand();
  ++p.version.octomap_generation;++p.version.source_digest;
  EXPECT_EQ(select().pending,0u);
  f.wall(18,17,true);f.tree->prune();
  ++p.version.octomap_generation;++p.version.source_digest;
  auto view=select();
  ASSERT_EQ(view.layout.work.size(),1u);
  EXPECT_EQ(view.layout.work.front().proof,7);
  EXPECT_FALSE(view.layout.complete);
  EXPECT_EQ(inventoryUse(item,p,f.model,f.start,0,11,5),InventoryUse::Runtime);
  proofs[i]=0;EXPECT_EQ(select().pending,1u);
  EXPECT_STREQ(select().changes.at(i).field,"ownership");
  proofs[i]=7;f.floor->data[i-1]=0;EXPECT_EQ(select().pending,1u);
  EXPECT_EQ(select().changes.at(i).cell,i-1);EXPECT_STREQ(select().changes.at(i).field,"floor_state");
}
}

namespace frontier_exploration_ros2 {
TEST(FloorIngress, LoopCannotGainHeightOverMeasuredAir)
{
  octomap::OcTree tree(.05);
  for(int i=0;i<8;++i)for(int j=0;j<2;++j)for(int k=-5;k<18;++k) {
    const int top=i<4?0:i<6?2:12;
    tree.setNodeValue(octomap::point3d((i+.5)*.05,(j+.5)*.05,(k+.5)*.05),k<top?3.f:-2.f);
  }
  tree.updateInnerOccupancy();
  auto run=[&](const detail::HeightDomains & domains) {
    return detail::floodFeet(domains,4,1,1,0,0.,.12,false,
      [](int){return true;},Clock::now()+std::chrono::seconds(1));
  };
  detail::HeightDomains domains{{{0.,.6}},{{0.,.6}},{{.1,.6}},{{.6,.6}}};
  EXPECT_EQ(run(domains).back(),1);
  for(int i=0;i<4;++i)
    domains[i]=detail::potentialFeet(tree,i*.1,0.,.1,{0.,.75},.16);
  EXPECT_EQ(run(domains),(std::vector<uint8_t>{1,1,1,0}));
  EXPECT_TRUE(detail::potentialFeet(tree,0.,0.,.1,{.4,.6},.16).empty());
  EXPECT_FALSE(detail::potentialFeet(tree,1.,0.,.1,{.4,.6},.16).empty());
  tree.prune();
  EXPECT_EQ(detail::potentialFeet(tree,0.,0.,.1,{0.,.75},.16),domains.front());
}
}

namespace frontier_exploration_ros2 {
TEST(StairGeometry, WideBypassStepAndSuspendedProjectionRemainOpen)
{
  for(int variant=0;variant<3;++variant){
    ObservedEntrance f(14,false);
    const int gap=variant==1?14:13;
    for(int x=0;x<f.width;++x)for(int y=0;y<f.height;++y){
      if(y==8 || y==9+gap)f.wall(x,y,true);
      if(y<9 || y>=9+gap)continue;
      const double top=variant==1 && x>=22?.10:0.;
      f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,top-.025),3.f);
      if(variant==2){
        f.floor->data[y*f.width+x]=100;
        for(int k=0;k<12;++k)
          f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,.05*k+.025),-2.f);
        f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,.625),3.f);
      }
    }
    auto hint=*f.floor;hint.data.assign(f.width*f.height,0);
    const int target=15*f.width+36;
    f.floor->data[target]=-1;hint.data[target]=100;
    hint.data[7*f.width+19]=90;
    detail::StairEvidence trace;
    auto g=inspectFloorIngress(f.pair(),f.start,f.model,Clock::time_point::max(),&hint,&trace);
    ASSERT_TRUE(g.complete);
    const auto reachable=detail::floodFeet(trace.domains,f.width,f.height,1,17*f.width+9,
      0.,f.model.step,false,[](int){return true;},Clock::time_point::max(),&trace.portals,&trace.barriers);
    ASSERT_TRUE(reachable[target])<<variant;
    ASSERT_TRUE(trace.coupling);
    EXPECT_TRUE(trace.coupling->flood(17*f.width+9,false,[&](int i){return hint.data[i]!=90;})[target])<<variant;
    EXPECT_FALSE(verifiedTransitionCell(*f.floor,hint,g,target));
    const auto again=inspectFloorIngress(f.pair(),f.start,f.model,Clock::time_point::max(),&hint);
    EXPECT_EQ(g.behind_stairs,again.behind_stairs);
  }
}
TEST(StairGeometry, NoLeapThroughKnownSweptBarrier)
{
  detail::StairBarriers forbidden(2,{{.03,.07}});
  bool open=false;
  detail::sweepBands(&forbidden,0,1,{0.,.01},.09,.11,[&](double,double){open=true;});
  EXPECT_FALSE(open);
  forbidden[1].clear();
  detail::sweepBands(&forbidden,0,1,{0.,.01},.09,.11,[&](double,double){open=true;});
  EXPECT_TRUE(open);
}
}

namespace frontier_exploration_ros2 {
TEST(StairGeometry, ExteriorSeedCanOnlyBeDiscountedBehindMeasuredIndoorShell)
{
  for(int variant=0;variant<4;++variant){
    ObservedEntrance f(14,false);
    f.floor->data.assign(f.width*f.height,-1);
    auto hint=*f.floor;hint.data.assign(f.width*f.height,0);
    // The far side of the partition and the platform interior remain unknown.
    for(int y=0;y<f.height;++y)for(int x=0;x<f.width;++x){
      if(x<2 || x>24 || y<2 || y>33)continue;
      if(x==24 && y>=10 && y<26){hint.data[y*f.width+x]=90;continue;}
      if(x!=2 && x!=24 && y!=2 && y!=33)continue;
      if(variant==1 && x==2 && y>=11 && y<23)continue;
      if(variant==2 && y==33 && x>=5 && x<21)continue;
      if(variant==3 && x==2 && y>=8 && y<28){
        f.floor->data[y*f.width+x]=100;
        f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,.625),3.f);
        continue;
      }
      f.wall(x,y,true);
    }
    int target=18*f.width+32;hint.data[target]=100;
    auto check=[&](auto stage){
      return inspectFloorIngress(f.pair(),f.start,f.model,Clock::time_point::max(),&hint,nullptr,stage);
    };
    auto before=check(detail::StairStage::Sweep);
    EXPECT_FALSE(verifiedTransitionCell(*f.floor,hint,before,target));
    auto g=check(detail::StairStage::Isolation);
    ASSERT_TRUE(g.complete);EXPECT_EQ(g.border_isolated,variant==0)<<variant;
    EXPECT_EQ(verifiedTransitionCell(*f.floor,hint,g,target),variant==0)<<variant;
    EXPECT_FALSE(verifiedTransitionCell(*f.floor,hint,g,target+1));
    EXPECT_EQ(g.behind_stairs,check(detail::StairStage::Isolation).behind_stairs);
  }
}
}

TEST(StairSweep, OppositeDisconnectedHeadingIntervalsCannotJump)
{
  namespace fd=frontier_exploration_ros2::detail;
  fd::StairBarriers b(2);b.constrained={1,1};
  for(unsigned j=0;j<8;++j){
    if(j!=0)b.headings[0][j].emplace_back(-1.,1.);
    if(j!=4)b.headings[1][j].emplace_back(-1.,1.);
  }
  bool open=false;
  auto probe=[&]{fd::sweepBands(&b,0,1,{0.,.01},.06,.10,[&](double,double){open=true;});};
  probe();EXPECT_FALSE(open);
  for(int j=1;j<4;++j)b.headings[0][j].clear();
  probe();EXPECT_TRUE(open);
}

namespace frontier_exploration_ros2 {
TEST(StairCoupling, SolidRiserCannotGenerateIntermediateSupport)
{
  for(const int layers:{5,18,21}){
    ObservedEntrance f(14,false);
    f.tree=std::make_shared<octomap::OcTree>(.02);
    const double rise=layers*.02;
    // A single riser spans the entire raster. Both ground and deck have
    // observed overhead air. The low riser is a required positive route.
    for(int x=0;x<125;++x)for(int y=0;y<90;++y)
      for(int k=-2;k<36;++k)
        f.tree->setNodeValue(octomap::point3d((x+.5)*.02,(y+.5)*.02,(k+.5)*.02),
          k<(x<60?0:layers)?3.f:-2.f,true);
    f.tree->updateInnerOccupancy();
    auto hint=*f.floor;
    hint.data.assign(f.width*f.height,0);
    for(int i=0;i<f.width*f.height;++i)if(i%f.width>=24)hint.data[i]=100;
    const auto pair=f.pair();
    const auto deadline=Clock::time_point::max();
    detail::IngressColumns cache(pair,f.model,deadline);
    detail::HeightDomains domains;
    detail::StairMotion motion(hint.data.size());
    std::vector<RaisedSupport> deck;
    for(int x=24;x<f.width;++x)for(int y=0;y<f.height;++y)
      deck.push_back({(x+.5)*.05,(y+.5)*.05,.025,rise});
    auto g=detail::inspectFloorIngressBand(pair,f.start,f.model,{-.24,.65},deadline,
      false,1,deck,&domains,nullptr,&motion,&cache);
    ASSERT_TRUE(g.bounded_complete);
    detail::StairCoupling coupled;
    ASSERT_TRUE(coupled.build(cache,motion,domains,f.model,hint,deadline));
    const int end=f.width*16+36;
    ASSERT_FALSE(coupled.cells[end].empty());
    const auto reachable=coupled.flood(f.width*16+9,false,[](int){return true;});
    EXPECT_EQ(bool(reachable[end]),layers==5)<<rise;
  }
}
}

namespace frontier_exploration_ros2 {
TEST(StairContract, OpenExteriorDoorDoesNotOverrideInternalOrMeasuredBypasses)
{
  for(int variant=0;variant<5;++variant){
    ObservedEntrance f(14,false);
    f.floor->data.assign(f.width*f.height,-1);
    auto hint=*f.floor;hint.data.assign(f.width*f.height,0);
    // Open west side. The east platform touches the task limit; its rear
    // and the exterior canvas have no returns. The divider meets both
    // task edges except for a directly observed, low entrance section.
    const ExplorationBoundaryPolygon task{{.1,.1},{2.1,.1},{2.1,1.5},{.1,1.5}};
    for(int y=2;y<30;++y){
      if(y>=3 && y<15){hint.data[y*f.width+24]=90;continue;}
      if(variant==1 && y>=16 && y<28)continue;
      if(variant==2 && y>=16)continue;
      if(variant==3 && y>=16){
        f.floor->data[y*f.width+24]=100;
        for(int k=0;k<=12;++k)f.tree->setNodeValue(
          octomap::point3d(1.225,(y+.5)*.05,(k+.5)*.05),k==12?3.f:-2.f);
        continue;
      }
      f.wall(24,y,true);
    }
    if(variant==4)for(int y=26;y<36;++y)for(int x=9;x<40;++x)
      for(int k=-1;k<12;++k)f.tree->setNodeValue(
        octomap::point3d((x+.5)*.05,(y+.5)*.05,(k+.5)*.05),k<0?3.f:-2.f);
    int target=17*f.width+41;hint.data[target]=100;
    detail::StairEvidence trace;
    const auto pair=f.pair();
    const auto g=inspectFloorIngress(pair,f.start,f.model,Clock::time_point::max(),
      &hint,&trace,detail::StairStage::Isolation,task,0.);
    ASSERT_TRUE(g.complete);
    ASSERT_FALSE(g.stair_domain.empty());
    EXPECT_FALSE(g.withinStairDomain(17*f.width));
    EXPECT_TRUE(g.withinStairDomain(target));
    EXPECT_EQ(verifiedTransitionCell(*f.floor,hint,g,target),variant==0)<<variant;
    msg::FloorCompletion report;report.start_x=f.start.first;report.start_y=f.start.second;
    for(auto p:task){report.boundary_x.push_back(p.first);report.boundary_y.push_back(p.second);}
    auto manager=replayCompletionIngress(report,pair,f.model,Clock::time_point::max(),&hint);
    EXPECT_EQ(g.behind_stairs,manager.behind_stairs);
    EXPECT_EQ(g.stair_domain,manager.stair_domain);
  }
}
}

namespace frontier_exploration_ros2 {
TEST(StairCoupling, EntryHeightIsNotTheEntireExitBand)
{
  detail::StairCoupling graph;
  graph.width=3;graph.step=.12;
  graph.cells.resize(3);
  auto add=[&](int cell,int angle,double low,double high,std::vector<int> links){
    int id=int(graph.vertices.size());
    graph.cells[cell].push_back({low,high,0,0,angle,id,low,high});
    graph.vertices.push_back({cell,0,0,low,high,low,high,links});
  };
  add(0,0,0.,0.,{1});
  add(1,0,0.,.4,{2});
  add(1,1,0.,.4,{1,3});
  add(2,1,.25,.4,{});
  std::vector<detail::StairCoupling::Arrival> path;
  const auto open=[](int){return true;};
  const auto result=graph.flood(0,false,open,&path);
  ASSERT_EQ(path.size(),3u);
  EXPECT_DOUBLE_EQ(path[1].hi,.12);
  EXPECT_DOUBLE_EQ(path[2].hi,.12);
  EXPECT_FALSE(result[2]);
  // A genuinely higher predecessor is allowed to extend an earlier visit.
  add(0,1,0.,0.,{5});
  add(1,2,.10,.12,{1});
  graph.vertices[5].x=1;
  graph.vertices[5].sweep_lo=0.;
  EXPECT_TRUE(graph.flood(0,false,open)[2]);
}

TEST(StairCoupling, SolidFaceBeforeUnknownRearCannotCreateAnIntermediateTread)
{
  ObservedEntrance f(14,false);
  auto hint=*f.floor;
  hint.info.resolution=.1;
  hint.info.origin.position.z=-.15;
  hint.data.assign(f.width*f.height,100);
  f.floor->info=hint.info;
  // One native column row ends at the top of the riser. Its far side
  // has no returns. The approach floor is solid with measured air above it.
  for(int x=0;x<2*f.width;++x)for(int y=0;y<=f.height;++y)
    for(int k=-10;k<=12;++k){
      const int top=y==f.height?0:-3;
      f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(k+.5)*.05),
        k<top?3.f:-2.f,true);
    }
  f.tree->updateInnerOccupancy();
  const auto deadline=Clock::time_point::max();
  detail::IngressColumns cache(f.pair(),f.model,deadline);
  detail::HeightDomains bands(hint.data.size(),{{-.15,.20}});
  detail::StairMotion motion(hint.data.size());
  detail::StairCoupling graph;
  ASSERT_TRUE(graph.build(cache,motion,bands,f.model,hint,deadline));
  const int south=(f.height/2-1)*f.width+f.width/2;
  const int north=south+2*f.width;
  ASSERT_FALSE(graph.cells[north].empty());
  auto reached=graph.flood(south,false,[](int){return true;});
  ASSERT_TRUE(reached[south]);
  EXPECT_FALSE(reached[north]);
}

TEST(StairCoupling, SlopingFloorAndNarrowThresholdToUnknownStayOpen)
{
  for(bool door:{false,true}){
    ObservedEntrance f(14,false);
    auto hint=*f.floor;
    hint.data.assign(f.width*f.height,100);
    hint.data[1]=90;
    for(int x=0;x<f.width;++x)for(int y=0;y<f.height;++y){
      if(door && x>24)continue;
      int top=door?(x==24?1:0):x/8;
      if(door && x==24 && (y<11 || y>=22))top=18;
      for(int k=-3;k<18;++k)
        f.tree->setNodeValue(octomap::point3d((x+.5)*.05,(y+.5)*.05,(k+.5)*.05),
          k<top?3.f:-2.f,true);
    }
    f.tree->updateInnerOccupancy();
    const int target=16*f.width+36;
    f.floor->data[target]=-1;
    detail::StairEvidence trace;
    const auto deadline=Clock::time_point::max();
    auto result=inspectFloorIngress(f.pair(),f.start,f.model,deadline,&hint,&trace);
    ASSERT_TRUE(result.complete);
    ASSERT_TRUE(trace.coupling);
    EXPECT_TRUE(trace.coupling->flood(16*f.width+6,false,
      [&](int i){return hint.data[i]!=90;})[target])<<door;
    EXPECT_FALSE(verifiedTransitionCell(*f.floor,hint,result,target));
  }
}
}

namespace frontier_exploration_ros2 {
TEST(StairCoupling, SideEntryUsesOnlyMeasuredTreadHeight)
{
  for(int variant=0;variant<4;++variant){
    ObservedEntrance f(14,false);
    const int w=f.width,n=w*f.height,row=17;
    auto hint=*f.floor;hint.data.assign(n,0);
    detail::HeightDomains bands(n);
    std::vector<uint8_t> measured(n);
    const int start=(row-1)*w+(variant==1 || variant==2?16:13),target=row*w+19;
    // Approach perpendicular to tread four, beyond the low section.
    // Alternate fixtures keep either measured air and ground below the
    // deck, unknown support below it, or no measured upper returns.
    const bool under=variant==1 || variant==2;
    const double approach=under?0.:.1;
    bands[start]={{approach,approach+.16}};
    for(int k=0;k<10;++k){
      const int cell=row*w+10+k;
      const double top=(k+1)*(under?.10:.05);
      hint.data[cell]=k<3?90:100;
      if(k<3)measured[cell]=2;
      bands[cell]={{top,top+.16}};
      if(under && k>=6)bands[cell].insert(bands[cell].begin(),{0.,.16});
      const double x=(10+k+.5)*.05,y=(row+.5)*.05;
      if(variant==3 && k>=3)continue;
      for(int z=-1;z<=int(std::lround(top/.05))+14;++z){
        if(variant==2 && k>=6 && z<=0)continue;
        const bool solid=(z+1)*.05<=top+1e-8 &&
          (!under || k<6 || z==-1 || std::abs((z+1)*.05-top)<1e-8);
        f.tree->setNodeValue(octomap::point3d(x,y,(z+.5)*.05),solid?3.f:-2.f,true);
      }
    }
    f.tree->updateInnerOccupancy();
    const auto deadline=Clock::time_point::max();
    detail::IngressColumns cache(f.pair(),f.model,deadline);
    detail::StairMotion motion(n);
    detail::StairCoupling graph;
    ASSERT_TRUE(graph.build(cache,motion,bands,f.model,hint,deadline));
    auto open=[](int){return true;};
    ASSERT_TRUE(graph.flood(start,false,open)[target])<<variant;
    if(under)ASSERT_TRUE(std::any_of(graph.cells[target].begin(),graph.cells[target].end(),
      [&](const auto & part){return graph.onTread(part.id);}))<<variant;
    auto bypass=graph.flood(start,false,[&](int i){return hint.data[i]!=90;},nullptr,true);
    EXPECT_EQ(bool(bypass[target]),variant!=0)<<variant;
    FloorIngress g;
    g.complete=g.bounded_complete=g.has_stair_section=true;
    g.possible=g.nominal_possible=g.ordinary_possible=std::vector<uint8_t>(n,1);
    g.behind_stairs=stairCut(g,w,f.height,start,measured,&bands,approach,f.model.step,
      deadline,nullptr,nullptr,nullptr,&hint.data,&graph);
    f.floor->data[target]=-1;
    EXPECT_EQ(verifiedTransitionCell(*f.floor,hint,g,target),variant==0)<<variant;
  }
}
}

namespace frontier_exploration_ros2 {
TEST(StairCoupling, RemotePortalUsesSameBoxesRegardlessOfMaskHalo)
{
 for(bool obstacle:{false,true})for(bool near:{false,true}){
   ObservedEntrance f(0,false);
   auto &map=*f.floor;
   const int n=map.data.size(),w=f.width,row=16,gate=row*w+14;
   map.info.resolution=.10;
   map.data.assign(n,0);
   auto hint=map;
   for(int x=1;x<=12;++x)map.data[gate+x]=-1;
   hint.data[gate+12]=100;
   hint.data[gate+13]=90;
   if(near)hint.data[gate-w]=100;
   // Measured wall or an erased return beside a completely unknown room.
   const double cx=1.45,cy=1.65;
   f.tree->setNodeValue(octomap::point3d(cx-.025,cy-.025,.225),obstacle?3.f:-2.f);
   detail::StairMotion motion(n);
   if(obstacle){
     motion.boxes.push_back({-cx+.025,-cy+.025,.025,-.28,.1});
     motion.nearby[gate].push_back(0);
   }
   const auto deadline=Clock::time_point::max();
   detail::IngressColumns cache(f.pair(),f.model,deadline);
   detail::HeightDomains bands(n);
   FloorIngress coarse;
   coarse.possible.assign(n,0);
   for(int j=-2;j<=12;++j){bands[gate+j]={{-.01,.01}};coarse.possible[gate+j]=1;}
   detail::StairCoupling graph;
   ASSERT_TRUE(graph.build(cache,motion,bands,f.model,hint,deadline,&coarse,&map));
   if(obstacle && !near){EXPECT_GT(coarse.demand_cells,0u);}
   EXPECT_EQ(bool(graph.flood(gate-2,false,[](int){return true;})[gate+1]),!obstacle);
 }
}
}
