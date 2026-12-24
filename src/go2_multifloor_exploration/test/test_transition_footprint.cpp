
#include "go2_multifloor_exploration/transition_footprint.hpp"
#include "go2_multifloor_exploration/simulation_progress.hpp"
#include <gtest/gtest.h>
using namespace go2_multifloor_exploration;
TEST(TransitionFootprint, MarksObservedConnectedStepsWithoutSwallowingAdjacentRoom) {
 octomap::OcTree tree(.05);StairCandidate stair;
 for(int x=0;x<8;++x) {
  double z=.10+x*.05;stair.chain.push_back({(x+.5)*.1,0,z,0});
  for(int y=-3;y<=3;++y)
   tree.updateNode(octomap::point3d((x+.5)*.1,(y+.5)*.1,z-.025),true);
 }
 // A floor-level room touching the stair footprint is not a stair.
 for(int x=0;x<8;++x)for(int y=4;y<10;++y)
  tree.updateNode(octomap::point3d((x+.5)*.1,(y+.5)*.1,-.025),true);
 tree.updateInnerOccupancy();
 auto mask=transitionFootprint(tree,{stair},30,30,.1,-1,-1,0,.12,
   std::chrono::steady_clock::now()+std::chrono::seconds(2));
 ASSERT_TRUE(mask.complete);EXPECT_GT(mask.marked,0U);
 for(int y=14;y<20;++y)for(int x=10;x<18;++x)EXPECT_EQ(mask.cells[y*30+x],0);
 // Unobserved continuation and a disconnected elevated object stay unclassified.
 EXPECT_EQ(mask.cells[10*30+24],0);
}
TEST(TransitionFootprint, PublicationAndFinalReplayRetainTheSameChains)
{
  StairCandidate a{},b{},c{};
  b.first_tread.x=a.first_tread.x+.1;
  c.first_tread.x=a.first_tread.x+1.;
  std::vector<StairCandidate> entries{a};
  EXPECT_TRUE(mergeStairEntries(entries,{b,c}));
  EXPECT_EQ(entries.size(),2u);
  EXPECT_FALSE(mergeStairEntries(entries,{b,c}));
}
TEST(TransitionFootprint, UpperFlightAndBracketedShadowRemainBoundToMeasuredChain)
{
 octomap::OcTree tree(.05);
 StairCandidate stair;
 stair.chain={{.025,.025,1.55,0.}};
 for(int x=0;x<7;++x) {
   if(x==4)continue;
   const double z=1.55+.05*x;
   tree.updateNode(octomap::point3d(.025+x*.10,.025,z-.025),true);
 }
 tree.updateNode(octomap::point3d(1.525,.025,1.825),true);
 tree.updateInnerOccupancy();
 auto mask=transitionFootprint(tree,{stair},20,10,.1,0.,0.,0.,.12,
   std::chrono::steady_clock::now()+std::chrono::seconds(1));
 ASSERT_TRUE(mask.complete);
 EXPECT_EQ(mask.cells[4],100);
 EXPECT_EQ(mask.cells[6],100);
 EXPECT_EQ(mask.cells[7],0);
 EXPECT_EQ(mask.cells[15],0);
 EXPECT_EQ(stairTreadReservations(tree,{stair}).size(),1u);
}

TEST(TransitionFootprint, SwitchbackNeedsAscendingReturnsAcrossTheLanding)
{
 octomap::OcTree tree(.05);
 StairCandidate stair;
 for(int i=0;i<=9;++i) {
   const double x=.025+.1*i,z=1.1+i*.10;
   tree.updateNode(octomap::point3d(x,.025,z-.025),true);
   if(i<3)stair.chain.push_back({x,.025,z,0.});
 }
 auto mask=[&](){
   tree.updateInnerOccupancy();
   return transitionFootprint(tree,{stair},20,20,.1,0.,0.,0.,.12,
     std::chrono::steady_clock::now()+std::chrono::seconds(1));
 };
 tree.updateNode(octomap::point3d(.925,1.025,1.975),true);
 EXPECT_EQ(mask().cells[10*20+9],0);
 for(int i=1;i<=5;++i)
   tree.updateNode(octomap::point3d(.925-.10*i,1.025,1.975+.10*i),true);
 const auto m=mask();
 EXPECT_TRUE(m.complete);
 EXPECT_EQ(m.cells[10*20+5],100);
 EXPECT_EQ(m.cells[5*20+9],100);
 EXPECT_EQ(m.cells[15*20+9],0);
}

TEST(TransitionFootprint, TreadReservationLeavesRoomUnderSuspendedFlight)
{
 octomap::OcTree tree(.05);
 StairCandidate stair;
 stair.chain={{.125,.125,.6,0.},{.325,.125,.7,0.}};
 stair.region={.225,.125,0.,.3,.25,-.15,.85};
 for(const auto & tread:stair.chain) {
   tree.updateNode(octomap::point3d(tread.x,tread.y,tread.z-.025),true);
   tree.updateNode(octomap::point3d(tread.x,tread.y,-.025),true);
 }
 for(int x=-10;x<=15;++x)for(int y=-8;y<=8;++y)
   tree.updateNode(octomap::point3d((x+.5)*.05,(y+.5)*.05,-.025),true);
 go2_surface_3d_planner::SurfaceSearchConfig config;
 config.excluded_regions=stairTreadReservations(tree,{stair});
 ASSERT_EQ(config.excluded_regions.size(),2u);
 EXPECT_TRUE(go2_surface_3d_planner::SurfaceGraph(tree,config).isMotionValid(
   {0.,.125,0.,0.},{.5,.125,0.,0.}));
 EXPECT_FALSE(go2_surface_3d_planner::SurfaceGraph(tree,config).isWalkableSurface(stair.chain.front()));
}

TEST(TransitionFootprint, MapFrameHistoryAndLowSectionRoundTrip)
{
 octomap::OcTree tree(.05);
 StairCandidate stair;
 for(int x=0;x<4;++x) {
   const double z=-.25+.1*x;
   stair.chain.push_back({-.975+x*.1,.025,z,0.});
   tree.updateNode(octomap::point3d(-.975+x*.1,.025,z-.025),true);
 }
 stair.first_tread=stair.chain.front();stair.target=stair.chain.back();
 stair.region={-.8,0.,0.,.3,.4,-.5,.3};
 auto history=stairHistory({stair});
 auto restore=restoredStairs(history);
 ASSERT_EQ(restore.size(),1u);
 EXPECT_EQ(history,stairHistory(restore));
 EXPECT_TRUE(restoredStairs(history+" corrupt").empty());
 auto m=transitionFootprint(tree,restore,40,20,float(.1),-2.,-1.,-.35,.12,
   std::chrono::steady_clock::now()+std::chrono::seconds(2));
 ASSERT_TRUE(m.complete);
 EXPECT_EQ(m.cells[10*40+11],90);
 EXPECT_EQ(m.cells[9*40+11],0);
}

TEST(TransitionFootprint, MissingStairEvidenceAndTimeoutNeverFillSpace) {
 octomap::OcTree tree(.05);
 auto empty=transitionFootprint(tree,{},10,10,.1,0,0,0,.12,std::chrono::steady_clock::now());
 EXPECT_TRUE(empty.complete);EXPECT_EQ(empty.marked,0U);
 StairCandidate c;c.chain.push_back({0,0,.1,0});
 auto expired=transitionFootprint(tree,{c},10,10,.1,0,0,0,.12,
  std::chrono::steady_clock::now()-std::chrono::seconds(1));
 EXPECT_FALSE(expired.complete);EXPECT_EQ(expired.marked,0U);
}
TEST(SimulationProgress, PauseFreezesFailuresAndExtendsRpcDeadlines) {
 SimulationProgress p;EXPECT_TRUE(p.sample(10,0));
 EXPECT_FALSE(p.sample(10,1));EXPECT_DOUBLE_EQ(p.extend_deadlines,1);
 EXPECT_FALSE(p.sample(10,30));EXPECT_DOUBLE_EQ(p.extend_deadlines,29);
 EXPECT_TRUE(p.sample(11,31));EXPECT_DOUBLE_EQ(p.extend_deadlines,1);
 EXPECT_TRUE(p.sample(12,32));EXPECT_DOUBLE_EQ(p.extend_deadlines,0);
 EXPECT_TRUE(p.sample(0,33));
}

TEST(SimulationProgress, NormalClockSamplingGapsDoNotDisableRpcTimeouts) {
 SimulationProgress p;EXPECT_TRUE(p.sample(10,0));
 for(int i=1;i<20;++i) {
   p.sample(10+(i/2)*.01,i*.05);
   EXPECT_DOUBLE_EQ(p.extend_deadlines,0);EXPECT_FALSE(p.paused);
 }
}

TEST(TransitionFootprint, MeasuredDropReplacesRatherThanUnions) {
 StairCandidate old{},fresh{};
 octomap::OcTree lower(.05),empty(.05),upper(.05);
 for(int i=0;i<5;++i){
   SurfacePoint p{.025+i*.1,.025,.1+i*.05,0};
   fresh.chain.push_back(p);
   for(int j=-6;j<=6;++j){
     lower.updateNode(octomap::point3d(p.x,.025+j*.05,p.z-.025),true);
     upper.updateNode(octomap::point3d(p.x,.025+j*.05,p.z+.025),true);
   }
   p.z+=.05;old.chain.push_back(p);
 }
 fresh.first_tread=fresh.chain.front();old.first_tread=old.chain.front();
 StairScan scan;scan.candidates={fresh};
 std::vector<StairCandidate> out;
 auto run=[&](const auto & tree){return transitionFootprint(tree,{old},30,30,.1,-1,-1,0,.12,
   std::chrono::steady_clock::time_point::max(),&scan,&out);};
 EXPECT_EQ(run(upper).hits,5u);
 auto mask=run(lower);
 EXPECT_EQ(mask.previous_hits,0u);EXPECT_EQ(mask.replaced,1u);EXPECT_EQ(mask.hits,5u);
 EXPECT_EQ(out.size(),1u);EXPECT_GT(std::count(mask.cells.begin(),mask.cells.end(),90),0);
 auto erased=run(empty);EXPECT_EQ(erased.marked,0u);EXPECT_EQ(erased.replaced,0u);
 EXPECT_EQ(out.front().chain.front().z,old.chain.front().z);
}

TEST(TransitionFootprint, MinimumCostTracksDoNotCompeteForOneSlot)
{
 StairCandidate a{},b{},x{},y{};
 b.first_tread.y=.6;x.first_tread.y=.35;y.first_tread.y=.05;
 size_t ambiguity=0;
 EXPECT_EQ(associateTreads({a,b},{x,y},ambiguity),(std::vector<int>{1,0}));
 EXPECT_GT(ambiguity,0u);
}
TEST(TransitionFootprint, EccentricWideStairStopsAtUnobservedSideGap)
{
 octomap::OcTree tree(.05);
 StairCandidate old{},now{};
 for(int i=0;i<5;++i){
   const double z=.1+.05*i,x=.125+.2*i;
   now.chain.push_back({x,.425,z,0});
   old.chain.push_back({x,.825,z+.05,0});
   for(int j=0;j<40;++j){
     if(j>=32 && j<35)continue;
     for(int k=0;k<4;++k){
       const double px=.025+.05*(4*i+k),py=.025+.05*j;
       tree.updateNode(octomap::point3d(px,py,z-.025),true);
       for(int l=0;l<6;++l)tree.updateNode(octomap::point3d(px,py,z+.025+.05*l),false);
     }
   }
 }
 tree.updateInnerOccupancy();
 old.first_tread=old.chain.front();now.first_tread=now.chain.front();
 StairScan scan;scan.candidates={now};
 auto m=transitionFootprint(tree,{old},12,21,.1,0,0,0,.12,
   std::chrono::steady_clock::time_point::max(),&scan);
 ASSERT_TRUE(m.complete);ASSERT_EQ(1u,m.replaced);
 for(int x:{3,5,7,9}){
   EXPECT_EQ(90,m.cells[15*12+x]);
   for(int y=16;y<20;++y)EXPECT_EQ(0,m.cells[y*12+x]);
 }
}

TEST(TransitionFootprint, PartialAirEvidenceIsLocalToEachTread)
{
  octomap::OcTree tree(.05);
  StairCandidate stair{};
  for(int step=0;step<4;++step){
    const double z=.15+step*.05;
    stair.chain.push_back({.125+step*.20,.325,z,0.});
    for(int i=0;i<4;++i)for(int j=0;j<21;++j){
      // A detached same-height return beyond a gap within the old envelope.
      if(j>=12 && j<16)continue;
      const double x=(4*step+i+.5)*.05,y=(j+.5)*.05;
      tree.updateNode(octomap::point3d(x,y,z-.025),true);
      if(step>=2)for(int k=0;k<5;++k)
        tree.updateNode(octomap::point3d(x,y,z+.025+k*.05),false);
    }
  }
  stair.first_tread=stair.chain.front();
  tree.updateInnerOccupancy();
  const auto m=transitionFootprint(tree,{stair},12,12,.1,0.,0.,0.,.12,
    std::chrono::steady_clock::time_point::max());
  ASSERT_TRUE(m.complete);
  for(int step=0;step<4;++step){
    const auto key="0."+std::to_string(step)+" seed=";
    const auto start=m.endpoints.find(key);
    ASSERT_NE(start,std::string::npos);
    const auto diagnostic=m.endpoints.substr(start,m.endpoints.find(';',start)-start);
    EXPECT_NE(diagnostic.find(step<2?"observed=0":"observed=1"),std::string::npos);
    EXPECT_NE(diagnostic.find("unknown_support"),std::string::npos);
  }
  for(int x=0;x<8;++x){
    for(int y=0;y<6;++y)EXPECT_EQ(90,m.cells[y*12+x])<<x<<","<<y;
    for(int y=6;y<10;++y)EXPECT_EQ(0,m.cells[y*12+x])<<x<<","<<y;
  }
}

namespace {
StairCandidate wideFlight(octomap::OcTree& tree,bool staggered)
{
  StairCandidate stair{};
  for(int step=0;step<5;++step){
    const double z=step==4?.40:.15+.05*step;  // Last return above the .36 m low band.
    stair.chain.push_back({.125+.20*step,.425,z,0.});
    for(int x=0;x<4;++x)for(int y=0;y<32;++y){
      // One defect per ray, with a connected walk around every defect.
      if(staggered && step==1 && y==12+3*x)continue;
      const double px=.025+.20*step+.05*x,py=.025+.05*y;
      tree.updateNode(octomap::point3d(px,py,z-.025),true);
      for(int h=0;h<6;++h)
        tree.updateNode(octomap::point3d(px,py,z+.025+h*.05),false);
    }
  }
  tree.updateInnerOccupancy();
  stair.first_tread=stair.chain.front();
  return stair;
}
}

TEST(TransitionFootprint, ConnectedNativeColumnsDetourAroundSingleRayDropout)
{
  octomap::OcTree tree(.05);
  auto stair=wideFlight(tree,true);
  auto m=transitionFootprint(tree,{stair},12,18,.1,0,0,0,.12,
    std::chrono::steady_clock::time_point::max());
  ASSERT_TRUE(m.complete);
  for(int y=0;y<16;++y)EXPECT_EQ(90,m.cells[y*12+3])<<y;
  EXPECT_EQ(nullptr,tree.search(.325,.925,.175));
}

TEST(TransitionFootprint, OverlappingChainsKeepMeasuredLowPriorityInEitherOrder)
{
  octomap::OcTree tree(.05);
  auto first=wideFlight(tree,false),second=first;
  for(auto& p:second.chain)p.y+=.4;
  second.first_tread=second.chain.front();
  auto mask=[&](StairCandidate a,StairCandidate b){
    return transitionFootprint(tree,{a,b},12,18,.1,0,0,0,.12,
      std::chrono::steady_clock::time_point::max()).cells;
  };
  auto cells=mask(first,second);
  EXPECT_EQ(cells,mask(second,first));
  EXPECT_EQ(90,cells[8*12+3]);
  EXPECT_EQ(100,cells[8*12+9]);
}

namespace {
int measuredSeam(bool gap,bool stagger=false)
{
  octomap::OcTree tree(.05);
  auto add=[&](double x,double y,double z){
    tree.updateNode(octomap::point3d(x,y,z-.025),true);
    for(int k=0;k<6;++k)
      tree.updateNode(octomap::point3d(x,y,z+.025+.05*k),false);
  };
  StairCandidate a{},b{};
  for(int i=0;i<4;++i){
    const double x=.125+i*.2,z=-.05+i*.05;
    a.chain.push_back({x-(stagger?.05:0.),.125,z,0});
    b.chain.push_back({x,.675,z+(i==3?.05:0.),0});
    add(a.chain.back().x,.125,z);add(x,.675,b.chain.back().z);
  }
  a.first_tread=a.chain.front();
  b.first_tread=b.chain.front();
  // The low seed is separated from a mixed cell by one higher
  // measured column. Missing that column breaks the native path.
  for(int j=3;j<13;++j){
    if(gap && j==5)continue;
    if(stagger && j<=7)add(.675,.025+j*.05,j==7?.10:.15);
    if(!stagger || j>=6)add(.725,.025+j*.05,j==6?.10:.15);
  }
  tree.updateInnerOccupancy();
  auto m=transitionFootprint(tree,{a,b},10,9,.1,0,0,-.18,.12,
    std::chrono::steady_clock::time_point::max());
  EXPECT_TRUE(m.complete);
  return m.cells[37];
}
}
TEST(TransitionFootprint, ParallelSeedsShareMeasuredQuantizedSeam)
{
  EXPECT_EQ(90,measuredSeam(false));
}
TEST(TransitionFootprint, UnknownBreakPreservesIndependentAlternative)
{
  EXPECT_EQ(0,measuredSeam(true));
}

TEST(TransitionFootprint, EqualLengthSeamPathsDoNotDependOnQueueOrder)
{
  EXPECT_EQ(90,measuredSeam(false,true));
  EXPECT_EQ(0,measuredSeam(true,true));
}

namespace {
int splitTread(int layers,bool isolated=false)
{
  octomap::OcTree tree(.05);
  StairCandidate stair{};
  for(int i=0;i<5;++i){
    const double x=.125+.2*i,z=.15+.05*i;
    stair.chain.push_back({x,.425,z,0.});
    for(int y=0;y<16;++y){
      if(isolated && i!=2 && y<8)continue;
      const int count=i==2 && y==7?layers:1;
      if(!count)continue;
      for(int h=0;h<8;++h)
        tree.updateNode(octomap::point3d(x,.025+.05*y,z-.025+h*.05),h<count);
    }
  }
  tree.updateInnerOccupancy();
  stair.first_tread=stair.chain.front();
  auto m=transitionFootprint(tree,{stair},12,9,.1,0,0,0,.12,
    std::chrono::steady_clock::time_point::max());
  EXPECT_TRUE(m.complete);
  return m.cells[12+5];
}
}
TEST(TransitionFootprint, ReanchorBesideOneRaisedReturnUsesMeasuredFlanks)
{
  EXPECT_EQ(90,splitTread(2));
}
TEST(TransitionFootprint, WallGapAndDetachedShelfCannotSeedAnotherStrip)
{
  EXPECT_EQ(0,splitTread(5));
  EXPECT_EQ(0,splitTread(0));
  EXPECT_EQ(0,splitTread(2,true));
}
