#include <octomap/OcTree.h>
#include <cmath>
#include <iostream>
#include <string>
#include <frontier_exploration_ros2/map_consistency.hpp>
void box(octomap::OcTree & t,double a,double b,double c,double d,double top) {
 for(int x=std::floor(a/.05);x<std::ceil(b/.05);++x)
 for(int y=std::floor(c/.05);y<std::ceil(d/.05);++y)
 for(int z=-2;z<std::round(top/.05);++z)t.updateNode(octomap::point3d((x+.5)*.05,(y+.5)*.05,(z+.5)*.05),true);
}
int main(int argc,char ** argv) {
 if(argc!=2 && argc!=3 && argc!=4) {return 1;}octomap::OcTree tree(.05);box(tree,-2,0,-2,2,0);
 for(int i=0;i<6;++i)box(tree,i*.25,(i+1)*.25,-.8,.8,(i+1)*.05);
 box(tree,1.5,3.5,-1.5,1.5,.30);
 const bool residual=(argc==3 && std::string(argv[2])=="--physical-residual") ||
   (argc==4 && std::string(argv[3])=="--physical-residual");
 if(residual) {
  box(tree,-1.55,-1.50,.75,1.35,.50);box(tree,-1.00,-.95,.75,1.35,.50);
  box(tree,-1.55,-.95,.75,.80,.50);box(tree,-1.55,-.95,1.30,1.35,.50);
 }
 if(argc==3 && std::string(argv[2])=="--physical-residual")return tree.write(argv[1])?0:2;
 if(argc==3 && std::string(argv[2])=="--geometry-update") {
  tree.updateNode(octomap::point3d(5.,5.,.4),true);
  return tree.write(argv[1])?0:2;
 }
 if(argc>=3) {
  using namespace frontier_exploration_ros2;
  octomap_msgs::msg::Octomap source;octomap_msgs::fullMapToMsg(tree,source);source.header.frame_id="map";
  auto f=std::make_shared<nav_msgs::msg::OccupancyGrid>();f->header.frame_id="map";
  f->info.resolution=.1;f->info.width=60;f->info.height=40;
  f->info.origin.orientation.w=1.;f->info.origin.position.x=-2.;f->info.origin.position.y=-2.;
  f->info.origin.position.z=std::stod(argv[2]);f->data.assign(60*40,0);
  constexpr int residual_cell=30*60+7;
  const bool unknown_cell=residual && f->info.origin.position.z==0.;
  if(unknown_cell)f->data[residual_cell]=-1;
  PairedFloorMap pair;pair.floor=f;pair.tree=std::make_shared<const octomap::OcTree>(tree);
  pair.version={1,1,octomapDigest(source),floorDigest(*f)};
  auto evidence=beginMapEvidence(pair,-.8,0);sealDependency(evidence,{0,-1,-1,1,1,0,0},pair);
  auto residual_id=mapHashSeed();mapHashMix(residual_id,residual_cell);
  sealDependency(evidence,{unknown_cell?residual_id:11,-1.6,.6,-.9,1.45,0,0},pair);
  std::cout<<encodeMapEvidence(evidence);return 0;
 }return tree.write(argv[1])?0:2;
}
