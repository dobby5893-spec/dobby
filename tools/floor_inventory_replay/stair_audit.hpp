#pragma once
#include "frontier_exploration_ros2/floor_completion_v5.hpp"
// Frozen-pair audit only. Replay the production inventory and independently
// reconstruct the geometry used by the authorization side on that pair.
namespace frontier_exploration_ros2 {
inline int auditStairSnapshot(const PairedFloorMap & pair,std::pair<double,double> start,
 const go2_surface_3d_planner::SurfaceSearchConfig & config,const ExplorationBoundaryPolygon & boundary,
 const nav_msgs::msg::OccupancyGrid & hint,const rclcpp::Logger & logger,int level)
{
  using Clock=std::chrono::steady_clock;
  if(level<0 || level>3)return 2;
  const auto stage=static_cast<detail::StairStage>(level);
  const OccupancyGrid2d grid(pair.floor);
  const int w=grid.getSizeX(),h=grid.getSizeY(),n=w*h;
  const auto & floor=*pair.floor;const double z=floor.info.origin.position.z;
  const auto model=floorIngressModel(config);
  int x,y;
  if(!grid.worldToMapNoThrow(start.first,start.second,x,y))return 3;
  const int seed=y*w+x;
  std::vector<int> proofs(n);
  std::ifstream pre("proofs");int cell,proof;
  while(pre>>cell>>proof)proofs.at(cell)=proof;
  const auto begin=Clock::now();
  const auto inv=buildFloorInventory(pair,start,config,boundary,.15,&hint,proofs,false,
    logger,std::chrono::milliseconds(100),{},stage);
  const auto split=Clock::now();
  detail::StairEvidence trace;
  const auto g=inspectFloorIngress(pair,start,model,Clock::time_point::max(),&hint,&trace,stage,boundary,.15);
  const auto done=Clock::now();
  if(trace.domains.empty() || !g.complete || !inv.layout.complete)return 4;
  msg::FloorCompletion report;
  report.start_x=start.first;report.start_y=start.second;report.boundary_margin=.15;
  for(const auto & p:boundary){report.boundary_x.push_back(p.first);report.boundary_y.push_back(p.second);}
  if(stage==detail::StairStage::Isolation){
    const auto auth=replayCompletionIngress(report,pair,model,Clock::time_point::max(),&hint);
    if(!auth.complete || auth.behind_stairs!=g.behind_stairs || auth.stair_domain!=g.stair_domain ||
       auth.possible!=g.possible || auth.ordinary_possible!=g.ordinary_possible ||
       auth.nominal_possible!=g.nominal_possible)return 6;
  }
  std::ofstream times("times.csv");
  times<<"masked_ms,plain_ms,demand_ms,demand_cells\n";
  for(int rep=0;rep<5;++rep){
    const auto a=Clock::now();
    const auto check=inspectFloorIngress(pair,start,model,Clock::time_point::max(),&hint,nullptr,stage,boundary,.15);
    const auto b=Clock::now();
    const auto plain=inspectFloorIngress(pair,start,model,Clock::time_point::max());
    const auto c=Clock::now();
    if(!plain.complete || !check.complete || check.behind_stairs!=g.behind_stairs)return 5;
    times<<std::chrono::duration<double,std::milli>(b-a).count()<<','
         <<std::chrono::duration<double,std::milli>(c-b).count()<<','<<check.demand_ms<<','<<check.demand_cells<<std::endl;
  }
  std::ofstream bits("bits.csv");
  bits<<"cell,possible,nominal,ordinary,behind,blocked,raised\n";
  for(int i=0;i<n;++i)bits<<i<<','<<int(g.possible.at(i))<<','<<int(g.nominal_possible.at(i))<<','
    <<int(g.ordinary_possible.at(i))<<','<<int(g.behind_stairs.at(i))<<','<<int(g.blocked.at(i))
    <<','<<int(g.elevation_context.at(i))<<'\n';
  std::ofstream contract("domain.csv");
  contract<<"cell,allowed\n";
  for(int i=0;i<n;++i)contract<<i<<','<<g.withinStairDomain(i)<<'\n';
  std::ofstream layout("regions.csv");
  layout<<"cell,state,proof,stair,projection\n";
  for(const auto & row:inv.layout.work)for(int i:row.region.cells)
    layout<<i<<','<<row.region.state<<','<<row.proof<<','<<row.stair<<','<<row.projection_only<<'\n';
  std::vector<uint8_t> inside(n),target(n),explorer(n),edges(n);
  for(auto & work:inv.layout.work)if(work.stair)for(int i:work.region.cells)explorer[i]=1;
  std::vector<int> queue;
  for(int i=0;i<n;++i){
    inside[i]=is_inside_exploration_boundary(grid.mapToWorld(i%w,i/w),boundary,.15);
    if(inside[i] && floor.data[i]<0 && hint.data[i]>=90){target[i]=1;queue.push_back(i);}
  }
  for(size_t k=0;k<queue.size();++k)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
    int i=queue[k]+dy*w+dx;
    if(i>=0 && i<n && std::abs(i%w-queue[k]%w)<=1 && inside[i] && floor.data[i]<0 && !target[i]){
      target[i]=1;queue.push_back(i);
    }
  }
  const auto d=diagnoseIngressSources(g,trace.domains,w,h,seed,z,model.step,hint.data,inside,&trace);
  const auto * barriers=trace.barriers.empty()?nullptr:&trace.barriers;
  auto allowed=[&](int i){return g.withinStairDomain(i) && g.possible[i] && trace.measured[i]!=2 &&
    !(trace.measured[i] && !g.nominal_possible[i] && !g.ordinary_possible[i]);};
  detail::HeightDomains reached(3*n);
  std::vector<int> wave;
  auto offer=[&](int i,int src,double l,double u) {
    if(!allowed(i) || target[i])return;
    if(!inside[i] && !src)src=1;
    for(auto b:trace.domains[i])if(detail::addReachableHeight(reached[i+n*src],
      std::max(l,b.first),std::min(u,b.second)))wave.push_back(i+n*src);
  };
  offer(seed,0,z,z);if(wave.empty())offer(seed,0,-INFINITY,INFINITY);
  for(int i=0;i<n;++i)if(! (i%w) || i%w==w-1 || i<w || i>=n-w)offer(i,2,-INFINITY,INFINITY);
  std::ofstream exits("crossings.csv");exits<<"from,to,x,y,x2,y2\n";
  std::set<std::pair<int,int>> crosses;
  for(size_t j=0;j<wave.size();++j) {
    int i=wave[j]%n,src=wave[j]/n;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
      int v=i+dy*w+dx;
      if(v==i || v<0 || v>=n || std::abs(v%w-i%w)>1 || !allowed(v))continue;
      for(auto a:reached[wave[j]])for(auto b:trace.domains[v]){
        const double delta=model.step+1e-8;
        double l=std::max(a.first-delta,b.first),u=std::min(a.second+delta,b.second);
        if(l>u || !trace.portals.open(i,dx,dy,a,b,delta))continue;
        detail::sweepBands(barriers,i,v,a,l,u,[&](double low,double high){
          if(target[v]){edges[i]|=1<<src;return;}
          if(!src && !inside[v] && crosses.emplace(i,v).second){
            const auto p=grid.mapToWorld(i%w,i/w),q=grid.mapToWorld(v%w,v/w);
            exits<<i<<','<<v<<','<<p.first<<','<<p.second<<','<<q.first<<','<<q.second<<'\n';
          }
          offer(v,src,low,high);
        });
      }
    }
  }
  if(trace.coupling){
    const auto & cc=*trace.coupling;
    std::ofstream levels("treads.csv");
    levels<<"cell,sub_x,sub_y,sector,z_low,z_high\n";
    for(int i=0;i<n;++i)for(auto a:cc.cells[i])if(cc.onTread(a.id))
      levels<<i<<','<<a.x<<','<<a.y<<','<<a.angle<<','<<a.low<<','<<a.high<<'\n';
    std::ofstream witnesses("chains.csv");
    witnesses<<"gate,source,depth,cell,x,y,sub_x,sub_y,sector,z_low,z_high,mask\n";
    for(int source=0;source<3;++source){
      std::vector<detail::StairCoupling::Arrival> work;
      cc.flood(source==2?-1:seed,source==2,[&](int i){
        return !target[i] && allowed(i) && (source || inside[i]);
      },&work,true);
      std::vector<int> witness(n,-1);
      for(size_t k=0;k<work.size();++k){
        const int v=work[k].id,i=cc.vertices[v].cell;
        for(int next:cc.vertices[v].links){
          const int j=cc.vertices[next].cell;
          detail::HeightInterval h;
          if(!cc.onTread(next) && target[j] && allowed(j) && witness[i]<0 && cc.transfer(work[k],next,h))
            witness[i]=int(k);
        }
      }
      for(int i=0;i<n;++i)if(edges[i]&(1<<source)){
        if(witness[i]<0){edges[i]&=~(1<<source);continue;}
        int depth=0;
        for(int k=witness[i];k>=0;k=work[k].parent){
          const int v=work[k].id;
          int cell=cc.vertices[v].cell;
          const auto xy=grid.mapToWorld(cell%w,cell/w);
          for(auto a:cc.cells[cell])if(a.id==v)
            witnesses<<i<<','<<source<<','<<depth++<<','<<cell<<','<<xy.first<<','<<xy.second
              <<','<<a.x<<','<<a.y<<','<<a.angle<<','<<work[k].lo<<','<<work[k].hi<<','<<int(hint.data[cell])<<'\n';
        }
      }
    }
  }
  auto robot=detail::floodFeet(trace.domains,w,h,1,seed,z,model.step,false,
    [&](int i){return g.withinStairDomain(i) && g.possible[i] && trace.measured[i]!=2;},Clock::time_point::max(),&trace.portals,barriers);
  std::ofstream out("cells.csv");
  out<<"cell,x,y,inside,floor,mask,local,bypass,border,transition,explorer,proof,target,edge_bits,robot_border,raw_transition\n";
  int local=0,external=0,border=0,trans=0,diff=0,overlap=0;
  for(int i=0;i<n;++i){
    auto p=grid.mapToWorld(i%w,i/w);
    const bool raw=inside[i] && verifiedTransitionCell(floor,hint,g,i);
    const bool t=transitionOwner(raw,proofs[i]!=0);
    bool rb=robot[i] && (! (i%w) || i%w==w-1 || i<w || i>=n-w);
    border+=rb;trans+=t;diff+=inside[i] && t!=bool(explorer[i]);overlap+=t && proofs[i];
    local+=bool(edges[i]&1);external+=!(edges[i]&1) && ((edges[i]&2) || ((edges[i]&4) && !g.border_isolated));
    out<<i<<','<<p.first<<','<<p.second<<','<<int(inside[i])<<','<<int(floor.data[i])<<','<<int(hint.data[i])
      <<','<<int(d.in_bounds_only[i])<<','<<int(d.out_of_bounds_bypass[i])<<','<<int(d.border_seed[i])
      <<','<<t<<','<<int(explorer[i])<<','<<proofs[i]<<','<<int(target[i])<<','<<int(edges[i])<<','<<rb<<','<<raw<<'\n';
  }
  std::cout<<"audit "<<level<<" local="<<local<<" crossings="<<crosses.size()<<" border="<<border
    <<" external="<<external<<" transition="<<trans<<" diff="<<diff<<" overlap="<<overlap
    <<" inventory_ms="<<std::chrono::duration<double,std::milli>(split-begin).count()
    <<" geometry_ms="<<std::chrono::duration<double,std::milli>(done-split).count()<<"\n";
  return 0;
}
}
