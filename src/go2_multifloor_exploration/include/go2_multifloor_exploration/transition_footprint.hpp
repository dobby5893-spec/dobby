
#pragma once
#include <string_view>
#include "go2_multifloor_exploration/stair_transition.hpp"
#include <algorithm>
#include <cstdint>
#include <queue>
#include <set>
#include <map>
#include <tuple>
#include <sstream>
#include <iomanip>
namespace go2_multifloor_exploration {
// Build the published mask with exactly the entries retained for final replay.
inline bool mergeStairEntries(std::vector<StairCandidate> & entries,
  const std::vector<StairCandidate> & candidates)
{
  const auto before=entries.size();
  for(const auto & c:candidates) {
    if(entries.size()>=128)break;
    if(std::none_of(entries.begin(),entries.end(),[&](const auto & old){
      return std::hypot(old.first_tread.x-c.first_tread.x,old.first_tread.y-c.first_tread.y)<.65 &&
        std::abs(old.first_tread.z-c.first_tread.z)<.15 &&
        std::abs(std::remainder(old.first_tread.yaw-c.first_tread.yaw,2*M_PI))<.35;
    }))entries.push_back(c);
  }
  return entries.size()!=before;
}

// Checkpoints keep geometry in the map frame, never as indices in a later slice.
// The raster is an audit witness. Restore chains only; rasterize again on live geometry.
inline std::string stairHistory(const std::vector<StairCandidate> & entries)
{
 std::ostringstream out;
 out<<std::setprecision(17)<<entries.size();
 for(const auto & e:entries) {
  out<<' '<<e.chain.size();
  for(const auto & p:e.chain)out<<' '<<p.x<<' '<<p.y<<' '<<p.z<<' '<<p.yaw;
  const auto & a=e.approach;
  const auto & r=e.region;
  out<<' '<<a.x<<' '<<a.y<<' '<<a.z<<' '<<a.yaw
     <<' '<<r.x<<' '<<r.y<<' '<<r.yaw<<' '<<r.half_length<<' '<<r.half_width
     <<' '<<r.min_z<<' '<<r.max_z;
 }
 return out.str();
}

inline std::vector<StairCandidate> restoredStairs(const std::string & history)
{
 std::istringstream in(history);
 size_t count;
 if(!(in>>count) || count>128)return {};
 std::vector<StairCandidate> result(count);
 for(auto & e:result) {
  size_t n;
  if(!(in>>n) || n<3 || n>1024)return {};
  e.chain.resize(n);
  for(auto & p:e.chain)if(!(in>>p.x>>p.y>>p.z>>p.yaw))return {};
  auto & a=e.approach;
  auto & r=e.region;
  if(!(in>>a.x>>a.y>>a.z>>a.yaw>>r.x>>r.y>>r.yaw>>r.half_length>>r.half_width>>r.min_z>>r.max_z)
     || r.half_length<=0 || r.half_width<=0 || r.min_z>r.max_z)return {};
  e.first_tread=e.chain.front();e.target=e.chain.back();
 }
 in>>std::ws;
 return in.eof()?result:std::vector<StairCandidate>{};
}

template<class Grid>
inline std::string stairRaster(const Grid & mask)
{
 std::ostringstream out;
 const auto & m=mask.info;
 out<<std::setprecision(17)<<mask.header.frame_id<<' '<<m.width<<' '<<m.height<<' '<<m.resolution
    <<' '<<m.origin.position.x<<' '<<m.origin.position.y<<' '<<m.origin.position.z;
 for(size_t i=0;i<mask.data.size();) {
  size_t end=i+1;
  while(end<mask.data.size() && mask.data[end]==mask.data[i])++end;
  if(mask.data[i])out<<' '<<i<<' '<<end-i<<' '<<int(mask.data[i]);
  i=end;
 }
 return out.str();
}

// Rectangular assignment. Dummy columns cost more than all real edges
// together, so we maximize cardinality before minimizing pose residuals.
inline std::vector<int> associateTreads(const std::vector<StairCandidate>& old,
 const std::vector<StairCandidate>& fresh,size_t& ambiguous) {
 const int n=fresh.size(),m=old.size()+n;
 std::vector<std::vector<double>> cost(n,std::vector<double>(m,4.*(n+1)));
 std::vector<int> degree(old.size());
 for(int i=0;i<n;++i){
   int count=0;
   for(size_t j=0;j<old.size();++j){
     const auto &a=fresh[i].first_tread,&b=old[j].first_tread;
     double d=std::hypot(a.x-b.x,a.y-b.y),h=std::abs(a.z-b.z);
     double yaw=std::abs(std::remainder(a.yaw-b.yaw,2*M_PI));
     if(d<.65 && h<.15 && yaw<.35){
       cost[i][j]=d/.65+h/.15+yaw/.35;
       ++count;++degree[j];
     }else cost[i][j]=1e12;
   }
   ambiguous+=count>1;
 }
 for(int count:degree)ambiguous+=count>1;
 std::vector<int> owner(m+1),prev(m+1),assignment(n,-1);
 std::vector<double> u(n+1),v(m+1);
 for(int row=1;row<=n;++row){
   owner[0]=row;
   int j=0;
   std::vector<double> slack(m+1,1e15);
   std::vector<bool> seen(m+1);
   do{
     seen[j]=true;
     int i=owner[j],next=0;
     for(int k=1;k<=m;++k)if(!seen[k]){
       double d=cost[i-1][k-1]-u[i]-v[k];
       if(d<slack[k]){slack[k]=d;prev[k]=j;}
       if(slack[k]<slack[next])next=k;
     }
     const double delta=slack[next];
     for(int k=0;k<=m;++k){
       if(seen[k]){u[owner[k]]+=delta;v[k]-=delta;}
       else slack[k]-=delta;
     }
     j=next;
   }while(owner[j]);
   do{int k=prev[j];owner[j]=owner[k];j=k;}while(j);
 }
 for(size_t j=1;j<=old.size();++j)if(owner[j])assignment[owner[j]-1]=int(j)-1;
 return assignment;
}

struct TransitionFootprint {
 size_t ambiguous{};
 std::string endpoints;
 std::vector<int8_t> cells;
 bool complete{false};
 size_t marked{0},hits{},previous_hits{},replaced{};
 double index_ms{},anchor_ms{};
};
// Flat-floor navigation reserves observed treads at their own height.
// A single rectangle from the first tread to the landing would also veto
// the lower corridor underneath a suspended upper flight.
inline std::vector<SurfaceExclusionRegion> stairTreadReservations(
 const octomap::OcTree & tree,const std::vector<StairCandidate> & stairs)
{
 std::vector<SurfaceExclusionRegion> result;
 const double voxel=tree.getResolution();
 for(const auto & stair:stairs)for(size_t i=0;i<stair.chain.size();++i) {
  const auto & tread=stair.chain[i];
  const auto support=tree.search(tread.x,tread.y,tread.z-.5*voxel);
  const auto above=tree.search(tread.x,tread.y,tread.z+.5*voxel);
  if(!support || !tree.isNodeOccupied(support) || (above && tree.isNodeOccupied(above)))continue;
  double length=voxel;
  if(i>0)length=std::max(length,.5*std::hypot(tread.x-stair.chain[i-1].x,tread.y-stair.chain[i-1].y));
  if(i+1<stair.chain.size())
   length=std::max(length,.5*std::hypot(tread.x-stair.chain[i+1].x,tread.y-stair.chain[i+1].y));
  result.push_back({tread.x,tread.y,stair.region.yaw,length,stair.region.half_width,
    tread.z-.5*voxel,stair.region.max_z});
 }
 return result;
}

// Flood only observed elevated top surfaces connected to a detected stair chain.
// No region rectangle and no whole unknown component is filled.
inline TransitionFootprint transitionFootprint(
 const octomap::OcTree & tree,const std::vector<StairCandidate> & retained,
 int width,int height,double resolution,double ox,double oy,double floor,
 double max_step,std::chrono::steady_clock::time_point deadline,
 const StairScan * scan=nullptr,std::vector<StairCandidate> * resolved=nullptr) {
 using Timer=std::chrono::steady_clock;
 const auto begin=Timer::now();
 auto stairs=retained;
 TransitionFootprint result;result.cells.assign(width*height,0);
 if(stairs.empty() && (!scan || scan->candidates.empty())){result.complete=true;return result;}
 // Keep separate return heights. A ceiling above a low tread must not
 // erase that tread. The measured chain, not an absolute Z cutoff, seeds
 // the search; one cell cannot accumulate a stack of fictitious steps.
 struct Level {double z;int group{-1};};
 std::vector<std::vector<Level>> tops(width*height);
 const double r=tree.getResolution();
 auto expired=[&](){return std::chrono::steady_clock::now()>=deadline;};
 if(expired())return result;
 for(auto it=tree.begin_leafs();it!=tree.end_leafs();++it) {
  if(expired())return result;
  if(!tree.isNodeOccupied(*it))continue;
  double top=it.getZ()+it.getSize()*.5;
  if(top<floor+StairOptions{}.minimum_rise)continue;
  // OccupancyGrid resolution is float32. Shared voxel/grid faces must not
  // acquire a second cell due to roundoff accumulated across the slice.
  auto index=[&](double dx,bool upper) {
   double q=dx/resolution;
   if(std::abs(q-std::round(q))<2*std::numeric_limits<float>::epsilon()*std::max(1.,std::abs(q)))
    q=std::round(q);
   return int(upper?std::ceil(q)-1:std::floor(q));
  };
  int xmin=std::max(0,index(it.getX()-it.getSize()*.5-ox,false));
  int xmax=std::min(width-1,index(it.getX()+it.getSize()*.5-ox,true));
  int ymin=std::max(0,index(it.getY()-it.getSize()*.5-oy,false));
  int ymax=std::min(height-1,index(it.getY()+it.getSize()*.5-oy,true));
  for(int y=ymin;y<=ymax;++y)for(int x=xmin;x<=xmax;++x) {
   // Sample the occupied voxel's own XY; grid centres may lie outside a fine leaf.
   const double px=std::clamp(ox+(x+.5)*resolution,it.getX()-it.getSize()*.5+r*.01,it.getX()+it.getSize()*.5-r*.01);
   const double py=std::clamp(oy+(y+.5)*resolution,it.getY()-it.getSize()*.5+r*.01,it.getY()+it.getSize()*.5-r*.01);
   auto above=tree.search(px,py,top+r*.1);
   if(above && tree.isNodeOccupied(above))continue;
   // Reject an intermediate unobserved wall return mistaken for its top.
   bool vertical=false;
   for(double dz:{.10,.20}) {
    auto n=tree.search(px,py,top+dz);
    if(n && tree.isNodeOccupied(n))vertical=true;
   }
   if(vertical)continue;
   auto & column=tops[y*width+x];
   if(std::none_of(column.begin(),column.end(),[&](const Level & l){
      return std::abs(l.z-top)<r*.5;
   }))column.push_back({top});
  }
 }
 const auto indexed=Timer::now();
 result.index_ms=std::chrono::duration<double,std::milli>(indexed-begin).count();
 auto hits=[&](const StairCandidate & c){
   size_t count=0;
   for(const auto & p:c.chain){
     octomap::OcTreeKey key;
     if(!tree.coordToKeyChecked(p.x,p.y,p.z-.5*r,key))continue;
     const auto q=tree.keyToCoord(key);
     const int x=std::floor((q.x()-ox)/resolution),y=std::floor((q.y()-oy)/resolution);
     if(x<0 || y<0 || x>=width || y>=height)continue;
     const auto & column=tops[y*width+x];
     count+=std::any_of(column.begin(),column.end(),[&](auto & a){return std::abs(a.z-p.z)<=r*.5+1e-6;});
   }
   return count;
 };
 for(const auto & c:stairs)result.previous_hits+=hits(c);
 // detectStairs already verifies lateral width, direction and walkability.
 // Recheck direct support and usable tops against this very same tree.
 const StairOptions limits;
 std::vector<StairCandidate> fresh;
 if(scan && !scan->timed_out)for(const auto & c:scan->candidates){
   if(expired())return result;
   if(c.chain.size()<size_t(limits.minimum_steps) || hits(c)!=c.chain.size())continue;
   bool valid=true;
   for(size_t j=0;j<c.chain.size();++j){
     const auto & p=c.chain[j];
     for(double offset:{-.5*limits.minimum_width,0.,.5*limits.minimum_width}){
       double x=p.x-offset*std::sin(p.yaw),y=p.y+offset*std::cos(p.yaw);
       auto below=tree.search(x,y,p.z-.001),above=tree.search(x,y,p.z+.001);
       valid&=below && tree.isNodeOccupied(below) && !(above && tree.isNodeOccupied(above));
     }
     if(j){
       const auto & q=c.chain[j-1];
       double along=(p.x-q.x)*std::cos(p.yaw)+(p.y-q.y)*std::sin(p.yaw);
       valid&=along>0 && along<=limits.maximum_run+1e-6 &&
         p.z-q.z>=limits.minimum_rise-1e-6 && p.z-q.z<=limits.maximum_rise+1e-6;
     }
   }
   if(valid)fresh.push_back(c);
 }
 auto order=[](const StairCandidate& c){
   const auto &p=c.first_tread;
   return std::make_tuple(p.x,p.y,p.z,p.yaw,c.chain.size(),c.target.x,c.target.y,c.target.z);
 };
 std::stable_sort(fresh.begin(),fresh.end(),[&](auto&a,auto&b){return order(a)<order(b);});
 const auto matches=associateTreads(stairs,fresh,result.ambiguous);
 for(size_t i=0;i<fresh.size();++i){
   const auto &c=fresh[i];
   if(matches[i]<0){
     // A competing observation for an already assigned track is not a new stair.
     mergeStairEntries(stairs,{c});
     continue;
   }
   auto &old=stairs[matches[i]];
   const auto count=hits(old);
   if(count<old.chain.size() || c.chain.size()>count){old=c;++result.replaced;}
 }
 for(const auto & c:stairs)result.hits+=hits(c);
 // Measure connected native top strips. Never interpolate between separate
 // strips: a missing support or unobserved air ends that ray.
 std::ostringstream bounds;
 enum class Clearance {Clear,UnknownSupport,NoSupport,Wall,UnknownAir};
 std::map<std::tuple<int,int,int>,Clearance> columnClear;
 auto confirmed=[&](const auto& chain){
   return chain.size()>=size_t(limits.minimum_steps) &&
          chain.back().z-chain.front().z>=limits.minimum_chain_rise-r;
 };
 std::map<int,std::set<double>> seams;
 std::vector<std::vector<double>> lateral(tops.size());
 for(size_t k=0;k<stairs.size();++k){
   const auto& chain=stairs[k].chain;
   if(!confirmed(chain))continue;
   for(size_t j=0;j<chain.size();++j){
     if(expired())return result;
     const auto &p=chain[j];
     double c=std::cos(p.yaw),sn=std::sin(p.yaw);
     auto spanTo=[&](size_t m){
       return std::min(limits.maximum_run,.5*std::hypot(chain[m].x-p.x,chain[m].y-p.y));
     };
     // A seed may have a measured top but only partial observations above it.
     // Its ordinary propagation is local to this tread. Neither mode may
     // cross a missing/occupied top, or borrow a neighbour's air evidence.
     auto sample=[&](double x,double y,bool direct,const char*& reason,double z){
       const int ix=std::floor((x-ox)/resolution),iy=std::floor((y-oy)/resolution);
       octomap::OcTreeKey key;
       if(ix<0 || iy<0 || ix>=width || iy>=height ||
          !tree.coordToKeyChecked(x,y,z-.5*r,key)){reason="map_edge";return -1;}
       const int cell=iy*width+ix;
       auto [entry,missing]=columnClear.try_emplace(std::make_tuple(key[0],key[1],key[2]),Clearance::Clear);
       if(missing){
         auto support=tree.search(key);
         if(!support)entry->second=Clearance::UnknownSupport;
         else if(!tree.isNodeOccupied(support))entry->second=Clearance::NoSupport;
         else for(double dz=r*.5;dz<.20;dz+=r){
           auto air=tree.search(x,y,z+dz);
           if(!air)entry->second=Clearance::UnknownAir;
           else if(tree.isNodeOccupied(air)){entry->second=Clearance::Wall;break;}
         }
       }
       switch(entry->second){
         case Clearance::UnknownSupport:reason="unknown_support";return -1;
         case Clearance::NoSupport:reason="no_support";return -1;
         case Clearance::Wall:reason="wall";return -1;
         case Clearance::UnknownAir:if(direct){reason="unknown_air";return -1;}break;
         case Clearance::Clear:break;
       }
       if(std::none_of(tops[cell].begin(),tops[cell].end(),[&](const auto &a){
         return std::abs(a.z-z)<=.5*r+1e-6;
       })){reason="height_mismatch";return -1;}
       return cell;
     };
     const char* seed="ok";
     octomap::OcTreeKey origin;
     if(!tree.coordToKeyChecked(p.x,p.y,p.z-.5*r,origin))continue;
     const auto centre=tree.keyToCoord(origin);
     const bool direct=sample(centre.x(),centre.y(),true,seed,p.z)>=0;
     struct End {double along{},across{-1.};const char* stop{"no_seed"};};
     End left,right;
     const double limit=std::max(stairs[k].region.half_width,limits.minimum_width)+resolution;
     // Flood native columns, not projected cells. A corner touch alone
     // does not establish a continuous surface. Clip BEFORE visiting so
     // no path can go around a gap via another tread.
     const double back=j?spanTo(j-1):resolution;
     const double front=j+1<chain.size()?spanTo(j+1):resolution;
     using Offset=std::pair<int,int>;
     std::queue<Offset> pending;
     std::set<Offset> seen;
     pending.emplace(0,0);
     // A single raised return can split the native strip. Authenticate
     // a separate seed beyond it only on a measured three-tread section.
     // The raised column itself is never sampled as the lower surface.
     if(direct && r<=max_step && j && j+1<chain.size() &&
        chain[j-1].z<p.z && p.z<chain[j+1].z){
       auto onFlight=[&](double x,double y,double height){
         const char* why=nullptr;
         if(sample(x,y,true,why,height)<0)return false;
         for(size_t m:{j-1,j+1}){
           const auto &q=chain[m];
           const double run=c*(q.x-p.x)+sn*(q.y-p.y);
           if(sample(x+c*run,y+sn*run,true,why,q.z)<0)return false;
         }
         return true;
       };
       for(int sign:{-1,1}){
         // Use face neighbours along the dominant lateral axis, including
         // oblique flights. The depth clip below still applies.
         const bool lateralX=std::abs(sn)>std::abs(c);
         const int dx=lateralX?(sn>0?-sign:sign):0;
         const int dy=lateralX?0:(c>0?sign:-sign);
         for(int d=1;d*r<=limit;d++){
           const double x=centre.x()+dx*d*r,y=centre.y()+dy*d*r;
           const char* why=nullptr;
           if(sample(x,y,true,why,p.z)>=0)continue;
           if(std::string_view(why)!="wall" || (d+1)*r>limit)break;
           const double u=c*(x+dx*r-p.x)+sn*(y+dy*r-p.y);
           if(u>=-back && u<=front &&
              onFlight(x-dx*r,y-dy*r,p.z) && onFlight(x,y,p.z+r) &&
              onFlight(x+dx*r,y+dy*r,p.z)){
             pending.emplace(dx*(d+1),dy*(d+1));
             bounds<<" flank_seed="<<x+dx*r<<','<<y+dy*r<<" ";
           }
           break;
         }
       }
     }
     size_t connected=0;
     while(!pending.empty()){
       if(expired())return result;
       auto [a,b]=pending.front();
       pending.pop();
       if(!seen.emplace(a,b).second)continue;
       const double x=centre.x()+a*r,y=centre.y()+b*r;
       const double u=c*(x-p.x)+sn*(y-p.y),v=c*(y-p.y)-sn*(x-p.x);
       const char* reason="axis";
       const bool inside=u>=-back-1e-6 && u<=front+1e-6 &&
                         (direct || std::abs(v)<=limit);
       const int cell=inside?sample(x,y,direct,reason,p.z):-1;
       if(cell<0){
         if(a==0 && b==0)left.stop=right.stop=reason;
         for(int sign:{1,-1}){
           auto &end=sign>0?left:right;
           if(end.across>=0 && sign*v>end.across &&
              std::hypot(u-end.along,sign*v-end.across)<=r+1e-6)
             end.stop=reason;
         }
         continue;
       }
       ++connected;
       auto &heights=lateral[cell];
       if(std::find(heights.begin(),heights.end(),p.z)==heights.end())heights.push_back(p.z);
       if(v>=0 && v>left.across)left={u,v,"axis"};
       if(v<=0 && -v>right.across)right={u,-v,"axis"};
       pending.emplace(a+1,b);pending.emplace(a-1,b);
       pending.emplace(a,b+1);pending.emplace(a,b-1);
     }
     // A quantized tread can straddle two native heights. Only reconcile
     // a face-connected surface joining two independently measured
     // seeds. Neither seed's vertical matching interval is enlarged.
     // Restrict reconciliation to the raised alternative band checked
     // below. Lower ordinary supports must remain independent.
     if(direct && p.z>floor+2*max_step && p.z<floor+3*max_step){
       for(size_t other=0;other<stairs.size();++other){
         const auto& parallel=stairs[other].chain;
         if(other==k || !confirmed(parallel))continue;
         for(size_t t=0;t<parallel.size();++t){
           const auto& q=parallel[t];
           if(std::abs(q.z-p.z-r)>1e-6 || q.z>=floor+3*max_step ||
              std::cos(p.yaw-q.yaw)<std::cos(.35))continue;
           const double along=c*(q.x-p.x)+sn*(q.y-p.y);
           const double side=c*(q.y-p.y)-sn*(q.x-p.x);
           if(std::abs(along)>r+1e-6 || std::abs(side)<r ||
              std::abs(side)>limits.maximum_segment_length)continue;
           octomap::OcTreeKey target;
           if(!tree.coordToKeyChecked(q.x,q.y,q.z-.5*r,target) ||
              int(target[2])-int(origin[2])!=1)continue;
           const Offset goal{int(target[0])-int(origin[0]),int(target[1])-int(origin[1])};
           auto halfRun=[&](size_t m){
             return std::min(limits.maximum_run,.5*std::hypot(parallel[m].x-q.x,parallel[m].y-q.y));
           };
           const double before=t?halfRun(t-1):resolution;
           const double after=t+1<parallel.size()?halfRun(t+1):resolution;
           const double qc=std::cos(q.yaw),qs=std::sin(q.yaw);
           // Trace the shared depth window, not the bounding rectangle
           // of the seeds. Both exposed heights belong to measured seeds.
           std::set<Offset> examined;
           std::queue<Offset> todo;
           std::map<Offset,std::pair<int,double>> returns;
           bool linked=false,sharedFace=false;
           todo.emplace(0,0);
           while(!todo.empty()){
             if(expired())return result;
             const auto at=todo.front();todo.pop();
             if(!examined.insert(at).second)continue;
             const double x=centre.x()+at.first*r,y=centre.y()+at.second*r;
             const double u=c*(x-p.x)+sn*(y-p.y);
             const double w=qc*(x-q.x)+qs*(y-q.y);
             if(u < -back-1e-6 || u>front+1e-6 || w < -before-1e-6 || w>after+1e-6)continue;
             const char* reason="axis";
             int cell=sample(x,y,true,reason,p.z);
             const bool upper=cell<0;
             if(upper)cell=sample(x,y,true,reason,q.z);
             if(cell<0 || (at==goal && !upper))continue;
             if(at==goal)linked=true;
             const double height=upper?q.z:p.z;
             returns.emplace(at,std::make_pair(cell,height));
             for(int d:{-1,1})for(auto n:{Offset{at.first+d,at.second},Offset{at.first,at.second+d}}){
               auto it=returns.find(n);
               if(it!=returns.end() && it->second.first==cell && it->second.second!=height)
                 sharedFace=true;
             }
             for(int d:{-1,1}){
               todo.emplace(at.first+d,at.second);
               todo.emplace(at.first,at.second+d);
             }
           }
           if(linked && sharedFace)for(const auto& entry:returns)
             seams[entry.second.first].insert(entry.second.second);
         }
       }
     }
     bounds<<k<<'.'<<j<<" seed="<<p.x<<','<<p.y<<" z="<<p.z<<" observed="<<direct
       <<" seed_state="<<seed<<" native_count="<<connected;
     auto report=[&](const char* side,const End& end,int sign){
       bounds<<' '<<side<<'=';
       if(end.across<0)bounds<<"none";
       else bounds<<p.x+c*end.along-sn*sign*end.across<<','<<p.y+sn*end.along+c*sign*end.across;
       bounds<<':'<<end.stop;
     };
     report("L",left,1);report("R",right,-1);bounds<<"; ";
   }
 }
 result.endpoints=bounds.str();
 result.anchor_ms=std::chrono::duration<double,std::milli>(Timer::now()-indexed).count();
 if(resolved)*resolved=stairs;
 struct Node {int cell;double z;int group;};
 std::vector<Node> queue;
 std::vector<int> parent;
 auto root=[&](int g){while(parent[g]!=g)g=parent[g];return g;};
 auto visit=[&](int cell,double z,double tolerance,int group,bool ascending=false) {
  for(auto & level:tops[cell]) {
   if(std::abs(level.z-z)>tolerance+1e-6 || (ascending && level.z<z-r*.5))continue;
   if(level.group>=0){parent[root(level.group)]=root(group);continue;}
   level.group=group;
   queue.push_back({cell,level.z,group});
   if(!result.cells[cell]){result.cells[cell]=100;++result.marked;}
  }
 };
 // Only an actual chain may seed the flood. Constrain the initial flight
 // to its measured axis; a lateral wall or ceiling is not a landing.
 auto inFlight=[&](int i,double z) {
  for(double h:lateral[i])if(std::abs(z-h)<=max_step+1e-6)return true;
  for(const auto & s:stairs)if(!s.chain.empty()) {
   const auto & p=s.chain.front();
   const double dx=ox+(i%width+.5)*resolution-p.x,dy=oy+(i/width+.5)*resolution-p.y;
   const double c=std::cos(p.yaw),sn=std::sin(p.yaw);
   // Only use the axis envelope for continuation beyond the measured run.
   const auto &last=s.chain.back();
   if(confirmed(s.chain) &&
      c*dx+sn*dy<=c*(last.x-p.x)+sn*(last.y-p.y)+resolution*.5)continue;
   if(c*dx+sn*dy>=-StairOptions{}.maximum_run && z>=p.z-r &&
      std::abs(c*dy-sn*dx)<=std::max(s.region.half_width,StairOptions{}.minimum_width)+resolution)
    return true;
  }
  return false;
 };
 for(const auto & stair:stairs)for(const auto & p:stair.chain) {
  // Seed from the current voxel centre rather than rounding a historical
  // observation onto a shared grid face in the neighbouring column.
  octomap::OcTreeKey key;
  if(!tree.coordToKeyChecked(p.x,p.y,p.z-.5*r,key))continue;
  const auto centre=tree.keyToCoord(key);
  const int x=std::floor((centre.x()-ox)/resolution),y=std::floor((centre.y()-oy)/resolution);
  if(x>=0 && y>=0 && x<width && y<height) {
   const int group=parent.size();
   parent.push_back(group);
   visit(y*width+x,p.z,r*.5,group);
  }
 }
 for(size_t head=0;head<queue.size();++head) {
  if(expired())return result;
  const auto [i,z,group]=queue[head];
  const int x=i%width,y=i/width;
  for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
   if(dx==0 && dy==0)continue;
   const int nx=x+dx,ny=y+dy;
   if(nx<0 || ny<0 || nx>=width || ny>=height)continue;
   if(!inFlight(ny*width+nx,z))continue;
   visit(ny*width+nx,z,max_step,group,true);
   // A single missing return may interrupt the measured rim. The two
   // real endpoints must still be within ONE step of each other.
   const bool along=std::any_of(stairs.begin(),stairs.end(),[&](const auto &s){
     return !s.chain.empty() && std::abs(dx*std::cos(s.chain.front().yaw)+dy*std::sin(s.chain.front().yaw))>.707;
   });
   if(along && (dx==0 || dy==0) && 2*resolution<=StairOptions{}.maximum_run && tops[ny*width+nx].empty() &&
      nx+dx>=0 && ny+dy>=0 && nx+dx<width && ny+dy<height && inFlight((ny+dy)*width+nx+dx,z))
     visit((ny+dy)*width+nx+dx,z,max_step,group,true);
  }
 }
 // On a switchback, the middle of the landing can be shadowed.
 // Require a measured far rim at the landing elevation AND a sequence
 // of real ascending returns in the reverse direction before joining it.
 // No interpolated return is ever used to establish the next rise.
 const StairOptions opt;
 // Distances are between cell centres. Include the two projected half-cells.
 const double span=2*opt.landing_radius+opt.maximum_run+resolution;
 const auto first_count=queue.size();
 for(const auto & stair:stairs) {
  if(stair.chain.size()<size_t(opt.minimum_steps))continue;
  const double ux=std::cos(stair.region.yaw),uy=std::sin(stair.region.yaw);
  const auto & start=stair.chain.front();
  auto project=[&](int i) {
   const double dx=ox+(i%width+.5)*resolution-start.x;
   const double dy=oy+(i/width+.5)*resolution-start.y;
   return std::make_pair(ux*dx+uy*dy,ux*dy-uy*dx);
  };
  auto offset=[&](int i,double along,double across) {
   const int x=i%width+std::lround((along*ux-across*uy)/resolution);
   const int y=i/width+std::lround((along*uy+across*ux)/resolution);
   return x>=0 && x<width && y>=0 && y<height?y*width+x:-1;
  };
  const size_t follow=queue.size();
  double extent=0.;
  for(size_t k=0;k<first_count;++k)
   extent=std::max(extent,project(queue[k].cell).first);
  for(size_t k=0;k<first_count;++k) {
   if(expired())return result;
   const auto node=queue[k];
   if(node.z<stair.chain.back().z+opt.minimum_chain_rise)continue;
   const auto [run,side]=project(node.cell);
   if(run<opt.maximum_run || std::abs(side)>span)continue;
   for(int sign:{-1,1})for(int step=1;step*resolution<=span;step++) {
    if(step*resolution<opt.minimum_width)continue;
    // Opposite rim returns may be staggered by one projected cell.
    for(int stagger:{0,-1,1}) {
     const int end=offset(node.cell,stagger*resolution,sign*step*resolution);
     if(end<0 || result.cells[end])continue;
     for(const auto & rim:tops[end]) {
      if(rim.group>=0 || std::abs(rim.z-node.z)>max_step+1e-6)continue;
      double z=rim.z,last=0.;
      std::vector<std::pair<int,double>> rises;
      for(int n=1;n*resolution<=run && n*resolution-last<=opt.maximum_run+1e-6;++n) {
       const int i=offset(end,-n*resolution,0.);
       if(i<0)break;
       double next=z;
       for(const auto & l:tops[i])if(l.z>=z+opt.minimum_rise && l.z<=z+max_step+1e-6)
         next=std::max(next,l.z);
       if(next==z)continue;
       rises.emplace_back(i,next);z=next;last=n*resolution;
       if(rises.size()>=size_t(opt.minimum_steps) && z-rim.z>=opt.minimum_chain_rise) {
        visit(end,rim.z,r*.5,node.group);
        for(auto [cell,top]:rises)visit(cell,top,r*.5,node.group);
        break;
       }
      }
     }
    }
   }
  }
  for(size_t k=follow;k<queue.size();++k) {
   if(expired())return result;
   const auto node=queue[k];
   for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
    if(!dx && !dy)continue;
    const int x=node.cell%width+dx,y=node.cell/width+dy;
    if(x<0 || y<0 || x>=width || y>=height)continue;
    const int i=y*width+x;
    auto [run,side]=project(i);
    // A return flight has to stay on the side of the measured far rim.
    // Do not flood downhill along vertical returns onto unrelated walls.
    if(run<0. || run>extent+opt.landing_radius || std::abs(side)>2*span ||
       std::abs(side)<opt.minimum_width-resolution)continue;
    visit(i,node.z,max_step,node.group,true);
    if((dx==0 || dy==0) && tops[i].empty() && 2*resolution<=opt.maximum_run &&
       x+dx>=0 && y+dy>=0 && x+dx<width && y+dy<height) {
      const int next=(y+dy)*width+x+dx;
      auto [along,across]=project(next);
      if(along>=0. && along<=extent+opt.landing_radius && std::abs(across)<=2*span &&
         std::abs(across)>=opt.minimum_width-resolution)
        visit(next,node.z,max_step,node.group,true);
    }
   }
  }
 }
 // Only interpolate a missing projection between measured returns of
 // this same connected surface. Interpolated cells never seed the flood
 // or reserve a footstep. The lower-floor ingress check is independent.
 for(const auto & node:queue) {
  if(expired())return result;
  const int x=node.cell%width,y=node.cell/width;
  for(int stride:{1,width}) {
   const int limit=stride==1?width-x:height-y;
   for(int k=1;k<limit && (k-1)*resolution<=span;++k) {
    const int end=node.cell+k*stride;
    if(result.cells[end]!=100)continue;
    if(std::any_of(tops[end].begin(),tops[end].end(),[&](const Level & l){
       return l.group>=0 && root(l.group)==root(node.group) && std::abs(l.z-node.z)<=max_step+1e-6;
    }))for(int j=1;j<k;++j) {
      auto & mark=result.cells[node.cell+j*stride];
      if(!mark)mark=50;
    }
    break;
   }
  }
 }
 for(size_t i=0;i<result.cells.size();++i) {
  auto & mark=result.cells[i];
  // A connected seed-to-seed path is direct evidence, even if the
  // ascending-only coarse flood missed a downward quantization edge.
  // Never propagate this attribution to neighbours or a separate deck.
  auto seam=seams.find(i);
  auto onSeam=[&](double z){
    return seam!=seams.end() && std::any_of(seam->second.begin(),seam->second.end(),
      [&](double h){return std::abs(z-h)<=.5*r+1e-6;});
  };
  if(!mark && seam==seams.end())continue;
  // Never suppress a distinct raised surface below the projection.
  const bool alternative=std::any_of(tops[i].begin(),tops[i].end(),[&](const Level & l) {
    return l.group<0 && l.z>floor+2*max_step && !onSeam(l.z);
  });
  if(alternative) {
    if(mark==100)--result.marked;
    mark=0;
  }else {
    if(mark==50){mark=100;++result.marked;}
    // 90 denotes a measured low tread in the cross section, never a
    // projected upper flight or an interpolated shadow. Insist on a
    // confirmed rising chain with a return at this elevation and run.
    // Apply the highest priority exactly once, after all projections.
    const bool low=std::any_of(tops[i].begin(),tops[i].end(),[&](const Level& l){
      if(l.z<=floor+max_step || l.z>=floor+3*max_step)return false;
      return onSeam(l.z) || (l.group>=0 &&
        std::any_of(lateral[i].begin(),lateral[i].end(),[&](double z){
          return std::abs(l.z-z)<=.5*r+1e-6;
        }));
    });
    if(low){if(!mark)++result.marked;mark=90;}
  }
 }
 result.complete=!expired();return result;
}
}
