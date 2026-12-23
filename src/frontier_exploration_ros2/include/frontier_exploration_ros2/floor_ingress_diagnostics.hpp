#pragma once
#include "frontier_exploration_ros2/floor_ingress.hpp"
#include <ostream>
#include <stdexcept>

namespace frontier_exploration_ros2 {
// Offline counterfactual only. Membership is not exclusive: a target can
// have both an interior path and a path re-entering the mission boundary.
struct IngressSources {
  std::vector<uint8_t> in_bounds_only,out_of_bounds_bypass,border_seed;
  void csv(std::ostream & out) const {
    out<<"cell,in_bounds_only,out_of_bounds_bypass,border_seed\n";
    for(size_t i=0;i<in_bounds_only.size();++i)
      out<<i<<','<<int(in_bounds_only[i])<<','<<int(out_of_bounds_bypass[i])
         <<','<<int(border_seed[i])<<'\n';
  }
};
inline IngressSources diagnoseIngressSources(const FloorIngress & g,
  const detail::HeightDomains & domains,int w,int h,int start,double floor,double step,
  const std::vector<int8_t> & hint,const std::vector<uint8_t> & inside,
  const detail::StairEvidence * trace=nullptr)
{
  const size_t n=domains.size();
  if(!g.complete || !g.bounded_complete || w<=0 || h<=0 || size_t(w)*h!=n ||
     start<0 || size_t(start)>=n || inside.size()!=n || hint.size()!=n ||
     g.possible.size()!=n || g.ordinary_possible.size()!=n || g.nominal_possible.size()!=n)
    throw std::invalid_argument("Incomplete ingress diagnostics");
  auto allowed=[&](int i) {
    if(!g.withinStairDomain(i))return false;
    if(trace)return g.possible[i] && trace->measured[i]!=2 &&
      !(trace->measured[i] && !g.nominal_possible[i] && !g.ordinary_possible[i]);
    return g.possible[i] && hint[i]!=90 &&
      !(hint[i]==100 && !g.nominal_possible[i] && !g.ordinary_possible[i]);
  };
  const auto * portals=trace && !trace->portals.blocked.empty()?&trace->portals:nullptr;
  const auto * barriers=trace && !trace->barriers.empty()?&trace->barriers:nullptr;
  // Track both histories per cell AND height. Subtracting two floods would
  // hide a bypass wherever a local route happens to exist too.
  detail::HeightDomains reached(2*n);
  std::vector<size_t> queue;
  std::vector<uint8_t> queued(2*n);
  auto offer=[&](int cell,bool left,double lo,double hi) {
    if(!allowed(cell))return;
    const auto key=cell+((left || !inside[cell])?n:0);
    for(auto band:domains[cell]) {
      if(!detail::addReachableHeight(reached[key],std::max(lo,band.first),std::min(hi,band.second)))continue;
      if(!queued[key]){queued[key]=1;queue.push_back(key);}
    }
  };
  offer(start,false,floor,floor);
  if(queue.empty())offer(start,false,-INFINITY,INFINITY);
  for(size_t i=0;i<queue.size();++i) {
    const auto key=queue[i];queued[key]=0;
    const int cell=key%n;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
      const int x=cell%w+dx,y=cell/w+dy;
      if((!dx && !dy) || x<0 || y<0 || x>=w || y>=h)continue;
      for(auto z:reached[key])for(auto to:domains[y*w+x]) {
        const double delta=step+1e-8;
        if(portals && !portals->open(cell,dx,dy,z,to,delta))continue;
        const double lo=std::max(z.first-delta,to.first),hi=std::min(z.second+delta,to.second);
        if(lo<=hi)detail::sweepBands(barriers,cell,y*w+x,z,lo,hi,[&](double l,double h){offer(y*w+x,key>=n,l,h);});
      }
    }
  }
  IngressSources result;
  result.border_seed=detail::floodFeet(domains,w,h,1,-1,floor,step,true,allowed,
    std::chrono::steady_clock::time_point::max(),portals,barriers);
  for(size_t i=0;i<n;++i) {
    result.in_bounds_only.push_back(inside[i] && !reached[i].empty());
    result.out_of_bounds_bypass.push_back(inside[start] && inside[i] && !reached[n+i].empty());
  }
  if(trace && trace->coupling){
    const auto & graph=*trace->coupling;
    const auto local=graph.flood(start,false,[&](int i){return inside[i] && allowed(i);},nullptr,true);
    const auto robot=graph.flood(start,false,allowed,nullptr,true);
    const auto border=graph.flood(-1,true,allowed,nullptr,true);
    for(size_t i=0;i<n;++i){
      result.in_bounds_only[i]&=local[i];
      result.out_of_bounds_bypass[i]&=robot[i];
      result.border_seed[i]&=border[i];
    }
  }
  return result;
}
}
