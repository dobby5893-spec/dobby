#pragma once

#include "frontier_exploration_ros2/map_consistency.hpp"
#include "go2_surface_3d_planner/surface_graph.hpp"
#include <array>
#include <tuple>
#include <future>
#include <unordered_map>
#include <set>
#include <map>
#include <vector>

namespace frontier_exploration_ros2
{
// Geometry used for negative evidence only. This deliberately admits more
// poses than SurfaceGraph. Unknown support stays possible; only measured
// empty space or the absence of an exposed top can rule a height out.
struct FloorIngressModel
{
  double radius{0}, offset{0}, bottom{0}, height{0}, step{0}, support_probe{0};
  auto values() const {return std::make_tuple(radius, offset, bottom, height, step, support_probe);}
  bool valid() const
  {
    return std::isfinite(radius) && std::isfinite(offset) && std::isfinite(bottom) &&
      std::isfinite(height) && std::isfinite(step) && std::isfinite(support_probe) &&
      radius>std::abs(offset) && support_probe>0 &&
      bottom>=0 && step>0 && height-bottom>2*step;
  }
};

inline FloorIngressModel floorIngressModel(const go2_surface_3d_planner::SurfaceSearchConfig & config)
{
  return {config.collision_radius,config.cylinder_offset,config.body_bottom,config.body_height,
    std::max(config.z_resolution,config.max_step_height),config.support_probe_depth};
}

struct RaisedSupport {double x,y,half,top;};
struct FloorIngress
{
  enum Block : uint8_t {Open, ObservedCollision, ObservedDrop, NoPotentialSupport};
  std::vector<uint8_t> blocked, possible;
  bool complete{false},bounded_complete{false};
  bool height_context_unverified{false};
  double low_feet{0.},high_feet{0.};
  std::vector<uint8_t> elevation_context, nominal_possible;
  std::vector<RaisedSupport> raised;
  // Upper alternatives touching each cell, in the same coordinates as the
  // independently reconstructed stair mask.
  std::vector<uint8_t> ordinary_possible;
  std::vector<uint8_t> behind_stairs;
  bool has_stair_section{false};
  bool border_isolated{false};
  double demand_ms{};
  size_t demand_cells{};
  std::vector<int> reachable_border;
  std::vector<uint8_t> stair_domain;
  bool withinStairDomain(int cell) const {
    return stair_domain.empty() || stair_domain[cell];
  }

  bool excludes(const std::vector<int> & cells) const
  {
    return complete && !cells.empty() && std::all_of(cells.begin(), cells.end(), [&](int cell) {
      return cell>=0 && size_t(cell)<possible.size() && !possible[cell];
    });
  }
};

inline bool verifiedTransitionBand(const nav_msgs::msg::OccupancyGrid & stair_hint,
  const FloorIngress & ingress)
{
  return ingress.complete && ingress.bounded_complete &&
    ingress.nominal_possible.size()==stair_hint.data.size() &&
    ingress.possible.size()==stair_hint.data.size();
}
inline bool verifiedStairColumn(const nav_msgs::msg::OccupancyGrid & floor,
  const nav_msgs::msg::OccupancyGrid & stair_hint,const FloorIngress & ingress,int cell)
{
  // The stair chain only identifies a possible upper surface. A verified
  // band and the current lower-floor ingress proof are both required.
  return cell>=0 && size_t(cell)<floor.data.size() &&
    size_t(cell)<stair_hint.data.size() && size_t(cell)<ingress.nominal_possible.size() &&
    verifiedTransitionBand(stair_hint,ingress) && stair_hint.data[cell]==100 && !ingress.nominal_possible[cell] &&
    size_t(cell)<ingress.possible.size() &&
    (!ingress.possible[cell] || (ingress.ordinary_possible.size()==floor.data.size() &&
      !ingress.ordinary_possible[cell]));
}

inline bool verifiedTransitionCell(const nav_msgs::msg::OccupancyGrid & floor,
  const nav_msgs::msg::OccupancyGrid & stair_hint,const FloorIngress & ingress,int cell)
{
  if(cell<0 || size_t(cell)>=floor.data.size() || floor.data[cell]>=0)return false;
  // A projected wall or isolated cavity is not evidence of an upper
  // entrance. With a measured section require a robot-side path as well.
  if(!ingress.has_stair_section && verifiedStairColumn(floor,stair_hint,ingress,cell))return true;
  return verifiedTransitionBand(stair_hint,ingress) && ingress.behind_stairs.size()==floor.data.size() &&
    ingress.behind_stairs[cell];
}

// Keep geometric reachability distinct from ownership. A reservation
// vetoes a transition claim, but never certifies inaccessibility.
inline bool transitionOwner(bool geometric,bool reserved)
{
  return geometric && !reserved;
}

// Exclude a centre square only when every height is blocked by the
// body envelope or lacks even potential support. Unknown stays possible.
namespace detail
{
struct IngressHeightBand {double low, high;};

// Owned by one immutable pair evaluation. All height domains share native
// voxel states; a new evaluation (including authorization) builds its own.
// Outside this bounded accelerator always fall back to the original tree.
struct IngressColumns {
  const octomap::OcTree & tree;
  double v;
  int x0,y0,z0,nx,ny,nz;
  std::vector<unsigned char> states;
  struct Leaf {double x,y,z,r;};
  std::vector<Leaf> solids,voids;
  bool ready=false;
  IngressColumns(const PairedFloorMap & pair,const FloorIngressModel & body,
    std::chrono::steady_clock::time_point deadline):tree(*pair.tree),v(tree.getResolution()) {
    const auto & f=pair.floor->info;
    x0=int(std::floor(f.origin.position.x/v))-1;
    y0=int(std::floor(f.origin.position.y/v))-1;
    z0=int(std::floor((f.origin.position.z-body.support_probe-4*body.step)/v))-3;
    nx=int(std::ceil(f.width*f.resolution/v))+4;
    ny=int(std::ceil(f.height*f.resolution/v))+4;
    nz=int(std::ceil((body.height+body.support_probe+24*body.step)/v))+6;
    if(double(nx)*ny*nz<=64*1024*1024)states.resize(size_t(nx)*ny*nz);
    size_t tick=0;
    for(auto it=tree.begin_leafs();it!=tree.end_leafs();++it){
      if(!(tick++%1024) && std::chrono::steady_clock::now()>=deadline)return;
      const double half=it.getSize()*.5;
      const bool solid=tree.isNodeOccupied(*it);
      if(solid || 2*half>=5*body.step+body.support_probe+4*v-1e-8)
        (solid?solids:voids).push_back({it.getX(),it.getY(),it.getZ(),half});
      if(states.empty())continue;
      const int m=1<<(tree.getTreeDepth()-it.getDepth());
      const int base=1<<(tree.getTreeDepth()-1);
      const auto & key=it.getKey();
      const int a=int(key[0])-base-m/2-x0,b=int(key[1])-base-m/2-y0,c=int(key[2])-base-m/2-z0;
      if(c>=nz || c+m<=0)continue;
      for(int i=std::max(0,a);i<std::min(a+m,nx);++i)
        for(int j=std::max(0,b);j<std::min(b+m,ny);++j){
          auto p=states.data()+(size_t(i)*ny+j)*nz;
          std::fill(p+std::max(0,c),p+std::min(c+m,nz),solid?2:1);
        }
    }
    ready=true;
  }
  int state(int i,int j,int k) const {
    if(!states.empty() && unsigned(i-x0)<unsigned(nx) && unsigned(j-y0)<unsigned(ny) &&
       unsigned(k-z0)<unsigned(nz))return states[(size_t(i-x0)*ny+j-y0)*nz+k-z0];
    const auto * n=tree.search((i+.5)*v,(j+.5)*v,(k+.5)*v);
    return !n?0:tree.isNodeOccupied(n)?2:1;
  }
  int at(double x,double y,double z) const {
    return state(int(std::floor(float(x)/v)),int(std::floor(float(y)/v)),int(std::floor(float(z)/v)));
  }
};

// Compute the same transitive step envelope once, using measured top
// surfaces. Adjacent returns from a vertical face cannot provide a stance
// if one occupied point intersects the common body core for the whole leaf.
inline bool collectRaisedSupports(const PairedFloorMap & pair,const FloorIngressModel & body,
  IngressHeightBand & band,std::vector<RaisedSupport> & elevated,
  std::chrono::steady_clock::time_point deadline,const IngressColumns & cache)
{
  const auto & tree=*pair.tree;
  const double r=tree.getResolution();
  const double core=std::sqrt(body.radius*body.radius-body.offset*body.offset)-1e-6;
  const auto base=band;
  std::vector<RaisedSupport> candidates;
  for(const auto & it:cache.solids) {
    if(std::chrono::steady_clock::now()>=deadline)return false;
    const double half=it.r,z=it.z+half;
    if(z>=base.low-1e-8 && z<=base.high+1e-8)continue;
    if(cache.at(it.x,it.y,z+body.bottom+.5*r)!=1 ||
       cache.at(it.x,it.y,z+body.height-.5*r)!=1)continue;
    const double inner=core-std::sqrt(2.)*half;
    bool wall=false;
    if(inner>0.) {
      const octomap::point3d lo(it.x-inner,it.y-inner,z+body.bottom);
      const octomap::point3d hi(it.x+inner,it.y+inner,z+body.height);
      for(auto n=tree.begin_leafs_bbx(lo,hi);n!=tree.end_leafs_bbx();++n) {
        if(tree.isNodeOccupied(*n) && n.getZ()>z+body.bottom && n.getZ()<z+body.height &&
           std::hypot(n.getX()-it.x,n.getY()-it.y)<inner){wall=true;break;}
      }
    }
    if(!wall)candidates.push_back({it.x,it.y,half,z});
  }
  // Grow through adjacent measured supports, not through a list of
  // unrelated heights from different parts of the map. Keep alternative
  // branches and all offsets that can intersect a body-length move.
  const double span=2*(body.radius+std::abs(body.offset));
  std::map<std::pair<int,int>,std::vector<size_t>> bins;
  std::vector<uint8_t> reached(candidates.size());
  auto visit=[&](size_t i) {
    reached[i]=1;
    const auto & p=candidates[i];
    band.low=std::min(band.low,p.top);band.high=std::max(band.high,p.top);
    elevated.push_back(p);
  };
  for(size_t i=0;i<candidates.size();++i) {
    const auto & p=candidates[i];
    if(p.top<=base.high+body.step+1e-8 && p.top>=base.low-body.step-1e-8)visit(i);
    else for(int y=int(std::floor((p.y-p.half)/span));y<=int(std::floor((p.y+p.half)/span));++y)
      for(int x=int(std::floor((p.x-p.half)/span));x<=int(std::floor((p.x+p.half)/span));++x)
        bins[{x,y}].push_back(i);
  }
  for(size_t j=0;j<elevated.size();++j) {
    if(std::chrono::steady_clock::now()>=deadline)return false;
    const auto p=elevated[j];
    for(int y=int(std::floor((p.y-p.half)/span))-1;y<=int(std::floor((p.y+p.half)/span))+1;++y)
      for(int x=int(std::floor((p.x-p.half)/span))-1;x<=int(std::floor((p.x+p.half)/span))+1;++x) {
        auto b=bins.find({x,y});
        if(b==bins.end())continue;
        for(auto i:b->second) {
          if(reached[i])continue;
          const auto & q=candidates[i];
          const double reach=p.half+q.half+span;
          if(std::abs(p.top-q.top)<=body.step+1e-8 &&
             std::abs(p.x-q.x)<=reach && std::abs(p.y-q.y)<=reach)visit(i);
        }
      }
  }
  return true;
}

// Feasible feet are a union, not the convex hull of the free bands. Keep
// separate reachable pieces even when they share an XY and a yaw sector.
using HeightInterval=std::pair<double,double>;
using HeightDomains=std::vector<std::vector<HeightInterval>>;

inline bool addReachableHeight(std::vector<HeightInterval> & reached,double lo,double hi)
{
  if(lo>hi)return false;
  auto pos=reached.begin();
  while(pos!=reached.end() && pos->second<lo)++pos;
  if(pos!=reached.end() && pos->first<=lo && pos->second>=hi)return false;
  if(pos==reached.end() || pos->first>hi)reached.insert(pos,{lo,hi});
  else {
    pos->first=std::min(pos->first,lo);
    pos->second=std::max(pos->second,hi);
    auto next=pos+1;
    while(next!=reached.end() && next->first<=pos->second) {
      pos->second=std::max(pos->second,next->second);++next;
    }
    reached.erase(pos+1,next);
  }
  return true;
}

// Any overlapping native column can witness an optimistic stance. Sample
// OctoMap keys at native centres so pruning/expansion cannot change the result.
// Unknown spans may hide a top anywhere. Solid interiors contribute only
// their exposed upper face, never a sequence of artificial footholds.
inline std::vector<HeightInterval> potentialFeet(const octomap::OcTree & tree,
  double x,double y,double size,IngressHeightBand limits,double depth,const IngressColumns * cache=nullptr)
{
  std::vector<HeightInterval> out;
  const double v=tree.getResolution();
  const auto index=[&](double a) {
    const double q=a/v;
    return int(std::abs(q-std::round(q))<1e-5?std::round(q):std::floor(q));
  };
  const auto upper=[&](double a){return -index(-a);};
  const int bottom=index(limits.low-depth)-1,top=upper(limits.high);
  const auto offer=[&](double lo,double hi) {
    addReachableHeight(out,std::max(limits.low,lo),std::min(limits.high,hi));
  };
  for(int j=index(y);j<upper(y+size);++j)for(int i=index(x);i<upper(x+size);++i) {
    bool solid=false;
    for(int k=bottom;k<=top;++k) {
      int state;
      if(cache)state=cache->state(i,j,k);
      else {
        const auto * node=tree.search((i+.5)*v,(j+.5)*v,(k+.5)*v);
        state=!node?0:tree.isNodeOccupied(node)?2:1;
      }
      const bool occupied=state==2;
      if(solid && !occupied)offer(k*v,k*v+depth);
      if(!state)offer(k*v+1e-9,(k+1)*v+depth);
      solid=occupied;
    }
    if(out.size()==1 && out.front().first<=limits.low && out.front().second>=limits.high)return out;
  }
  return out;
}

// A continuous centre trajectory must intersect the shared face (diagonal:
// the shared vertex). Each interval is backed by a measured voxel covering
// the ENTIRE feature even for the inscribed, orientation-independent body.
// No free-space inference from the mission boundary or from the 2D slice.
struct StairPortals {
  HeightDomains blocked;
  int width{};
  // Cache height-independent open directions. A constrained edge still
  // needs the exact two intervals on each visit, including after a cut.
  std::vector<uint16_t> unrestricted;
  void reset(int w,int h) {width=w;blocked.assign(3*w*h,{});unrestricted.clear();}
  void indexEdges(){
    const int n=int(blocked.size()/3);
    unrestricted.assign(n,0);
    for(int i=0;i<n;++i)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
      int corner=i+std::max(dx,0)+width*std::max(dy,0);
      if(corner<n && blocked[3*corner+(dx && dy?0:dx?1:2)].empty())
        unrestricted[i]|=1u<<(4+3*dy+dx);
    }
  }
  void add(int cell,double dx,double dy,double x0,double y0,double radius2,double lo,double hi) {
    auto mark=[&](int feature,double x,double y){
      if(x*x+y*y<radius2)addReachableHeight(blocked[3*cell+feature],lo,hi);
    };
    mark(0,x0,y0); // lower left vertex
    mark(1,x0,dy); // left face
    mark(2,dx,y0); // bottom face
  }
  bool open(int cell,int dx,int dy,HeightInterval from,HeightInterval to,double step) const {
    if(blocked.empty() || (!unrestricted.empty() && (unrestricted[cell]&(1u<<(4+3*dy+dx)))))return true;
    const int corner=cell+std::max(dx,0)+width*std::max(dy,0);
    const auto & ranges=blocked[3*corner+(dx && dy?0:dx?1:2)];
    // Retain a crossing if ANY intermediate height may work, including
    // a step between disjoint bands. Never use a centre-height sample.
    const double lo=std::min(std::max(from.first,to.first-step),std::max(to.first,from.first-step));
    const double hi=std::max(std::min(from.second,to.second+step),std::min(to.second,from.second+step));
    for(auto r:ranges)if(r.first<lo && r.second>hi)return false;
    return true;
  }
};
// Stair-only relaxation. A sector covers every intermediate heading,
// not just its sampled centre. For each cylinder, use the farthest possible
// XY in the cell and subtract its maximum angular displacement. A failed
// centre sample alone can never remove a sector.
enum class StairStage {Baseline, Stance, Sweep, Isolation};
struct StairBarriers : HeightDomains {
  using HeightDomains::HeightDomains;
  using Angles=std::array<std::vector<HeightInterval>,8>;
  std::unordered_map<int,Angles> headings;
  std::vector<uint8_t> constrained;
};
struct StairMotion {
  HeightDomains support;
  StairBarriers barriers;
  struct Box {double x,y,r,lo,hi;};
  std::vector<Box> boxes;
  std::vector<std::vector<size_t>> nearby;
  explicit StairMotion(size_t n):support(n),barriers(n),nearby(n){barriers.constrained.resize(n);}
  bool refine(HeightDomains & domains,int width,double resolution,const FloorIngressModel & body,
    StairStage stage,std::chrono::steady_clock::time_point deadline) {
    constexpr int sectors=std::tuple_size<StairBarriers::Angles>::value;
    const double margin=go2_surface_3d_planner::SurfaceSearchConfig{}.clearance_margin;
    const double r=body.radius+margin-2*std::abs(body.offset)*std::sin(M_PI/(4*sectors))-1e-6;
    std::array<std::pair<double,double>,sectors> shifts{};
    for(int j=0;j<sectors;++j)
      shifts[j]={body.offset*std::cos(j*M_PI/sectors),body.offset*std::sin(j*M_PI/sectors)};
    const int n=int(domains.size());
    for(int i=0;i<n;++i){
      if((i%128)==0 && std::chrono::steady_clock::now()>=deadline)return false;
      if(domains[i].empty())continue;
      auto & cell=domains[i];
      if(!nearby[i].empty() && r>0){
        std::array<std::vector<HeightInterval>,sectors> blocked;
        for(size_t index:nearby[i]){
          const auto & b=boxes[index];
          if(b.hi<cell.front().first-body.step || b.lo>cell.back().second+body.step)continue;
          const double bx=b.x+(i%width+.5)*resolution,by=b.y+(i/width+.5)*resolution;
          for(int j=0;j<sectors;++j){
            const auto [x,y]=shifts[j];
            for(int sign:{-1,1}){
              const double dx=std::max(0.,std::abs(bx+sign*x)+resolution*.5-b.r);
              const double dy=std::max(0.,std::abs(by+sign*y)+resolution*.5-b.r);
              if(dx*dx+dy*dy<r*r){addReachableHeight(blocked[j],b.lo,b.hi);break;}
            }
          }
        }
        auto & all=barriers[i];all=blocked[0];
        for(int j=1;j<sectors && !all.empty();++j){
          std::vector<HeightInterval> both;
          for(auto a:all)for(auto b:blocked[j])
            addReachableHeight(both,std::max(a.first,b.first),std::min(a.second,b.second));
          all.swap(both);
        }
        std::vector<HeightInterval> kept;
        for(auto [lo,hi]:cell){
          for(auto b:all){
            if(b.second<=lo || b.first>=hi)continue;
            if(b.first>=lo)kept.emplace_back(lo,b.first);
            lo=std::max(lo,b.second);
          }
          if(lo<=hi)kept.emplace_back(lo,hi);
        }
        cell.swap(kept);
        if(stage>=StairStage::Sweep && !cell.empty() &&
           std::any_of(blocked.begin(),blocked.end(),[](const auto & v){return !v.empty();}))
          {barriers.constrained[i]=1;barriers.headings.emplace(i,std::move(blocked));}
      }
      if(stage==StairStage::Stance || cell.empty())continue;
      // Centre is already mandatory. Each offset probe may use either
      // overlapping neighbour, including unknowns. Never infer a void
      // outside the map or from a neighbour's clipped height domain.
      const double shift=.55*body.radius/resolution;
      const int near=int(std::floor(shift)),far=int(std::ceil(shift));
      if(i%width<far || i%width+far>=width || i<far*width || i+far*width>=n)continue;
      std::vector<HeightInterval> supported;
      for(auto band:cell){
        std::array<std::vector<HeightInterval>,4> sides;
        int k=0;
        for(int stride:{1,-1,width,-width}){
          for(int off=near;off<=far;++off)
            for(auto b:support[i+stride*off])
              addReachableHeight(sides[k],std::max(band.first,b.first),std::min(band.second,b.second));
          ++k;
        }
        for(int a=0;a<4;++a)for(int b=0;b<a;++b)
          for(auto l:sides[a])for(auto u:sides[b])
            addReachableHeight(supported,std::max(l.first,u.first),std::min(l.second,u.second));
      }
      cell.swap(supported);
    }
    return true;
  }
};
// A continuous step confined to two adjacent cells cannot cross any height
// blocked for all poses in BOTH cells. Preserve each connected component.
template<class Offer>
inline void sweepBands(const StairBarriers * barriers,int i,int j,HeightInterval from,
 double lo,double hi,Offer offer){
  if(barriers)for(auto a:(*barriers)[i])for(auto b:(*barriers)[j]){
    const double l=std::max(a.first,b.first),h=std::min(a.second,b.second);
    if(l>=h)continue;
    if(from.second<=l)hi=std::min(hi,l);
    if(from.first>=h)lo=std::max(lo,h);
  }
  if(lo>hi)return;
  if(barriers && !barriers->constrained.empty() && barriers->constrained[i] && barriers->constrained[j]){
    const auto p=barriers->headings.find(i),q=barriers->headings.find(j);
    if(p!=barriers->headings.end() && q!=barriers->headings.end()){
      // During the step, heading is continuous modulo pi. Bound all possible
      // rotations (including turning while moving) by angular connectivity
      // over the whole intervening height band. Uncertain sectors stay open.
      const auto sealed=[](const auto & intervals,double l,double h){
        for(auto z:intervals)if(z.first<l && z.second>h)return true;
        return false;
      };
      const double low=std::min(from.first,lo),high=std::max(from.second,hi);
      unsigned source=0,target=0,open=0;
      constexpr unsigned count=std::tuple_size<StairBarriers::Angles>::value;
      for(unsigned k=0;k<count;++k){
        if(!sealed(p->second[k],from.first,from.second))source|=1u<<k;
        if(!sealed(q->second[k],lo,hi))target|=1u<<k;
        if(!sealed(p->second[k],low,high) || !sealed(q->second[k],low,high))open|=1u<<k;
      }
      for(unsigned k=0;k<count && !(source&target);++k)
        source|=open & ((source<<1)|(source>>1)|(source<<(count-1))|(source>>(count-1)));
      if(!(source&target))return;
    }
  }
  offer(lo,hi);
}
// An outer approximation of continuous pose paths near a stair section.
// Each vertex represents a CLOSED XY box, a yaw sector modulo pi, and a
// connected interval of feet heights. Uncertain boxes are never sampled away.
// Intersecting boxes may share a state; passing through different, disjoint
// components of one raster cell in two successive steps is not permitted.
struct StairCoupling {
  struct Part {double lo,hi;int x,y,angle,id;double low,high;};
  struct Vertex {
    int cell,x,y;
    double lo,hi,sweep_lo,sweep_hi;
    std::vector<int> links;
  };
  struct Arrival {int id,parent;double lo,hi;};
  double step=0,floor=0;
  std::vector<Vertex> vertices;
  std::vector<std::vector<Part>> cells;
  int width=0;
  static constexpr int divisions=2,angles=8;

  // Split XY only where a probe changes native column. Within each
  // rectangle the five column identities are constant for every yaw
  // (SurfaceGraph probes are map-axis aligned). Intersect all three
  // witnesses before taking the union over rectangles.
  static HeightDomains::value_type supported(const IngressColumns & cache,double x,double y,
    double size,const FloorIngressModel & body,double lo,double hi,double nominal){
    const double d=.55*body.radius,v=cache.v;
    auto cuts=[&](double start){
      // Match potentialFeet's key convention. OccupancyGrid resolution is
      // float32; roundoff at a native boundary is not an extra column.
      auto aligned=[v](double a){
        return std::abs(a/v-std::round(a/v))<1e-5?std::round(a/v)*v:a;
      };
      const double end=aligned(start+size);
      start=aligned(start);
      std::vector<double> edges{start,end};
      for(double offset:{-d,0.,d}){
        int k=int(std::floor((start+offset)/v))+1;
        for(;k*v-offset<end;++k)
          if(k*v-offset>start)edges.push_back(k*v-offset);
      }
      std::sort(edges.begin(),edges.end());
      return edges;
    };
    using Bands=std::vector<HeightInterval>;
    Bands out;
    const auto xs=cuts(x),ys=cuts(y);
    const double reach=(std::floor(body.support_probe/v+1e-8)+.5)*v;
    for(size_t ix=1;ix<xs.size();++ix)for(size_t iy=1;iy<ys.size();++iy){
      if(xs[ix]==xs[ix-1] || ys[iy]==ys[iy-1])continue;
      const double u=(xs[ix]+xs[ix-1])*.5,w=(ys[iy]+ys[iy-1])*.5;
      auto column=[&](double dx,double dy){
        const int i=int(std::floor((u+dx)/v)),j=int(std::floor((w+dy)/v));
        Bands ranges;
        // Allow the existing inferred-floor alternative.
        addReachableHeight(ranges,std::max(lo,nominal-body.step),std::min(hi,nominal+body.step));
        for(int k=int(std::floor((lo-reach)/v))-1;k*v<=hi;++k){
          const int state=cache.state(i,j,k);
          if(state==1)continue;
          addReachableHeight(ranges,std::max(lo,(k+(state==2?.5:0.))*v-1e-9),
            std::min(hi,(k+1)*v+reach+1e-9));
        }
        return ranges;
      };
      const int i=int(std::floor(u/v)),j=int(std::floor(w/v));
      const auto center=potentialFeet(cache.tree,i*v,j*v,v,{lo,hi},body.support_probe,&cache);
      if(center.empty())continue;
      const std::array<Bands,4> sides{column(d,0),column(-d,0),column(0,d),column(0,-d)};
      for(auto c:center)for(int r=1;r<4;++r)for(int t=0;t<r;++t)
        for(auto a:sides[r])for(auto b:sides[t])
          addReachableHeight(out,std::max({c.first,a.first,b.first}),std::min({c.second,a.second,b.second}));
      if(out.size()==1 && out.front().first<=lo && out.front().second>=hi)return out;
    }
    return out;
  }

  // The mask transports XY only. Reconstruct measured heights on the
  // exact paired tree at both endpoints, never from interpolation or a
  // cached height attached to an older raster.
  std::vector<uint8_t> tread;
  bool bindTreads(const IngressColumns & cache,const nav_msgs::msg::OccupancyGrid & hint,
                  std::chrono::steady_clock::time_point deadline){
    struct Top {int k;bool linked;};
    const int n=int(cells.size());
    std::vector<std::vector<Top>> levels(n);
    std::vector<std::pair<int,int>> wave;
    const double v=cache.v,res=hint.info.resolution;
    auto index=[&](double x){
      const double q=x/v;
      return int(std::abs(q-std::round(q))<1e-5?std::round(q):std::floor(q));
    };
    auto columns=[&](int i,int sx,int sy,int div,auto test){
      const double x=hint.info.origin.position.x+(i%width+double(sx)/div)*res;
      const double y=hint.info.origin.position.y+(i/width+double(sy)/div)*res;
      for(int a=index(x);a<-index(-x-res/div);++a)
        for(int b=index(y);b<-index(-y-res/div);++b)
          if(!test(a,b))return false;
      return true;
    };
    auto exposed=[&](int a,int b,int k){
      return cache.state(a,b,k-1)==2 && cache.state(a,b,k)==1;
    };
    for(int i=0;i<n;++i){
      if(hint.data[i]<90)continue;
      if(std::chrono::steady_clock::now()>=deadline)return false;
      auto & list=levels[i];
      columns(i,0,0,1,[&](int a,int b){
        for(int k=index(floor+step)+1;k<cache.z0+cache.nz;++k){
          if(!exposed(a,b,k))continue;
          if(std::none_of(list.begin(),list.end(),[&](Top t){return t.k==k;}))
            list.push_back({k,false});
        }
        return true;
      });
      // Adjacent native columns on one raster tread may differ by one
      // voxel. Require a single connected band of directly exposed returns;
      // never seed disjoint decks or synthesize a height between them.
      if(hint.data[i]==90){
        int low=cache.z0+cache.nz,high=cache.z0;
        for(auto t:list)if(t.k*v<floor+3*step){
          low=std::min(low,t.k);high=std::max(high,t.k);
        }
        if(high-low>1)continue;
        for(auto & t:list)if(t.k>=low && t.k<=high){
          t.linked=true;wave.emplace_back(i,t.k);
        }
      }
    }
    for(size_t h=0;h<wave.size();++h){
      const auto [i,k]=wave[h];
      for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
        const int j=i+dy*width+dx;
        if(j<0 || j>=n || i%width+dx<0 || i%width+dx>=width || (!dx && !dy))continue;
        for(auto & t:levels[j])if(!t.linked && t.k>=k && (t.k-k)*v<=step+1e-9){
          t.linked=true;wave.emplace_back(j,t.k);
        }
      }
    }
    tread.assign(vertices.size(),0);
    for(auto [i,k]:wave){
      if(hint.data[i]!=100)continue;
      for(const auto & p:cells[i]){
        // No whole-column veto. Mixed or unknown subboxes and distinct
        // lower surfaces remain eligible, even under a measured flight.
        if(p.angle<0 || p.low<k*v-.01*v-1e-9 || p.high>k*v+.01*v+1e-9)continue;
        if(columns(i,p.x,p.y,divisions,[&](int a,int b){return exposed(a,b,k);}))
          tread[p.id]=1;
      }
    }
    return std::chrono::steady_clock::now()<deadline;
  }
  bool onTread(int id) const {return !tread.empty() && tread[id];}

  // Only the target boundary of a masked unknown component can request
  // extra boxes. This is a scheduling hint, never a new blocking predicate.
  static std::vector<int> remoteEntrances(const nav_msgs::msg::OccupancyGrid& grid,
    const nav_msgs::msg::OccupancyGrid& hint,const FloorIngress& coarse,
    const std::vector<uint8_t>& local,const StairMotion& motion,
    const ExplorationBoundaryPolygon& boundary,double margin) {
    const int w=grid.info.width,n=grid.data.size();
    const auto& o=grid.info.origin.position;
    const double res=grid.info.resolution;
    std::vector<uint8_t> seen(n);
    std::vector<int> wave,edges;
    auto offer=[&](int i){
      if(seen[i])return;
      seen[i]=1;
      if(!boundary.empty() && !is_inside_exploration_boundary(
        std::make_pair(o.x+(i%w+.5)*res,o.y+(i/w+.5)*res),boundary,margin))return;
      if(grid.data[i]<0)wave.push_back(i);
      else if(!local[i] && coarse.possible[i] && !motion.nearby[i].empty())edges.push_back(i);
    };
    for(int i=0;i<n;++i)if(hint.data[i]>=90 && grid.data[i]<0)offer(i);
    for(size_t k=0;k<wave.size();++k){
      const int i=wave[k];
      for(int y=-1;y<=1;++y)for(int x=-1;x<=1;++x){
        int j=i+y*w+x;
        if(j>=0 && j<n && std::abs(j%w-i%w)<=1)offer(j);
      }
    }
    return edges;
  }

  bool build(const IngressColumns & cache,const StairMotion & motion,
    const HeightDomains & domains,const FloorIngressModel & body,
    const nav_msgs::msg::OccupancyGrid & hint,std::chrono::steady_clock::time_point deadline,
    FloorIngress* coarse=nullptr,const nav_msgs::msg::OccupancyGrid* grid=nullptr,
    const ExplorationBoundaryPolygon& boundary={},double edge_margin=0.){
    width=hint.info.width;step=body.step;floor=hint.info.origin.position.z;
    const int n=int(domains.size()),height=n/width;
    cells.resize(n);
    const double res=hint.info.resolution,sub=res/divisions;
    const double margin=go2_surface_3d_planner::SurfaceSearchConfig{}.clearance_margin;
    const double radius=body.radius+margin-2*std::abs(body.offset)*std::sin(M_PI/(4*angles))-1e-6;
    std::array<std::pair<double,double>,angles> offsets;
    for(int j=0;j<angles;++j)offsets[j]={body.offset*std::cos(j*M_PI/angles),
                                         body.offset*std::sin(j*M_PI/angles)};
    std::vector<uint8_t> local(n);
    const int pad=std::max(1,int(std::ceil((body.radius+std::abs(body.offset))/res)));
    for(int i=0;i<n;++i)if(hint.data[i]>=90)
      for(int y=std::max(0,i/width-pad);y<=std::min(height-1,i/width+pad);++y)
        for(int x=std::max(0,i%width-pad);x<=std::min(width-1,i%width+pad);++x)local[y*width+x]=1;
    using Timer=std::chrono::steady_clock;
    const auto requested=Timer::now();
    if(grid && coarse){
      const auto edges=remoteEntrances(*grid,hint,*coarse,local,motion,boundary,edge_margin);
      for(int i:edges){
        // Include the approach halo. Unknown cells remain optimistic.
        for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
          int j=i+dy*width+dx;
          if(j<0 || j>=n || std::abs(j%width-i%width)>1 || local[j] ||
             grid->data[j]<0 || !coarse->possible[j])continue;
          local[j]=2;
          ++coarse->demand_cells;
        }
      }
      coarse->demand_ms=std::chrono::duration<double,std::milli>(Timer::now()-requested).count();
    }
    auto buildCells=[&](int lane,int lanes,bool demand=false){
      for(int i=lane;i<n;i+=lanes){
        if(((i/lanes)%64)==0 && std::chrono::steady_clock::now()>=deadline)return false;
        if(domains[i].empty() || (local[i]==2)!=demand)continue;
        std::vector<HeightInterval> surfaces;
        auto add=[&](double l,double h,int x,int y,int angle){
          if(l>h)return;
          auto insert=[&](double low,double high){
            if(low>high)return;
            cells[i].push_back({l,h,x,y,angle,-1,low,high});
          };
          if(angle<0)insert(l,h);
          else for(auto a:surfaces)insert(std::max(l,a.first),std::min(h,a.second));
        };
        if(!local[i] || radius<=0){
          for(auto b:domains[i])add(b.first,b.second,0,0,-1);
          continue;
        }
        for(int y=0;y<divisions;++y)for(int x=0;x<divisions;++x){
          const double u=(i%width)*res+x*sub,v=(i/width)*res+y*sub;
          const auto feet=supported(cache,hint.info.origin.position.x+u,hint.info.origin.position.y+v,
            sub,body,domains[i].front().first,domains[i].back().second,hint.info.origin.position.z);
          if(feet.empty())continue;
          // Body sweeps can bridge a low riser while a probe still reaches
          // the floor. Its full probe depth is NOT another landing surface.
          // Keep every unknown column and exposed top, plus the possible
          // registered plane in its quantisation band.
          const double eps=cache.v*.01;
          const double plane=.5*std::max(cache.v*.5,
            go2_surface_3d_planner::SurfaceSearchConfig{}.z_resolution);
          surfaces=potentialFeet(cache.tree,hint.info.origin.position.x+u,hint.info.origin.position.y+v,
            sub,{feet.front().first-eps,feet.back().second+eps},0.,&cache);
          std::vector<HeightInterval> anchors;
          for(auto b:surfaces)addReachableHeight(anchors,b.first-eps,b.second+eps);
          addReachableHeight(anchors,floor-plane,floor+plane);
          surfaces.swap(anchors);
          if(surfaces.empty())continue;
          const size_t begin=cells[i].size();
          size_t stride=0;
          bool uniform=true;
          for(int angle=0;angle<angles;++angle){
            const size_t first=cells[i].size();
            const auto [ox,oy]=offsets[angle];
            std::vector<HeightInterval> blocked;
            for(auto k:motion.nearby[i]){
              const auto & b=motion.boxes[k];
              if(b.hi<feet.front().first || b.lo>feet.back().second)continue;
              for(int sign:{-1,1}){
                // Farthest possible centre in this box. Angular uncertainty
                // has already been subtracted from the blocking radius.
                const double dx=std::max(0.,std::abs(b.x+u+sub*.5+sign*ox)+sub*.5-b.r);
                const double dy=std::max(0.,std::abs(b.y+v+sub*.5+sign*oy)+sub*.5-b.r);
                if(dx*dx+dy*dy<radius*radius){addReachableHeight(blocked,b.lo,b.hi);break;}
              }
            }
            for(auto a:domains[i])for(auto f:feet){
              double l=std::max(a.first,f.first),h=std::min(a.second,f.second);
              for(auto b:blocked){
                if(b.second<=l || b.first>=h)continue;
                add(l,b.first,x,y,angle);l=std::max(l,b.second);
              }
              add(l,h,x,y,angle);
            }
            if(!angle)stride=cells[i].size()-first;
            else if(cells[i].size()-first!=stride)uniform=false;
            else if(uniform)for(size_t j=0;j<stride;++j){
              const auto & a=cells[i][begin+j];
              const auto & b=cells[i][first+j];
              if(a.lo!=b.lo || a.hi!=b.hi || a.low!=b.low || a.high!=b.high){
                uniform=false;break;
              }
            }
          }
          // Identical bands in every sector form a connected yaw ring at
          // each height. Contract only these zero-height-change transitions.
          if(uniform){
            cells[i].resize(begin+stride);
            for(size_t j=begin;j<cells[i].size();++j)cells[i][j].angle=angles;
          }
        }
      }
      return true;
    };
    constexpr auto parallel=std::launch::async|std::launch::deferred;
    if(n>=8192){
      auto a=std::async(parallel,buildCells,1,4);
      auto b=std::async(parallel,buildCells,2,4);
      auto c=std::async(parallel,buildCells,3,4);
      if(!buildCells(0,4) || !a.get() || !b.get() || !c.get())return false;
    }else if(!buildCells(0,1))return false;
    if(coarse && coarse->demand_cells){
      const auto refine=Timer::now();
      if(!buildCells(0,1,true))return false;
      coarse->demand_ms+=std::chrono::duration<double,std::milli>(Timer::now()-refine).count();
    }
    size_t count=0;
    for(auto & parts:cells)count+=parts.size();
    vertices.reserve(count);
    for(int i=0;i<n;++i)for(auto & p:cells[i]){
      p.id=int(vertices.size());
      vertices.push_back({i,p.x,p.y,p.low,p.high,p.lo,p.hi,{}});
    }
    if(!bindTreads(cache,hint,deadline))return false;
    auto connect=[&](int first,int last){
      for(int i=first;i<last;++i){
        if(!(i%128) && std::chrono::steady_clock::now()>=deadline)return false;
        for(int dy=-1;dy<=1 && i/width+dy<height;++dy)for(int dx=-1;dx<=1;++dx){
          if(i%width+dx<0 || i%width+dx>=width || i/width+dy<0)continue;
          const int j=i+dy*width+dx;
          for(const auto & a:cells[i]){
            if(a.angle>=0 && local[j] && ((dx && a.x!=(dx>0)) || (dy && a.y!=(dy>0))))continue;
            for(const auto & b:cells[j]){
              if(a.id==b.id)continue;
              const bool fine=a.angle>=0 && b.angle>=0;
              if(std::max(a.lo,b.lo)>std::min(a.hi,b.hi)+(fine?0.:body.step)+1e-8)continue;
              if(a.low>b.high+step || b.low>a.high+step)continue;
              if(fine){
                int d=a.angle==angles || b.angle==angles ? 0 : std::abs(a.angle-b.angle);
                if(std::min(d,angles-d)>1 || std::abs(a.x-b.x-dx*divisions)>1 ||
                   std::abs(a.y-b.y-dy*divisions)>1)continue;
              }
              vertices[a.id].links.push_back(b.id);
            }
          }
        }
      }
      return true;
    };
    if(n<8192)return connect(0,n);
    auto left=std::async(parallel,connect,0,n/2);
    return connect(n/2,n) && left.get();
  }

  // Turning in one place cannot create an additional step. Only transfer
  // the part reached through this predecessor, even on a second visit.
  bool transfer(const Arrival & src,int id,HeightInterval & out) const {
    const auto & a=vertices[src.id];
    const auto & b=vertices[id];
    const double dz=a.cell==b.cell && a.x==b.x && a.y==b.y ? 0. : step;
    out={std::max(b.lo,src.lo-dz),std::min(b.hi,src.hi+dz)};
    if(out.first>out.second)return false;
    // The continuous swept height must cross the common face inside
    // both support envelopes, on the way between reachable endpoints.
    const double overlap_lo=std::max(a.sweep_lo,b.sweep_lo);
    const double overlap_hi=std::min(a.sweep_hi,b.sweep_hi);
    if(src.hi<overlap_lo)out.first=std::max(out.first,overlap_lo);
    if(src.lo>overlap_hi)out.second=std::min(out.second,overlap_hi);
    return out.first<=out.second;
  }

  template<class Allowed>
  std::vector<uint8_t> flood(int start,bool exterior,Allowed allowed,
    std::vector<Arrival> * history=nullptr,bool bypass=false) const {
    const int n=int(cells.size());
    std::vector<uint8_t> result(n);
    HeightDomains seen(vertices.size());
    std::vector<Arrival> pending;
    auto & queue=history?*history:pending;
    queue.clear();queue.reserve(vertices.size());
    auto offer=[&](int id,int parent,double lo,double hi){
      const auto & v=vertices[id];
      if((!bypass || !onTread(id)) && allowed(v.cell) && addReachableHeight(seen[id],lo,hi)){
        result[v.cell]=1;
        queue.push_back({id,parent,lo,hi});
      }
    };
    if(start>=0){
      for(auto p:cells[start])if(p.low<=floor && floor<=p.high)offer(p.id,-1,floor,floor);
      if(!result[start])for(auto p:cells[start])offer(p.id,-1,p.low,p.high);
    }
    if(exterior)for(int i=0;i<n;++i)
      if(i<width || i>=n-width || i%width==0 || i%width==width-1)
        for(auto p:cells[i])offer(p.id,-1,p.low,p.high);
    for(size_t j=0;j<queue.size();++j){
      const Arrival a=queue[j];
      for(int id:vertices[a.id].links){
        if(!seen[id].empty() && seen[id][0].first<=vertices[id].lo &&
           seen[id][0].second>=vertices[id].hi)continue;
        HeightInterval h;
        if(transfer(a,id,h))offer(id,int(j),h.first,h.second);
      }
    }
    return result;
  }
};
// A task contract constrains stair bypasses only. The raw occupancy grid,
// physical ingress evidence and the graph for ordinary goals stay untouched.
// A margin column may re-enter if it contains observed air or an exposed
// supporting return in at least one feasible body/feet interval.
inline bool measuredMargin(const IngressColumns & cache,double x,double y,double size,
  const std::vector<HeightInterval> & bands,const FloorIngressModel & body){
  const double v=cache.v;
  for(auto [lo,hi]:bands){
    const int lower=int(std::floor((lo-body.support_probe)/v));
    const int upper=int(std::ceil((hi+body.height)/v));
    for(int ix=int(std::floor(x/v));ix<int(std::ceil((x+size)/v));++ix)
      for(int iy=int(std::floor(y/v));iy<int(std::ceil((y+size)/v));++iy)
        for(int iz=lower;iz<upper;++iz){
          int state=cache.state(ix,iy,iz);
          if(state==1 && (iz+1)*v>=lo)return true;
          if(state==2 && (iz+1)*v<=hi+1e-8 && cache.state(ix,iy,iz+1)!=2)return true;
        }
  }
  return false;
}

struct StairEvidence { StairPortals portals;HeightDomains domains;std::vector<uint8_t> measured;StairBarriers barriers;std::shared_ptr<const StairCoupling> coupling; std::vector<uint8_t> bypass{}; };

template<class Allowed>
inline std::vector<uint8_t> floodFeet(const HeightDomains & free,int w,int h,int bins,
  int start,double floor,double step,bool external,Allowed allowed,
  std::chrono::steady_clock::time_point deadline,const StairPortals * portals=nullptr,const StairBarriers * barriers=nullptr)
{
  HeightDomains reached(free.size());
  std::vector<uint8_t> possible(w*h),queued(free.size());
  std::vector<int> queue;
  const auto offer=[&](int state,double low,double high) {
    const int cell=state/bins;
    if(!allowed(cell))return;
    for(const auto & range:free[state]) {
      if(!addReachableHeight(reached[state],std::max(range.first,low),
                             std::min(range.second,high)))continue;
      possible[cell]=1;
      if(!queued[state]){queued[state]=1;queue.push_back(state);}
    }
  };
  const auto seedAll=[&](int cell){
    for(int yaw=0;yaw<bins;++yaw)offer(cell*bins+yaw,-INFINITY,INFINITY);
  };
  if(start>=0) {
    for(int yaw=0;yaw<bins;++yaw)offer(start*bins+yaw,floor,floor);
    // The XY-only API cannot tell which raised support the robot stands on
    // if nominal feet intersect a return. Never prove exclusion from no seed.
    if(!possible[start])seedAll(start);
  }
  if(external) {
    for(int x=0;x<w;++x){seedAll(x);seedAll((h-1)*w+x);}
    for(int y=0;y<h;++y){seedAll(y*w);seedAll(y*w+w-1);}
  }
  const int turn=bins>1?1:0;
  for(size_t j=0;j<queue.size();++j) {
    if(std::chrono::steady_clock::now()>=deadline)return {};
    const int state=queue[j],cell=state/bins,x=cell%w,y=cell/w,yaw=state%bins;
    queued[state]=0;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
      if(x+dx<0 || x+dx>=w || y+dy<0 || y+dy>=h)continue;
      const double delta=(dx || dy)?step+1e-8:0.;
      for(int dt=-turn;dt<=turn;++dt) {
        const int next=(cell+dy*w+dx)*bins+(yaw+dt+bins)%bins;
        if(next==state || free[next].empty())continue;
        for(const auto & z:reached[state]) {
          if(!portals){offer(next,z.first-delta,z.second+delta);continue;}
          for(auto target:free[next]) {
            const double lo=std::max(target.first,z.first-delta),hi=std::min(target.second,z.second+delta);
            if(lo<=hi && portals->open(cell,dx,dy,z,target,delta))
              sweepBands(barriers,cell,next/bins,z,lo,hi,[&](double l,double h){offer(next,l,h);});
          }
        }
      }
    }
  }
  return possible;
}

inline FloorIngress inspectFloorIngressBand(const PairedFloorMap & pair,
  std::pair<double,double> robot, const FloorIngressModel & body,
  IngressHeightBand feet,
  std::chrono::steady_clock::time_point deadline,bool allow_external_start=false,int yaw_bins=1,
  const std::vector<RaisedSupport> & supports={},HeightDomains * retained=nullptr,StairPortals * portals=nullptr,
  StairMotion * motion=nullptr,const IngressColumns * cache=nullptr)
{
  FloorIngress result;
  if(!body.valid() || !pair.floor || !pair.tree)return result;
  const OccupancyGrid2d grid(pair.floor);
  const int width=grid.getSizeX(), height=grid.getSizeY();
  int sx=0,sy=0;
  if(!grid.valid())return result;
  const bool inside_start=grid.worldToMapNoThrow(robot.first,robot.second,sx,sy);
  if(!inside_start && !allow_external_start)return result;
  const auto & info=pair.floor->info;
  const double res=info.resolution,ox=info.origin.position.x,oy=info.origin.position.y;
  const double floor=info.origin.position.z;
  const double radius=std::sqrt(body.radius*body.radius-body.offset*body.offset)-1e-6;
  if(radius<=0 || !std::isfinite(floor) || res<=0)return result;
  const double voxel=pair.tree->getResolution();
  const double extra=motion?go2_surface_3d_planner::SurfaceSearchConfig{}.clearance_margin:0.;
  const double reach=yaw_bins==1 && !motion?radius:body.radius+std::abs(body.offset)+extra;
  // The two symmetric cylinders swap at pi. The quotient graph keeps
  // every continuous heading and both wrap-around edges.
  if(portals)portals->reset(width,height);
  const int sectors=yaw_bins;
  if(yaw_bins>2 && yaw_bins%2==0)yaw_bins/=2;
  const double sector_radius=body.radius-2*std::abs(body.offset)*std::sin(M_PI/(2*sectors))-1e-6;
  std::vector<std::pair<double,double>> offsets;
  for(int yaw=0;yaw<yaw_bins;++yaw) {
    const double heading=2*M_PI*yaw/sectors;
    offsets.emplace_back(body.offset*std::cos(heading),body.offset*std::sin(heading));
  }
  const auto [feet_low, feet_high]=feet;
  const auto expired=[&]{return std::chrono::steady_clock::now()>=deadline;};
  result.possible.resize(size_t(width)*height,0);
  result.blocked.resize(result.possible.size(),0);
  result.elevation_context.resize(result.possible.size(),0);
  const size_t states=result.blocked.size()*yaw_bins;
  std::vector<std::vector<HeightInterval>> blocked_heights(states);

  const octomap::point3d low(ox-reach,oy-reach,feet_low-body.step-body.support_probe-3*voxel);
  const octomap::point3d high(ox+width*res+reach,oy+height*res+reach,feet_high+body.height+extra);
  // Coalesce only vertical intervals of identical XY footprint. Overlapping
  // forbidden feet intervals form exactly the same union for every heading.
  struct Prism {double x,y,r,b,t;bool solid;};
  std::vector<Prism> boxes;
  std::unordered_map<uint64_t,size_t> last;
  const auto append=[&](double x,double y,double z,double half,bool solid){
    const double b=z-half,t=z+half;
    if(solid){
      if(t-body.bottom-1e-8<feet_low || b-body.height-extra+1e-8>feet_high)return;
      const auto k=pair.tree->coordToKey(x,y,z);
      const uint64_t key=(uint64_t(k[0])<<32)|(uint64_t(k[1])<<16)|uint64_t(std::llround(half*2/voxel)-1);
      auto & pos=last[key];
      if(pos){
        auto & p=boxes[pos-1];
        if(b>=p.b && b<=p.t+body.height-body.bottom-2e-8 &&
          b-body.height+1e-8<=feet_high && p.t-body.bottom-1e-8>=feet_low){
          p.t=std::max(p.t,t);return;
        }
      }
      pos=boxes.size()+1;
    }
    boxes.push_back({x,y,half,b,t,solid});
  };
  if(cache && feet_high-feet_low>=4*body.step-1e-9){
    const auto lo=pair.tree->coordToKey(low),hi=pair.tree->coordToKey(high);
    size_t tick=0;
    for(auto list:{&cache->solids,&cache->voids})for(auto l:*list){
      if(!(tick++%1024) && expired())return result;
      const auto key=pair.tree->coordToKey(l.x,l.y,l.z);
      const int m=int(std::llround(l.r*2/voxel));
      int axis=0;
      for(;axis<3;++axis)if(key[axis]-m/2>hi[axis] || key[axis]-m/2+m-1<lo[axis])break;
      if(axis==3)append(l.x,l.y,l.z,l.r,list==&cache->solids);
    }
  }else for(auto it=pair.tree->begin_leafs_bbx(low,high);it!=pair.tree->end_leafs_bbx();++it)
    append(it.getX(),it.getY(),it.getZ(),it.getSize()*.5,pair.tree->isNodeOccupied(*it));
  for(const auto & box:boxes){
    if(expired())return result;
    const auto & [cx,cy,half,lz,rz,occupied]=box;
    const double lx=cx-half,rx=cx+half,ly=cy-half,ry=cy+half;
    const double z_min=std::max(feet_low,lz-body.height+1e-8);
    const double z_max=std::min(feet_high,rz-body.bottom-1e-8);
    const bool void_column=!occupied && lz<=feet_low-body.step-body.support_probe-3*voxel &&
      rz>=feet_high+voxel;
    if((occupied && z_min-extra>z_max) || (!occupied && !void_column))continue;
    if(motion && occupied)motion->boxes.push_back({ox-cx,oy-cy,half,
      lz-body.height-extra+1e-8,rz-body.bottom-1e-8});
    const int min_x=std::max(0,int(std::floor((lx-reach-ox)/res)));
    const int max_x=std::min(width-1,int(std::floor((rx+reach-ox)/res)));
    const int min_y=std::max(0,int(std::floor((ly-reach-oy)/res)));
    const int max_y=std::min(height-1,int(std::floor((ry+reach-oy)/res)));
    for(int y=min_y;y<=max_y;++y)for(int x=min_x;x<=max_x;++x) {
      const auto distance=[&](double shift_x,double shift_y) {
        const double left=ox+x*res+shift_x,bottom=oy+y*res+shift_y;
        return std::make_pair(std::max({lx-left,left+res-rx,0.}),
          std::max({ly-bottom,bottom+res-ry,0.}));
      };
      const auto [dx,dy]=distance(0.,0.);
      const int cell=y*width+x;
      if(void_column && dx==0 && dy==0)result.blocked[cell]=FloorIngress::ObservedDrop;
      if(!occupied)continue;
      if(motion){
        const auto & b=motion->boxes.back();
        const double ax=std::max(0.,std::abs(b.x+(x+.5)*res)+.5*res-half);
        const double ay=std::max(0.,std::abs(b.y+(y+.5)*res)+.5*res-half);
        if(ax*ax+ay*ay<reach*reach)motion->nearby[cell].push_back(motion->boxes.size()-1);
      }
      if(z_min>z_max)continue;
      // A portal needs the nearest vertex or the entire common edge,
      // never the larger swept reach used to collect angular candidates.
      if(portals && lx-(ox+(x+1)*res)<radius && ox+x*res-rx<radius &&
         ly-(oy+(y+1)*res)<radius && oy+y*res-ry<radius) {
        const double px=ox+x*res,py=oy+y*res;
        portals->add(cell,dx,dy,std::max({lx-px,px-rx,0.}),std::max({ly-py,py-ry,0.}),
          radius*radius,lz-body.height+1e-8,rz-body.bottom-1e-8);
      }
      const bool inner=dx*dx+dy*dy<radius*radius;
      for(int yaw=0;yaw<yaw_bins;++yaw) {
        bool collision=inner;
        if(!collision && yaw_bins>1 && sector_radius>0.) {
          const auto [shift_x,shift_y]=offsets[yaw];
          for(double sign:{-1.,1.}) {
            const auto [sector_dx,sector_dy]=distance(sign*shift_x,sign*shift_y);
            // Shrink by the largest cylinder displacement over the sector.
            // Every position and heading represented by this state collides.
            if(sector_dx*sector_dx+sector_dy*sector_dy<sector_radius*sector_radius) {
              collision=true;
              break;
            }
          }
        }
        if(collision)blocked_heights[cell*yaw_bins+yaw].emplace_back(z_min,z_max);
      }
    }
  }
  std::vector<IngressHeightBand> limits(result.blocked.size(),feet);
  {
    // The entire nominal continuum is always optimistic, including the
    // unobserved interior. Add every supported altitude intersecting the
    // full swept body neighbourhood, including the approach one step away.
    for(auto & l:limits)l={floor-2*body.step,floor+2*body.step};
    for(const auto & p:supports) {
      if(p.top>feet_high+1e-8 || p.top<feet_low-1e-8)continue;
      int x,y;
      if(grid.worldToMapNoThrow(p.x,p.y,x,y))result.elevation_context[y*width+x]=1;
      const double pad=p.half+body.radius+std::abs(body.offset)+res;
      const int xmin=std::max(0,int(std::floor((p.x-ox-pad)/res)));
      const int xmax=std::min(width-1,int(std::floor((p.x-ox+pad)/res)));
      const int ymin=std::max(0,int(std::floor((p.y-oy-pad)/res)));
      const int ymax=std::min(height-1,int(std::floor((p.y-oy+pad)/res)));
      for(int y=ymin;y<=ymax;++y)for(int x=xmin;x<=xmax;++x) {
        auto & l=limits[y*width+x];
        l.low=std::min(l.low,p.top);l.high=std::max(l.high,p.top);
      }
    }
  }
  if(portals)portals->indexEdges();
  // Replace collision intervals in place with their clipped complement.
  // Keep an optimistic boundary at first contact (same tolerance as above).
  auto & free=blocked_heights;
  for(size_t cell=0;cell<result.blocked.size();++cell) {
    if(expired())return result;
    const auto support=potentialFeet(*pair.tree,ox+(cell%width)*res,
      oy+(cell/width)*res,res,limits[cell],body.support_probe,cache);
    if(motion){
      auto & s=motion->support[cell];s=support;
      if(limits[cell].low>feet_low)addReachableHeight(s,feet_low,limits[cell].low);
      if(limits[cell].high<feet_high)addReachableHeight(s,limits[cell].high,feet_high);
    }
    // No support in this band is distinct from a measured deep drop.
    if(support.empty() && !result.blocked[cell])
      result.blocked[cell]=FloorIngress::NoPotentialSupport;
    bool open=false;
    for(int yaw=0;yaw<yaw_bins;++yaw) {
      auto & intervals=free[cell*yaw_bins+yaw];
      if(result.blocked[cell]){intervals.clear();continue;}
      std::sort(intervals.begin(),intervals.end());
      double low=limits[cell].low;
      const double high_limit=limits[cell].high;
      std::vector<HeightInterval> gaps;
      for(const auto & [bottom,top]:intervals) {
        if(bottom>high_limit)break;
        if(bottom>low)gaps.emplace_back(low,bottom);
        low=std::max(low,top);
        if(low>=high_limit)break;
      }
      if(low<high_limit)gaps.emplace_back(low,high_limit);
      intervals.clear();
      for(const auto & gap:gaps)for(const auto & band:support)
        addReachableHeight(intervals,std::max(gap.first,band.first),
          std::min(gap.second,band.second));
      open|=!intervals.empty();
    }
    if(!open && !result.blocked[cell])result.blocked[cell]=FloorIngress::ObservedCollision;
  }
  if(inside_start && result.blocked[sy*width+sx])return result;
  auto possible=floodFeet(free,width,height,yaw_bins,inside_start?sy*width+sx:-1,
    floor,body.step,true,[](int){return true;},deadline);
  if(possible.empty())return result;
  result.possible=std::move(possible);
  if(retained)*retained=std::move(free);
  result.bounded_complete=true;
  return result;
}
}  // namespace detail

// Flood the same optimistic graph twice. An unmarked unknown must be reachable
// from the robot, but unreachable from ANY seed after removing stair-only
// supports. Never turn a disconnected cavity or a map edge into a transition.
inline std::vector<uint8_t> stairCut(const FloorIngress & ingress,int width,int height,int start,
  const std::vector<uint8_t> & measured,
  const detail::HeightDomains * domains=nullptr,double floor=0.,double step=0.,
  std::chrono::steady_clock::time_point deadline=std::chrono::steady_clock::time_point::max(),
  const detail::StairPortals * portals=nullptr,const detail::StairBarriers * barriers=nullptr,
  FloorIngress * isolation=nullptr,const std::vector<int8_t> * hint=nullptr,
  const detail::StairCoupling * coupling=nullptr,std::vector<uint8_t> * bypass_trace=nullptr)
{
  const int n=width*height;
  if(width<=0 || height<=0 || start<0 || start>=n || !ingress.complete || !ingress.bounded_complete ||
     ingress.possible.size()!=size_t(n) || ingress.nominal_possible.size()!=size_t(n) ||
     ingress.ordinary_possible.size()!=size_t(n) || measured.size()!=size_t(n))return {};
  // Value 2 is a directly measured entrance section. Values 0/1
  // retain the independent underneath/bypass check for upper projections.
  const bool section=std::find(measured.begin(),measured.end(),2)!=measured.end();
  const auto exclusive=[&](int i){
    return ingress.possible[i] && !ingress.nominal_possible[i] && !ingress.ordinary_possible[i];
  };
  // Synthetic flat grids have a single height. Real map calls retain
  // the same 3D intervals for both sides of the stair cut.
  detail::HeightDomains flat;
  if(!domains){flat.resize(n,{{floor,floor}});domains=&flat;}
  if(domains->size()!=size_t(n))return {};
  const auto eligible=[&](int i){return ingress.possible[i] && ingress.withinStairDomain(i);};
  auto flood=[&](bool cut) {
    return detail::floodFeet(*domains,width,height,1,start,floor,step,cut,[&](int i){
      return eligible(i) && !(cut && (measured[i]==2 || (measured[i] && exclusive(i))));
    },deadline,portals,barriers);
  };
  if(!eligible(start) || exclusive(start) || measured[start]==2)return {};
  const auto policy=n>8192 ? std::launch::async|std::launch::deferred : std::launch::deferred;
  auto uncut=std::async(policy,[&]{return flood(false);});
  auto cut=std::async(policy,[&]{return flood(true);});
  auto room=std::async(policy,[&]{
    if(!isolation || !hint || hint->size()!=size_t(n) || !section)return std::vector<uint8_t>{};
    return detail::floodFeet(*domains,width,height,1,start,floor,step,false,
      [&](int i){return eligible(i) && measured[i]!=2;},deadline,portals,barriers);
  });
  auto from_robot=uncut.get();
  auto bypass=cut.get();
  if(from_robot.empty() || bypass.empty())return {};
  if(coupling){
    auto allowed=[&](int i){return eligible(i) && measured[i]!=2 &&
      !(measured[i] && exclusive(i));};
    auto links=std::async(policy,[&]{return coupling->flood(start,true,allowed,nullptr,true);});
    const auto unbroken=coupling->flood(start,false,[&](int i){return eligible(i);});
    const auto linked=links.get();
    if(!unbroken[start])return {};
    for(int i=0;i<n;++i){
      from_robot[i]&=unbroken[i];
      bypass[i]&=linked[i];
    }
  }
  // Border evidence remains independent. Only suppress its veto on
  // measured stair projections after proving that the full indoor flood
  // (including out-of-mission detours) cannot reach any raster edge.
  std::vector<uint8_t> indoor;
  if(isolation && hint && hint->size()==size_t(n) && section && from_robot[start]){
    indoor=room.get();
    if(indoor.empty())return {};
    for(int i=0;i<n;++i)if(indoor[i] &&
        (i<width || i>=n-width || i%width==0 || i%width==width-1))
      isolation->reachable_border.push_back(i);
    // With a bounded task, only pure-unknown exterior seeds were removed.
    // Never suppress a surviving measured border route by global isolation.
    isolation->border_isolated=ingress.stair_domain.empty() && indoor[start] && isolation->reachable_border.empty();
  }
  for(int i=0;i<n;++i){
    const bool exterior_only=ingress.stair_domain.empty() && isolation && isolation->border_isolated &&
      (*hint)[i]==100 && !indoor[i];
    from_robot[i]=from_robot[i] && (!bypass[i] || exterior_only) && (section || exclusive(i));
  }
  if(bypass_trace)*bypass_trace=std::move(bypass);
  return from_robot;
}

inline FloorIngress inspectFloorIngress(const PairedFloorMap & pair,
  std::pair<double,double> robot, const FloorIngressModel & body,
  std::chrono::steady_clock::time_point deadline,
  const nav_msgs::msg::OccupancyGrid * stair_hint=nullptr,detail::StairEvidence * trace=nullptr,
  detail::StairStage stage=detail::StairStage::Isolation,
  const ExplorationBoundaryPolygon & boundary={},double margin=0.)
{
  if(!body.valid() || !pair.floor || !pair.tree)return {};
  const double floor=pair.floor->info.origin.position.z;
  detail::IngressHeightBand band{floor-2*body.step,floor+2*body.step};
  auto expanded=band;
  std::vector<RaisedSupport> supports;
  detail::IngressColumns cache(pair,body,deadline);
  if(!cache.ready || !detail::collectRaisedSupports(pair,body,expanded,supports,deadline,cache))return {};
  detail::HeightDomains domains;
  detail::StairPortals portals;
  const bool section=stair_hint && std::find(stair_hint->data.begin(),stair_hint->data.end(),90)!=stair_hint->data.end();
  std::unique_ptr<detail::StairMotion> motion;
  if(section && stage!=detail::StairStage::Baseline)
    motion=std::make_unique<detail::StairMotion>(pair.floor->data.size());
  const bool extended=!supports.empty();
  // The three domains read the same frozen columns. Only the expanded
  // domain owns the feature index. Never share mutable flood state.
  const bool masked=stair_hint && floorSchemaDigest(*stair_hint)==floorSchemaDigest(*pair.floor) &&
    stair_hint->data.size()==pair.floor->data.size();
  const OccupancyGrid2d grid(pair.floor);
  std::vector<RaisedSupport> ordinary;
  std::vector<uint8_t> measured;
  if(masked){
    measured.resize(stair_hint->data.size());
    for(const auto & p:supports) {
      int x,y;
      if(p.top<=band.high || !grid.worldToMapNoThrow(p.x,p.y,x,y) ||
         stair_hint->data[y*grid.getSizeX()+x]<90)ordinary.push_back(p);
      else measured[y*grid.getSizeX()+x]=1;
    }
    for(size_t i=0;i<measured.size();++i)if(stair_hint->data[i]==90)measured[i]=2;
  }
  const auto policy=pair.floor->data.size()>8192 ? std::launch::async|std::launch::deferred : std::launch::deferred;
  auto primary=std::async(extended?policy:std::launch::deferred,[&]{
    return detail::inspectFloorIngressBand(pair,robot,body,band,deadline,false,1,{},
      stair_hint && !extended?&domains:nullptr,section && !extended?&portals:nullptr,
      !extended?motion.get():nullptr,&cache);
  });
  std::future<FloorIngress> secondary;
  if(!ordinary.empty() && ordinary.size()!=supports.size())
    secondary=std::async(policy,[&]{
      return detail::inspectFloorIngressBand(pair,robot,body,expanded,deadline,false,1,
        ordinary,nullptr,nullptr,nullptr,&cache);
    });
  auto result=extended?detail::inspectFloorIngressBand(pair,robot,body,expanded,deadline,false,1,supports,stair_hint?&domains:nullptr,section?&portals:nullptr,motion.get(),&cache):FloorIngress{};
  auto nominal=primary.get();
  if(!nominal.bounded_complete)return {};
  if(!extended)result=std::move(nominal);
  if(!result.bounded_complete)return {};
  result.complete=true;
  if(masked) {
    if(!extended)result.ordinary_possible=result.possible;
    else if(ordinary.size()==supports.size())result.ordinary_possible=result.possible;
    else if(ordinary.empty())result.ordinary_possible=nominal.possible;
    else {
      auto lower=secondary.get();
      if(!lower.bounded_complete)return {};
      result.ordinary_possible=std::move(lower.possible);
    }
    int x,y;
    if(!result.ordinary_possible.empty() && grid.worldToMapNoThrow(robot.first,robot.second,x,y)) {
      result.nominal_possible=extended?std::move(nominal.possible):result.possible;
      // A suspended tread is not an entrance cut. Only a connected
      // low measured section may sever a nominal path. Test all other
      // columns against the graph with non-stair raised supports retained.
      result.has_stair_section=std::find(measured.begin(),measured.end(),2)!=measured.end();
      if(result.has_stair_section) {
        for(size_t i=0;i<measured.size();++i) {
          // Remove elevated supports, never an independent lower route.
          if(stair_hint->data[i]==100 && !result.nominal_possible[i] &&
             !result.ordinary_possible[i])measured[i]=1;
        }
      }
      if(motion && !motion->refine(domains,grid.getSizeX(),pair.floor->info.resolution,body,stage,deadline))return {};
      std::shared_ptr<detail::StairCoupling> coupling;
      if(motion && stage>=detail::StairStage::Sweep && result.has_stair_section){
        coupling=std::make_shared<detail::StairCoupling>();
        if(!coupling->build(cache,*motion,domains,body,*stair_hint,deadline,
            &result,pair.floor.get(),boundary,margin))return {};
      }
      const auto * barriers=motion && stage>=detail::StairStage::Sweep?&motion->barriers:nullptr;
      if(result.has_stair_section && stage==detail::StairStage::Isolation && !boundary.empty()){
        if(boundary.size()<3 || !std::isfinite(margin) || margin<0)return {};
        const auto & info=pair.floor->info;
        const double res=info.resolution;
        result.stair_domain.resize(domains.size());
        for(size_t i=0;i<domains.size();++i){
          if(!(i%128) && std::chrono::steady_clock::now()>=deadline)return {};
          const int ix=i%info.width,iy=i/info.width;
          result.stair_domain[i]=is_inside_exploration_boundary(grid.mapToWorld(ix,iy),boundary,margin) ||
            detail::measuredMargin(cache,info.origin.position.x+ix*res,info.origin.position.y+iy*res,
                                   res,domains[i],body);
        }
      }
      std::vector<uint8_t> bypass;
      result.behind_stairs=stairCut(result,grid.getSizeX(),grid.getSizeY(),y*grid.getSizeX()+x,measured,
        &domains,floor,body.step,deadline,section?&portals:nullptr,barriers,
        stage==detail::StairStage::Isolation?&result:nullptr,&stair_hint->data,coupling.get(),trace?&bypass:nullptr);
      if(trace)*trace={std::move(portals),std::move(domains),std::move(measured),barriers?std::move(motion->barriers):detail::StairBarriers{},coupling,std::move(bypass)};
      if(std::chrono::steady_clock::now()>=deadline)return {};
    }
  }
  result.raised=std::move(supports);
  result.low_feet=expanded.low;result.high_feet=expanded.high;
  result.height_context_unverified=extended;
  if(result.nominal_possible.empty())result.nominal_possible=extended?std::move(nominal.possible):result.possible;
  return result;
}

struct FloorIngressRefinementTiming
{
  double grid_ms{0.},orientation_ms{0.};
  unsigned grids{0},orientations{0};
};

// Every position in this rectangle shares the same inscribed body
// core for all headings. A union of observed occupied height intervals
// must cover the entire possible feet interval, including raised supports.
inline bool solidIngressSection(const octomap::OcTree & tree,const FloorIngressModel & m,
  double x,double y,double hx,double hy,double low,double high)
{
  if(!m.valid() || !(low<=high))return false;
  const double core=std::sqrt(m.radius*m.radius-m.offset*m.offset)-1e-6;
  const octomap::point3d lo(x-core,y-core,low+m.bottom);
  const octomap::point3d hi(x+core,y+core,high+m.height);
  std::vector<std::pair<double,double>> ranges;
  for(auto it=tree.begin_leafs_bbx(lo,hi);it!=tree.end_leafs_bbx();++it) {
    if(!tree.isNodeOccupied(*it))continue;
    const double half=.5*it.getSize();
    if(std::hypot(std::max(0.,std::abs(x-it.getX())+hx-half),
                  std::max(0.,std::abs(y-it.getY())+hy-half))>=core)continue;
    ranges.emplace_back(it.getZ()-half-m.height+1e-7,it.getZ()+half-m.bottom-1e-7);
  }
  std::sort(ranges.begin(),ranges.end());
  for(const auto & range:ranges) {
    if(range.first>low)return false;
    if(range.second>=high)return true;
    low=std::max(low,range.second);
  }
  return false;
}

inline bool closedIngressRing(const PairedFloorMap & pair,std::pair<double,double> start,
  const FloorIngressModel & m,const FloorIngress & g,const std::vector<int> & cells,
  std::chrono::steady_clock::time_point deadline)
{
  if(!g.complete || cells.empty() || !pair.tree || !pair.floor)return false;
  const OccupancyGrid2d grid(pair.floor);
  const int w=grid.getSizeX(),h=grid.getSizeY();
  int sx,sy;
  if(!grid.worldToMapNoThrow(start.first,start.second,sx,sy))return false;
  const std::set<int> inside(cells.begin(),cells.end());
  if(inside.count(sy*w+sx))return false;
  const double r=.5*pair.floor->info.resolution;
  for(int cell:cells) {
    if(cell<0 || cell>=w*h || std::chrono::steady_clock::now()>=deadline)return false;
    const int x=cell%w,y=cell/w;
    if(!x || !y || x+1>=w || y+1>=h)return false;
    const auto p=grid.mapToWorld(x,y);
    for(auto [dx,dy]:std::array<std::pair<int,int>,4>{{{1,0},{-1,0},{0,1},{0,-1}}}) {
      const int other=cell+dx+dy*w;
      if(inside.count(other))continue;
      if(pair.floor->data[other]<=0)return false;
      // Include corners; a boundary or an unknown neighbour is never a wall.
      if(!solidIngressSection(*pair.tree,m,p.first+r*dx,p.second+r*dy,
          dy?r:0.,dx?r:0.,g.low_feet,g.high_feet))return false;
    }
  }
  return true;
}

// Refine only a residual that the floor pass left open. Every edge of the
// crop is an optimistic entry, so routes around the crop cannot be excluded.
// Each fine square must be blocked in its entirety at every height and yaw.
inline bool refinedFloorIngressExcludes(const PairedFloorMap & pair,
  std::pair<double,double> robot,const FloorIngressModel & body,const FloorIngress & floor_ingress,
  const std::vector<int> & cells,std::chrono::steady_clock::time_point deadline,
  FloorIngressRefinementTiming * timing=nullptr)
{
  if(!floor_ingress.complete || cells.empty() || !pair.floor || !pair.tree)return false;
  if(std::chrono::steady_clock::now()>=deadline)return false;
  const auto & info=pair.floor->info;
  const int width=info.width,height=info.height;
  int min_x=width,min_y=height,max_x=-1,max_y=-1;
  for(int cell:cells) {
    if(cell<0 || size_t(cell)>=pair.floor->data.size())return false;
    min_x=std::min(min_x,cell%width);max_x=std::max(max_x,cell%width);
    min_y=std::min(min_y,cell/width);max_y=std::max(max_y,cell/width);
  }
  if(closedIngressRing(pair,robot,body,floor_ingress,cells,deadline))return true;
  const int padding=std::ceil((2*(body.radius+std::abs(body.offset))+
    pair.tree->getResolution())/info.resolution);
  min_x=std::max(0,min_x-padding);min_y=std::max(0,min_y-padding);
  max_x=std::min(width-1,max_x+padding);max_y=std::min(height-1,max_y+padding);
  int factor=2;
  int fine_width=factor*(max_x-min_x+1),fine_height=factor*(max_y-min_y+1);
  if(size_t(fine_width)*fine_height>32768u)return false;
  auto crop=std::make_shared<nav_msgs::msg::OccupancyGrid>();
  crop->info=info;
  crop->info.width=fine_width;crop->info.height=fine_height;
  crop->info.resolution=info.resolution/factor;
  crop->info.origin.position.x+=min_x*double(info.resolution);
  crop->info.origin.position.y+=min_y*double(info.resolution);
  // inspectFloorIngressBand uses 2D coordinates only; obstacle evidence is
  // entirely from the immutable paired OctoMap.
  crop->data.assign(size_t(fine_width)*fine_height,-1);
  PairedFloorMap local=pair;
  local.floor=crop;
  const detail::IngressHeightBand band{floor_ingress.low_feet,floor_ingress.high_feet};
  const auto excludes=[&](int yaw_bins,std::chrono::steady_clock::time_point budget) {
    const auto refined=detail::inspectFloorIngressBand(local,robot,body,band,budget,true,yaw_bins,floor_ingress.raised);
    if(!refined.bounded_complete)return false;
    for(int cell:cells) {
      const int x=factor*(cell%width-min_x),y=factor*(cell/width-min_y);
      for(int dy=0;dy<factor;++dy)for(int dx=0;dx<factor;++dx)
        if(refined.possible[(y+dy)*fine_width+x+dx])return false;
    }
    return true;
  };
  const auto grid_started=std::chrono::steady_clock::now();
  const bool grid_proof=excludes(1,deadline);
  if(timing) {
    ++timing->grids;
    timing->grid_ms+=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-grid_started).count();
  }
  if(grid_proof)return true;
  if(size_t(fine_width)*fine_height>8192u)return false;
  // Refine the inscribed disk once more before paying for yaw sectors.
  // All four-by-four subcells must be excluded, including crop edges.
  factor=4;
  fine_width*=2;fine_height*=2;
  crop->info.width=fine_width;crop->info.height=fine_height;
  crop->info.resolution=info.resolution/factor;
  crop->data.assign(size_t(fine_width)*fine_height,-1);
  if(excludes(1,deadline))return true;
  factor=2;
  fine_width/=2;fine_height/=2;
  crop->info.width=fine_width;crop->info.height=fine_height;
  crop->info.resolution=info.resolution/factor;
  crop->data.assign(size_t(fine_width)*fine_height,-1);
  const auto orientation_budget=std::min(deadline,
    std::chrono::steady_clock::now()+std::chrono::milliseconds(500));
  // Finite bins partition continuous headings. Collision proof covers the
  // entire extent of each blocked bin; sampling a stance cannot close it.
  const auto orientation_started=std::chrono::steady_clock::now();
  const bool orientation_proof=excludes(16,orientation_budget);
  if(timing) {
    ++timing->orientations;
    timing->orientation_ms+=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-orientation_started).count();
  }
  return orientation_proof;
}
}  // namespace frontier_exploration_ros2
