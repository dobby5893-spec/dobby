#pragma once

#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include "frontier_exploration_ros2/floor_ingress.hpp"
#include "frontier_exploration_ros2/msg/floor_map_snapshot.hpp"

namespace frontier_exploration_ros2
{
struct FloorTerminationRecord
{
  std::shared_ptr<const PairedFloorMap> source;
  FloorIngressModel model;
  std::pair<double,double> start;
  std::vector<int> cells;
};

inline bool terminationTaskId(const std::string & task)
{
  return !task.empty() && task.size()<=80 &&
    task.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-")==std::string::npos;
}

inline std::string terminationFilePrefix(const std::string & task,uint64_t schema)
{
  return "go2-ingress-"+task+"_"+std::to_string(schema)+"_";
}

inline bool terminationRecordValid(const FloorTerminationRecord & record,const std::string & task,
  uint64_t schema,const FloorIngressModel & model)
{
  const auto & pair=record.source;
  if(!pair || !pair->floor || !pair->tree || pair->version.scope.task!=task ||
     pair->version.scope.session.empty() || !pair->version.scope.session_generation ||
     !pair->version.floor_map_generation || !pair->version.octomap_generation ||
     !terminationTaskId(task) || floorSchemaDigest(*pair->floor)!=schema ||
     !model.valid() || model.values()!=record.model.values() ||
     !std::isfinite(record.start.first) || !std::isfinite(record.start.second) ||
     record.cells.empty() || record.cells.size()>180000 ||
     !std::is_sorted(record.cells.begin(),record.cells.end()) ||
     std::adjacent_find(record.cells.begin(),record.cells.end())!=record.cells.end())return false;
  return std::all_of(record.cells.begin(),record.cells.end(),[&](int cell){
    return cell>=0 && size_t(cell)<pair->floor->data.size() && pair->floor->data[cell]<0;
  });
}

inline bool replayFloorTermination(const FloorTerminationRecord & record,
  std::chrono::steady_clock::time_point deadline)
{
  const auto & source=*record.source;
  const auto ingress=inspectFloorIngress(source,record.start,record.model,deadline);
  return ingress.excludes(record.cells) ||
    refinedFloorIngressExcludes(source,record.start,record.model,ingress,record.cells,deadline);
}

inline constexpr size_t termination_snapshot_limit=64*1024*1024;

inline bool writeFloorTermination(const std::filesystem::path & root,const FloorTerminationRecord & record)
{
  const auto & pair=*record.source;
  const auto & scope=pair.version.scope;
  const auto schema=floorSchemaDigest(*pair.floor);
  if(root.empty() || !terminationRecordValid(record,scope.task,schema,record.model))return false;
  msg::FloorMapSnapshot snapshot;
  snapshot.floor_map=*pair.floor;
  if(!octomap_msgs::fullMapToMsg(*pair.tree,snapshot.octomap))return false;
  snapshot.octomap.header.frame_id=pair.floor->header.frame_id;
  snapshot.octomap.header.stamp=pair.floor->header.stamp;
  if(octomapDigest(snapshot.octomap)!=pair.version.source_digest)return false;
  snapshot.task_id=scope.task;
  snapshot.floor_session_id=scope.session;
  snapshot.session_generation=scope.session_generation;
  snapshot.map_producer=scope.producer;
  snapshot.floor_map_generation=pair.version.floor_map_generation;
  snapshot.octomap_generation=snapshot.source_octomap_generation=pair.version.octomap_generation;
  rclcpp::SerializedMessage bytes;
  rclcpp::Serialization<msg::FloorMapSnapshot>().serialize_message(&snapshot,&bytes);
  const auto & data=bytes.get_rcl_serialized_message();
  if(!data.buffer_length || data.buffer_length>termination_snapshot_limit)return false;
  uint64_t identity=pair.version.source_digest;
  for(int cell:record.cells)mapHashMix(identity,cell);
  const auto path=root/(terminationFilePrefix(scope.task,schema)+std::to_string(identity)+".cdr");
  auto temporary=path;
  temporary+=".tmp";
  std::filesystem::create_directories(root);
  if(std::filesystem::exists(path))return false;
  std::ofstream out(temporary,std::ios::binary|std::ios::trunc);
  const auto & m=record.model;
  out<<std::setprecision(std::numeric_limits<double>::max_digits10)
     <<"GO2_FLOOR_INGRESS_1 "<<schema<<' '<<pair.version.source_digest<<' '<<pair.version.floor_digest<<' '
     <<record.start.first<<' '<<record.start.second<<' '<<m.radius<<' '<<m.offset<<' '<<m.bottom<<' '
     <<m.height<<' '<<m.step<<' '<<m.support_probe<<' '<<record.cells.size()<<' '<<data.buffer_length<<'\n';
  for(int cell:record.cells)out<<cell<<' ';
  out<<'\n';
  out.write(reinterpret_cast<const char *>(data.buffer),data.buffer_length);
  out.close();
  if(!out){std::filesystem::remove(temporary);return false;}
  std::filesystem::rename(temporary,path);
  return true;
}

inline std::optional<FloorTerminationRecord> readFloorTermination(const std::filesystem::path & path,
  const std::string & task,uint64_t schema,const FloorIngressModel & model)
{
  try {
    std::ifstream input(path,std::ios::binary);
    std::string format;
    size_t count=0,length=0;
    uint64_t stored_schema=0,source_digest=0,floor_digest=0;
    FloorTerminationRecord record;
    auto & m=record.model;
    input>>std::setw(24)>>format>>stored_schema>>source_digest>>floor_digest
         >>record.start.first>>record.start.second>>m.radius>>m.offset>>m.bottom>>m.height>>m.step
         >>m.support_probe>>count>>length;
    if(!input || format!="GO2_FLOOR_INGRESS_1" || stored_schema!=schema || !count ||
       count>180000 || !length || length>termination_snapshot_limit ||
       m.values()!=model.values())return {};
    record.cells.resize(count);
    for(auto & cell:record.cells)input>>cell;
    if(input.get()!=' ' || input.get()!='\n')return {};
    rclcpp::SerializedMessage bytes(length);
    auto & data=bytes.get_rcl_serialized_message();
    input.read(reinterpret_cast<char *>(data.buffer),length);
    if(!input || input.peek()!=std::char_traits<char>::eof())return {};
    data.buffer_length=length;
    msg::FloorMapSnapshot snapshot;
    rclcpp::Serialization<msg::FloorMapSnapshot>().deserialize_message(&bytes,&snapshot);
    record.source=decodeFloorSnapshot(snapshot);
    if(!terminationRecordValid(record,task,schema,model) ||
       record.source->version.source_digest!=source_digest || record.source->version.floor_digest!=floor_digest)return {};
    return record;
  }catch(const std::exception &){return {};}
}

inline std::vector<std::filesystem::path> floorTerminationFiles(
  const std::vector<std::filesystem::path> & roots,const std::string & task,uint64_t schema)
{
  std::map<std::string,std::filesystem::path> files;
  const auto prefix=terminationFilePrefix(task,schema);
  for(const auto & root:roots) {
    if(root.empty() || !std::filesystem::is_directory(root))continue;
    for(const auto & entry:std::filesystem::directory_iterator(root)) {
      const auto name=entry.path().filename().string();
      if(entry.is_regular_file() && !entry.is_symlink() && name.rfind(prefix,0)==0 &&
         entry.path().extension()==".cdr")files.try_emplace(name,entry.path());
    }
  }
  std::vector<std::filesystem::path> result;
  for(const auto & entry:files)result.push_back(entry.second);
  return result;
}

struct ProvisionalIngress
{
  std::vector<int> cells, entrances;
  std::set<int> observed, tried;
  uint64_t source_digest{0}, source_generation{0};
  unsigned attempts{0};
  bool blocked{false};

  bool covered() const
  {
    return !entrances.empty() && std::includes(observed.begin(),observed.end(),
      entrances.begin(),entrances.end());
  }
  void recordScan(const std::vector<int> & cells_seen)
  {
    for(int cell:cells_seen)if(std::binary_search(entrances.begin(),entrances.end(),cell))
      observed.insert(cell);
  }
};

inline std::vector<int> ingressReviewEntrances(const OccupancyGrid2d & grid,
  const std::vector<int> & cells)
{
  std::set<int> entrances;
  const int w=grid.getSizeX(),h=grid.getSizeY();
  for(int cell:cells) {
    const int x=cell%w,y=cell/w;
    for(const auto & [dx,dy]:std::array<std::pair<int,int>,4>{{{1,0},{-1,0},{0,1},{0,-1}}}) {
      const int nx=x+dx,ny=y+dy;
      if(nx<0 || nx>=w || ny<0 || ny>=h)continue;
      const int next=ny*w+nx;
      if(!std::binary_search(cells.begin(),cells.end(),next))entrances.insert(next);
    }
  }
  return {entrances.begin(),entrances.end()};
}

class FloorTerminationMask
{
public:
  void reset(const std::string & task,uint64_t schema,size_t size)
  {
    if(task_==task && schema_==schema && cells_.size()==size)return;
    task_=task;
    schema_=schema;
    cells_.assign(size,0);
    pending_.clear();
    reviews_.clear();
    review_cells_.assign(size,0);
    next_review_=1;
  }
  bool matches(const std::string & task,uint64_t schema,size_t count) const
  {return task_==task && schema_==schema && cells_.size()==count;}
  bool contains(int cell) const
  {return cell>=0 && size_t(cell)<cells_.size() && cells_[cell];}
  const std::vector<uint8_t> & cells() const {return cells_;}
  int reviewOf(int cell) const
  {return cell>=0 && size_t(cell)<review_cells_.size()?review_cells_[cell]:0;}
  bool excluded(int cell) const {return contains(cell) || reviewOf(cell)>0;}
  std::map<int,ProvisionalIngress> & reviews() {return reviews_;}
  const std::map<int,ProvisionalIngress> & reviews() const {return reviews_;}
  int provision(ProvisionalIngress review)
  {
    if(review.cells.empty() || review.entrances.empty() ||
       std::any_of(review.cells.begin(),review.cells.end(),[&](int c){
         return c<0 || size_t(c)>=cells_.size() || excluded(c);
       }))return 0;
    const int id=next_review_++;
    for(int cell:review.cells)review_cells_[cell]=id;
    reviews_.emplace(id,std::move(review));
    return id;
  }
  void release(int id)
  {
    auto found=reviews_.find(id);
    if(found==reviews_.end())return;
    for(int cell:found->second.cells)review_cells_[cell]=0;
    reviews_.erase(found);
  }
  void accept(const std::vector<int> & cells)
  {
    for(int cell:cells)if(cell>=0 && size_t(cell)<cells_.size())cells_[cell]=1;
  }
  bool observe(uint64_t id,uint64_t generation,double stamp)
  {
    auto & samples=pending_[id];
    if(samples.count && (stamp<samples.last || stamp-samples.last>5.))samples={};
    if(!samples.count)samples.first=stamp;
    if(!samples.count || generation!=samples.generation) {
      samples.generation=generation;
      samples.last=stamp;
      ++samples.count;
    }
    return samples.count>=3 && samples.last-samples.first>=10.;
  }
  void retainObservations(const std::set<uint64_t> & current)
  {
    for(auto it=pending_.begin();it!=pending_.end();) {
      if(!current.count(it->first))it=pending_.erase(it);else ++it;
    }
  }
private:
  struct Samples {uint64_t generation{0};double first{0.},last{0.};unsigned count{0};};
  std::string task_;
  uint64_t schema_{0};
  std::vector<uint8_t> cells_;
  std::map<uint64_t,Samples> pending_;
  std::map<int,ProvisionalIngress> reviews_;
  std::vector<int> review_cells_;
  int next_review_{1};
};
// Manager validates original geometry independently, off its handoff deadline.
// Only exact cells from successfully replayed, task-scoped records are cached.
class FloorTerminationVerifier
{
public:
  void poll(const PairedFloorMap & pair,const FloorIngressModel & model,
    const std::vector<std::filesystem::path> & roots)
  {
    const auto task=pair.version.scope.task;
    const uint64_t schema=floorSchemaDigest(*pair.floor);
    if(!verified_.matches(task,schema,pair.floor->data.size()) || model.values()!=model_.values()) {
      verified_=FloorTerminationMask{};
      verified_.reset(task,schema,pair.floor->data.size());
      model_=model;
      checked_.clear();
      ++epoch_;
      next_scan_={};
    }
    using Clock=std::chrono::steady_clock;
    if(job_.valid()) {
      if(job_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
      if(auto cells=job_.get();job_epoch_==epoch_ && cells)verified_.accept(*cells);
    }
    if(Clock::now()<next_scan_ || !terminationTaskId(task))return;
    next_scan_=Clock::now()+std::chrono::milliseconds(250);
    try {
      for(const auto & path:floorTerminationFiles(roots,task,schema)) {
        if(!checked_.insert(path).second)continue;
        job_epoch_=epoch_;
        job_=std::async(std::launch::async,[path,task,schema,model]() -> std::optional<std::vector<int>> {
          auto record=readFloorTermination(path,task,schema,model);
          if(record && replayFloorTermination(*record,Clock::now()+std::chrono::seconds(5)))
            return std::move(record->cells);
          return {};
        });
        break;
      }
    }catch(const std::exception &){}
  }
  bool contains(int cell) const {return verified_.contains(cell);}
private:
  FloorTerminationMask verified_;
  FloorIngressModel model_;
  std::set<std::filesystem::path> checked_;
  std::future<std::optional<std::vector<int>>> job_;
  std::chrono::steady_clock::time_point next_scan_{};
  uint64_t epoch_{0},job_epoch_{0};
};

}  // namespace frontier_exploration_ros2
