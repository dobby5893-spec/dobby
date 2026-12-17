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
#include "frontier_exploration_ros2/floor_space_evidence.hpp"
#include "frontier_exploration_ros2/msg/floor_map_snapshot.hpp"

namespace frontier_exploration_ros2
{
struct FloorTerminationRecord
{
  std::shared_ptr<const PairedFloorMap> source;
  FloorIngressModel model;
  std::pair<double,double> start;
  std::vector<int> cells;
  std::vector<int> entrances{};
  uint64_t provisional_digest{0};
  int64_t review_stamp{0};
  std::string initial_witness{};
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
     pair->version.scope.session.empty() || pair->version.scope.producer.empty() ||
     !pair->version.scope.session_generation ||
     !pair->version.floor_map_generation || !pair->version.octomap_generation ||
     !terminationTaskId(task) || floorSchemaDigest(*pair->floor)!=schema ||
     !model.valid() || model.values()!=record.model.values() ||
     !std::isfinite(record.start.first) || !std::isfinite(record.start.second) ||
     record.cells.empty() || record.cells.size()>180000 ||
     !std::is_sorted(record.cells.begin(),record.cells.end()) ||
     std::adjacent_find(record.cells.begin(),record.cells.end())!=record.cells.end() ||
     record.entrances.empty() || record.entrances.size()>180000 ||
     !std::is_sorted(record.entrances.begin(),record.entrances.end()) ||
     std::adjacent_find(record.entrances.begin(),record.entrances.end())!=record.entrances.end() ||
     !record.provisional_digest || record.review_stamp<0 || (record.review_stamp && pair->source_stamp_ns<=0) ||
     !std::all_of(record.entrances.begin(),record.entrances.end(),[&](int cell){
       return cell>=0 && size_t(cell)<pair->floor->data.size();
     }))return false;
  return std::all_of(record.cells.begin(),record.cells.end(),[&](int cell){
    return cell>=0 && size_t(cell)<pair->floor->data.size() && pair->floor->data[cell]<0;
  });
}

inline uint64_t terminationBytesDigest(const void * data,size_t size)
{
  const auto * bytes=static_cast<const uint8_t *>(data);
  auto hash=mapHashSeed();
  for(size_t i=0;i<size;++i)mapHashMix(hash,bytes[i]);
  return hash;
}

inline bool writeIngressFile(const std::filesystem::path & path,std::string_view bytes)
{
  auto temporary=path;
  temporary+=".tmp";
  std::filesystem::create_directories(path.parent_path());
  std::ofstream out(temporary,std::ios::binary|std::ios::trunc);
  out.write(bytes.data(),bytes.size());
  out.close();
  if(!out){std::filesystem::remove(temporary);return false;}
  std::filesystem::rename(temporary,path);
  return true;
}

inline constexpr size_t termination_snapshot_limit=64*1024*1024;

inline std::string terminationRecordName(const FloorTerminationRecord & record)
{
  auto identity=record.source->version.source_digest;
  for(int cell:record.cells)mapHashMix(identity,cell);
  mapHashMix(identity,record.review_stamp);
  return terminationFilePrefix(record.source->version.scope.task,
    floorSchemaDigest(*record.source->floor))+
    (record.review_stamp?"final_":"provisional_")+std::to_string(identity)+".cdr";
}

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
  snapshot.octomap.header.stamp.sec=pair.source_stamp_ns/1000000000LL;
  snapshot.octomap.header.stamp.nanosec=pair.source_stamp_ns%1000000000LL;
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
  const auto path=root/terminationRecordName(record);
  if(std::filesystem::exists(path))return false;
  std::ostringstream out;
  const auto & m=record.model;
  out<<std::setprecision(std::numeric_limits<double>::max_digits10)
     <<"GO2_FLOOR_INGRESS_2 "<<schema<<' '<<pair.version.source_digest<<' '<<pair.version.floor_digest<<' '
     <<record.start.first<<' '<<record.start.second<<' '<<m.radius<<' '<<m.offset<<' '<<m.bottom<<' '
     <<m.height<<' '<<m.step<<' '<<m.support_probe<<' '<<record.cells.size()<<' '<<record.entrances.size()<<' '
     <<record.provisional_digest<<' '<<record.review_stamp<<' '<<(record.initial_witness.empty()?"-":record.initial_witness)
     <<' '<<data.buffer_length<<'\n';
  for(int cell:record.cells)out<<cell<<' ';
  for(int cell:record.entrances)out<<cell<<' ';
  out<<'\n';
  out.write(reinterpret_cast<const char *>(data.buffer),data.buffer_length);
  const auto body=out.str();
  return writeIngressFile(path,std::to_string(terminationBytesDigest(body.data(),body.size()))+"\n"+body);
}

inline std::optional<FloorTerminationRecord> readFloorTermination(const std::filesystem::path & path,
  const std::string & task,uint64_t schema,const FloorIngressModel & model,bool provisional=false)
{
  try {
    if(std::filesystem::file_size(path)>termination_snapshot_limit+4*1024*1024)return {};
    std::ifstream file(path,std::ios::binary);
    uint64_t checksum=0;
    file>>checksum;
    if(file.get()!='\n')return {};
    const std::string body((std::istreambuf_iterator<char>(file)),{});
    if(checksum!=terminationBytesDigest(body.data(),body.size()))return {};
    std::istringstream input(body);
    std::string format;
    size_t count=0,entrances=0,length=0;
    uint64_t stored_schema=0,source_digest=0,floor_digest=0;
    FloorTerminationRecord record;
    auto & m=record.model;
    input>>std::setw(24)>>format>>stored_schema>>source_digest>>floor_digest
         >>record.start.first>>record.start.second>>m.radius>>m.offset>>m.bottom>>m.height>>m.step
         >>m.support_probe>>count>>entrances>>record.provisional_digest>>record.review_stamp
         >>record.initial_witness>>length;
    if(!input || format!="GO2_FLOOR_INGRESS_2" || stored_schema!=schema || !count ||
       count>180000 || !entrances || entrances>180000 || !length ||
       length>termination_snapshot_limit || m.values()!=model.values())return {};
    if(record.initial_witness=="-")record.initial_witness.clear();
    if(provisional ? (record.review_stamp || !record.initial_witness.empty() ||
                      record.provisional_digest!=source_digest) :
                     (!record.review_stamp || record.initial_witness.empty()))return {};
    record.cells.resize(count);
    record.entrances.resize(entrances);
    for(auto & cell:record.cells)input>>cell;
    for(auto & cell:record.entrances)input>>cell;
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
       record.source->version.source_digest!=source_digest || record.source->version.floor_digest!=floor_digest ||
       terminationRecordName(record)!=path.filename().string())return {};
    return record;
  }catch(const std::exception &){return {};}
}

inline bool finalIngressSourceValid(const FloorTerminationRecord & record,
  const std::vector<std::filesystem::path> & roots,const std::string & task,uint64_t schema,
  const FloorIngressModel & model)
{
  const auto & name=record.initial_witness;
  if(name.rfind(terminationFilePrefix(task,schema)+"provisional_",0)!=0 ||
     std::filesystem::path(name).filename()!=name)return false;
  for(const auto & root:roots) {
    if(root.empty())continue;
    const auto original=readFloorTermination(root/name,task,schema,model,true);
    if(original && original->source->version.source_digest==record.provisional_digest &&
       original->entrances==record.entrances &&
       std::includes(original->cells.begin(),original->cells.end(),record.cells.begin(),record.cells.end()))
      return true;
  }
  return false;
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
         name!=prefix+"reviews.cdr" && name.rfind(prefix+"provisional_",0)!=0 &&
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
  int64_t last_scan{0};
  std::string witness;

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

inline bool reviewSlot(bool pending,bool ordinary_ready,bool yield)
{
  return pending && !(ordinary_ready && yield);
}

// Scheduling fingerprints only. Do not use them as observation or closure proof.
struct ReviewInputs {
  uint64_t identity{}, columns{};
};
inline ReviewInputs reviewInputs(const PairedFloorMap & pair,const ProvisionalIngress & review,
  const FloorIngressModel & model)
{
  auto h=floorSchemaDigest(*pair.floor);
  const auto & info=pair.floor->info;
  const double z=info.origin.position.z,r=info.resolution,v=pair.tree->getResolution();
  mapHashMix(h,review.source_digest);mapHashDouble(h,v);
  std::apply([&](auto... value){(mapHashDouble(h,value),...);},model.values());
  const auto mix=[&](const auto & cells) {
    mapHashMix(h,cells.size());
    for(int i:cells){mapHashMix(h,i);mapHashMix(h,uint8_t(pair.floor->data.at(i)));}
  };
  mix(review.cells);mix(review.entrances);mix(review.observed);
  const auto identity=h;
  // Hash native voxel states over precisely the core and entrance columns.
  // A split/prune or log odds update with identical states is immaterial.
  const auto columns=[&](const auto & cells) {
    for(int i:cells) {
      const auto x=info.origin.position.x+(i%info.width)*r;
      const auto y=info.origin.position.y+(i/info.width)*r;
      for(int a=int(std::floor(x/v+1e-5));a<std::ceil((x+r)/v-1e-5);++a)
        for(int b=int(std::floor(y/v+1e-5));b<std::ceil((y+r)/v-1e-5);++b)
          for(int k=int(std::floor((z-2*model.step-model.support_probe)/v));
              k<std::ceil((z+2*model.step+model.height)/v);++k) {
            const auto * n=pair.tree->search((a+.5)*v,(b+.5)*v,(k+.5)*v);
            mapHashMix(h,!n?0:pair.tree->isNodeOccupied(n)?2:1);
          }
    }
  };
  columns(review.cells);columns(review.entrances);
  return {identity,h};
}

inline uint64_t reviewGeometry(const PairedFloorMap & pair,const ProvisionalIngress & r,
                               const FloorIngressModel & model)
{
  OccupancyGrid2d grid(pair.floor);
  const double pad=model.radius+std::abs(model.offset)+pair.floor->info.resolution;
  MapDependency box{0,INFINITY,INFINITY,-INFINITY,-INFINITY,0,0};
  auto h=floorSchemaDigest(*pair.floor);
  for(int i:r.entrances) {
    const auto [x,y]=grid.mapToWorld(i%grid.getSizeX(),i/grid.getSizeX());
    box.min_x=std::min(x-pad,box.min_x);box.min_y=std::min(y-pad,box.min_y);
    box.max_x=std::max(x+pad,box.max_x);box.max_y=std::max(y+pad,box.max_y);
    mapHashMix(h,pair.floor->data[i]);
  }
  const double z=pair.floor->info.origin.position.z;
  if(!r.entrances.empty())mapHashMix(h,observedVolumeDigest(*pair.tree,box,
    z-2*model.step-model.support_probe,z+2*model.step+model.height));
  return h;
}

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
    finalized_.clear();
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
  bool rememberFinal(const std::string & name) {return finalized_.insert(name).second;}
  const std::set<std::string> & finalized() const {return finalized_;}
  bool saveReviews(const std::filesystem::path & root,const FloorIngressModel & model) const
  {
    if(root.empty() || !terminationTaskId(task_))return false;
    const auto prefix=terminationFilePrefix(task_,schema_);
    std::ostringstream out;
    auto vector=[&](const auto & values) {
      out<<values.size();
      for(auto value:values)out<<' '<<value;
      out<<'\n';
    };
    out<<std::setprecision(std::numeric_limits<double>::max_digits10)
       <<"GO2_INGRESS_REVIEWS_1 "<<task_<<' '<<schema_<<' '<<cells_.size()<<' '
       <<model.radius<<' '<<model.offset<<' '<<model.bottom<<' '<<model.height<<' '
       <<model.step<<' '<<model.support_probe<<' '<<reviews_.size()<<' '<<finalized_.size()<<'\n';
    for(const auto & entry:reviews_) {
      const auto & review=entry.second;
      out<<review.source_digest<<' '<<review.source_generation<<' '<<review.attempts<<' '
         <<review.blocked<<' '<<review.last_scan<<' '<<review.witness<<'\n';
      vector(review.cells);vector(review.entrances);vector(review.observed);vector(review.tried);
    }
    for(const auto & name:finalized_)out<<name<<'\n';
    const auto body=out.str();
    return writeIngressFile(root/(prefix+"reviews.cdr"),
      std::to_string(terminationBytesDigest(body.data(),body.size()))+"\n"+body);
  }

  bool loadReviews(const std::filesystem::path & path,const FloorIngressModel & model)
  {
    if(std::filesystem::file_size(path)>16*1024*1024)return false;
    std::ifstream file(path,std::ios::binary);
    uint64_t checksum=0;
    file>>checksum;
    if(file.get()!='\n')return false;
    const std::string body((std::istreambuf_iterator<char>(file)),{});
    if(checksum!=terminationBytesDigest(body.data(),body.size()))return false;
    std::istringstream in(body);
    std::string format,task;
    uint64_t schema=0,size=0,count=0,claims=0;
    FloorIngressModel stored;
    in>>format>>task>>schema>>size>>stored.radius>>stored.offset>>stored.bottom>>
      stored.height>>stored.step>>stored.support_probe>>count>>claims;
    if(!in || format!="GO2_INGRESS_REVIEWS_1" || !matches(task,schema,size) || count>10000 || claims>10000 ||
       model.values()!=stored.values())return false;
    auto vector=[&](std::vector<int> & values) {
      size_t n=0;
      if(!(in>>n) || n>size)return false;
      values.resize(n);
      for(int & cell:values)if(!(in>>cell) || cell<0 || uint64_t(cell)>=size)return false;
      return std::is_sorted(values.begin(),values.end()) &&
        std::adjacent_find(values.begin(),values.end())==values.end();
    };
    for(size_t i=0;i<count;++i) {
      ProvisionalIngress review;
      std::vector<int> observed,tried;
      in>>review.source_digest>>review.source_generation>>review.attempts>>review.blocked>>review.last_scan>>review.witness;
      if(!in || review.attempts>3 || !review.source_digest || !review.source_generation ||
         review.last_scan<0 || review.witness.rfind(terminationFilePrefix(task_,schema_)+"provisional_",0)!=0 ||
         std::filesystem::path(review.witness).filename()!=review.witness ||
         !vector(review.cells) || !vector(review.entrances) || !vector(observed) || !vector(tried) ||
         review.cells.empty() || review.entrances.empty() ||
         !std::includes(review.entrances.begin(),review.entrances.end(),observed.begin(),observed.end()) ||
         (!observed.empty() && !review.last_scan))return false;
      review.observed.insert(observed.begin(),observed.end());
      review.tried.insert(tried.begin(),tried.end());
      if(!provision(std::move(review)))return false;
    }
    for(size_t i=0;i<claims;++i) {
      std::string name;
      if(!(in>>name) || name.rfind(terminationFilePrefix(task_,schema_)+"final_",0)!=0 ||
         std::filesystem::path(name).filename()!=name || !rememberFinal(name))return false;
    }
    in>>std::ws;
    return in.eof();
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
  std::set<std::string> finalized_;
  std::vector<int> review_cells_;
  int next_review_{1};
};
// Manager reads immutable, checksum-validated finalized witnesses once.
// Review is the sole stage that computes physical inaccessibility.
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
      invalid_=false;
      ++epoch_;
      next_scan_={};
    }
    using Clock=std::chrono::steady_clock;
    if(job_.valid()) {
      if(job_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
      auto cells=job_.get();
      if(job_epoch_==epoch_) {
        if(cells)verified_.accept(*cells);
        else invalid_=true;
      }
    }
    if(Clock::now()<next_scan_ || !terminationTaskId(task))return;
    next_scan_=Clock::now()+std::chrono::milliseconds(250);
    try {
      for(const auto & path:floorTerminationFiles(roots,task,schema)) {
        if(!checked_.insert(path).second)continue;
        job_epoch_=epoch_;
        job_=std::async(std::launch::async,[path,task,schema,model,roots]() -> std::optional<std::vector<int>> {
          auto record=readFloorTermination(path,task,schema,model);
          if(record && finalIngressSourceValid(*record,roots,task,schema,model))
            return std::move(record->cells);
          return {};
        });
        break;
      }
    }catch(const std::exception &){invalid_=true;}
  }
  bool contains(int cell) const {return !invalid_ && verified_.contains(cell);}
  bool invalid() const {return invalid_;}
private:
  FloorTerminationMask verified_;
  FloorIngressModel model_;
  bool invalid_{false};
  std::set<std::filesystem::path> checked_;
  std::future<std::optional<std::vector<int>>> job_;
  std::chrono::steady_clock::time_point next_scan_{};
  uint64_t epoch_{0},job_epoch_{0};
};

}  // namespace frontier_exploration_ros2
