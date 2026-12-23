#ifndef SCAN_PLANNER_NAV2_CONTROLLER__POSE_PATH_TRACKER_HPP_
#define SCAN_PLANNER_NAV2_CONTROLLER__POSE_PATH_TRACKER_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace scan_planner_nav2_controller
{
struct PoseReference {double x, y, z, yaw;};
struct PoseCommand {double vx{0.0}, vy{0.0}, wz{0.0};};

struct RecoveryProgress {
  double best{-INFINITY}, since{-1.};
  bool stalled(double gap,double now) {
    if(since<0 || now<since || gap>=best+.005){best=gap;since=now;}
    return now-since>=8.;
  }
};

// Retain best complete-pose error across path replacements. One completed
// departure per visit, never one strike per control tick or per path message.
struct StationProgress {
  PoseReference goal{},rest{};
  enum class Reject { None, Goal, Sweep };
  Reject last_reject{Reject::None};
  PoseReference anchor{};
  unsigned repeats{},terminal_attempts{};
  bool permitTerminalRetry(double distance,bool recovering) {
    if(recovering || distance>.10)return false;
    if(terminal_attempts>=2){blocked=true;return false;}
    return true;
  }
  void terminalResult(bool stable_input) {
    if(stable_input)++terminal_attempts;
  }
  bool path_blocked{};
  void reject(Reject kind,const PoseReference & p) {
    if(kind!=last_reject || std::hypot(p.x-anchor.x,p.y-anchor.y)>=.025 ||
       std::abs(std::remainder(p.yaw-anchor.yaw,2*M_PI))>=.05) {
      anchor=p;last_reject=kind;repeats=0;
    }
    if(++repeats>=4)blocked=path_blocked=true;
  }
  bool valid{},near{},blocked{};
  double best{INFINITY},last_cycle{INFINITY},since{-1.};
  unsigned cycles{},stale{};
  void bind(const PoseReference & g) {
    if(!valid || std::hypot(g.x-goal.x,g.y-goal.y)>.025 ||
       std::abs(g.z-goal.z)>.075 || std::abs(std::remainder(g.yaw-goal.yaw,2*M_PI))>.03){
      *this={};valid=true;goal=g;
    }
  }
  void observe(const PoseReference & p) {
    const double xy=std::hypot(goal.x-p.x,goal.y-p.y);
    if(xy<=.08)near=true;
    best=std::min(best,xy+.21*std::abs(std::remainder(goal.yaw-p.yaw,2*M_PI)));
  }
  bool departure(const PoseReference & p) {
    if(!near || std::hypot(goal.x-p.x,goal.y-p.y)<.10)return false;
    ++cycles;near=false;
    if(cycles>1 && best+.015<last_cycle)stale=0;
    else ++stale;
    last_cycle=best;
    blocked=path_blocked || stale>=3;
    return true;
  }
  bool parked(const PoseReference & p,bool safe,double now) {
    if(!blocked || !safe){since=-1.;return false;}
    if(since<0 || now<since || std::hypot(p.x-rest.x,p.y-rest.y)>.02 ||
       std::abs(std::remainder(p.yaw-rest.yaw,2*M_PI))>.05){
      since=now;rest=p;return false;
    }
    return now-since>=.6;
  }
};

class PosePathTracker
{
public:
  // A grid connector must not demand centimetre-perfect settling from the gait.
  // The controller still checks the measured full-body sweep before every command.
  static constexpr double checkpoint_tolerance = 0.05;
  static bool positionReached(const PoseReference & actual, const PoseReference & target)
  {
    // The grid connector has independent x/y errors. Combining them into a
    // radial gate can trap the gait just outside the checkpoint while heading
    // interpolation prevents completion of the planned turn.
    return std::max(std::abs(actual.x-target.x), std::abs(actual.y-target.y)) <=
      checkpoint_tolerance;
  }
  static double angle(double value) {return std::remainder(value, 2.0 * 3.14159265358979323846);}
  void setPlan(const std::vector<PoseReference> & path)
  {
    if (path.empty()) {throw std::invalid_argument("Empty pose path");}
    bool same = path.size() == path_.size();
    for (std::size_t i = 0; same && i < path.size(); ++i) {
      const auto & a = path[i]; const auto & b = path_[i];
      same = std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.z - b.z) +
        std::abs(angle(a.yaw - b.yaw)) < 1e-8;
    }
    if (same) {return;}
    for (const auto & pose : path) {
      if (!std::isfinite(pose.x + pose.y + pose.z + pose.yaw)) {
        throw std::invalid_argument("Non-finite pose path");
      }
    }
    path_ = path; index_ = 0; probe_ = 0; have_height_offset_ = false;turn_watch_active_=false;
  }

  PoseCommand command(const PoseReference & measured, double max_speed,
    double max_yaw_speed, double prediction_time, bool terminal_hold=false, PoseCommand * uncapped=nullptr)
  {
    if (path_.empty()) {throw std::runtime_error("Waiting for a verified pose path");}
    if (!have_height_offset_) {
      if (std::hypot(measured.x - path_.front().x, measured.y - path_.front().y) > 0.25) {
        throw std::runtime_error("Pose path start is too far from measured robot position");
      }
      height_offset_ = measured.z - path_.front().z;
      have_height_offset_ = true;
    }
    PoseReference actual = measured; actual.z -= height_offset_;
    while (index_ < path_.size() &&
      positionReached(actual, path_[index_]) &&
      std::abs(actual.z - path_[index_].z) <= 0.15 &&
      std::abs(angle(actual.yaw - path_[index_].yaw)) <= 0.035)
    {++index_;}
    if (index_ >= path_.size()) {return {};}

    // Merge only collinear, horizontal, fixed-heading edges. Door turns,
    // stair height changes, and in-place rotations remain explicit stages.
    while (index_ > 0 && index_ + 1 < path_.size()) {
      const auto & a = path_[index_ - 1];
      const auto & b = path_[index_];
      const auto & c = path_[index_ + 1];
      const double ux = b.x - a.x, uy = b.y - a.y;
      const double vx = c.x - b.x, vy = c.y - b.y;
      const double lengths = std::hypot(ux, uy) * std::hypot(vx, vy);
      if (lengths < 1e-9 || ux * vx + uy * vy < lengths * 0.999999 ||
        std::abs(a.z - b.z) + std::abs(c.z - b.z) > 1e-8 ||
        std::abs(angle(a.yaw - b.yaw)) + std::abs(angle(c.yaw - b.yaw)) > 1e-8)
      {break;}
      ++index_;
    }
    const auto & target = path_[index_];
    const auto & previous = path_[index_ == 0 ? 0 : index_ - 1];
    const double ex = target.x - actual.x, ey = target.y - actual.y;
    const double distance = std::hypot(ex, ey);
    const double sx = target.x - previous.x, sy = target.y - previous.y;
    const double squared = sx * sx + sy * sy;
    // A short terminal connector must not lose feedback when the gait drifts
    // past the ordinary checkpoint tolerance. Keep both feedback axes active.
    if(terminal_hold && index_+1==path_.size() && squared<=.010001 &&
       std::abs(angle(target.yaw-actual.yaw))>.035) {
      const double horizon=std::max(.1,prediction_time);
      const double k=std::min(1./horizon,std::max(0.,max_speed)/std::max(distance,1e-9));
      const double c=std::cos(actual.yaw),s=std::sin(actual.yaw);
      if(uncapped)*uncapped={(c*ex+s*ey)/horizon,(-s*ex+c*ey)/horizon,angle(target.yaw-actual.yaw)/horizon};
      const double cap=std::min(max_yaw_speed,.15)*std::clamp(1.-distance/.15,.4,1.);
      return {k*(c*ex+s*ey),k*(-s*ex+c*ey),std::clamp(angle(target.yaw-actual.yaw)/horizon,-cap,cap)};
    }
    const double progress = squared > 1e-9 ? std::clamp(
      ((actual.x - previous.x) * sx + (actual.y - previous.y) * sy) / squared, 0.0, 1.0) : 1.0;
    // Heading comes from the planned poses, including sideways travel.
    double desired_yaw = previous.yaw + progress * angle(target.yaw - previous.yaw);
    const bool position_reached = positionReached(actual, target);
    if (position_reached || squared < 1e-9) {desired_yaw = target.yaw;}
    const double yaw_error = angle(desired_yaw - actual.yaw);
    const double horizon = std::max(0.1, prediction_time);
    PoseCommand result;
    double yaw_feedforward = 0.0;
    const bool hold_stance = position_reached || squared < 1e-9;
    if (distance > 1e-9 && (hold_stance || std::abs(yaw_error) <= 0.10)) {
      // The quadruped gait drifts during rotation. Correct position throughout
      // a turn instead of letting that drift consume the doorway clearance.
      const double speed = std::min({std::max(0.0, max_speed),
        hold_stance ? 0.06 : max_speed, 2.0 * distance,
        std::sqrt(2.0 * 0.16 * distance), distance / horizon});
      const double wx = speed * ex / distance, wy = speed * ey / distance;
      if (!hold_stance && squared > 1e-9) {
        // Follow the change in planned heading while traversing a curved edge,
        // even when measured heading exactly matches its current reference.
        yaw_feedforward = angle(target.yaw - previous.yaw) *
          (wx * sx + wy * sy) / squared;
      }
      result.vx = std::cos(actual.yaw) * wx + std::sin(actual.yaw) * wy;
      result.vy = -std::sin(actual.yaw) * wx + std::cos(actual.yaw) * wy;
    }
    result.wz = std::clamp(2.0 * yaw_error + yaw_feedforward,
      -max_yaw_speed, max_yaw_speed);
    // Cap motion toward the endpoint heading. A curved edge can reach that
    // heading before its position: it must still be able to turn back toward
    // the current interpolated heading rather than locking its yaw there.
    const double endpoint_error=angle(target.yaw-actual.yaw);
    if(result.wz*endpoint_error>0) {
      const double remaining_yaw=std::abs(endpoint_error);
      result.wz=std::clamp(result.wz,-remaining_yaw/horizon,remaining_yaw/horizon);
    }
    return result;
  }
  // Finite progress on a rotation stage: periodic estimator jitter cannot
  // repeatedly reset the timer because the best target error is retained.
  void suspendTurn() {turn_watch_active_=false;}
  bool turnStalled(const PoseReference & measured,double now,double timeout=8.0)
  {
    if(!std::isfinite(now) || index_>=path_.size()) {turn_watch_active_=false;return false;}
    const auto & target=path_[index_];
    const bool explicit_turn=index_>0 &&
      std::hypot(target.x-path_[index_-1].x,target.y-path_[index_-1].y)<1e-8 &&
      std::abs(angle(target.yaw-path_[index_-1].yaw))>1e-8;
    if(!explicit_turn && !positionReached(measured,target)) {
      turn_watch_active_=false;return false;
    }
    const double error=std::abs(angle(target.yaw-measured.yaw));
    const double distance=std::hypot(target.x-measured.x,target.y-measured.y);
    if(!turn_watch_active_ || turn_watch_index_!=index_ || now<turn_watch_clock_) {
      turn_watch_active_=true;turn_watch_index_=index_;
      best_turn_error_=error;best_turn_distance_=distance;turn_progress_time_=now;
    }
    turn_watch_clock_=now;
    if(error<=best_turn_error_-.05235987755982989 ||
       (best_turn_distance_>.05 && distance<=best_turn_distance_-.02)) {
      best_turn_error_=std::min(best_turn_error_,error);
      best_turn_distance_=std::min(best_turn_distance_,distance);
      turn_progress_time_=now;
    }
    return now-turn_progress_time_>=timeout;
  }
  // Advance one check per control cycle across the *active* suffix. Merged
  // straight segments begin at the measured stance, never the old connector.
  struct ForwardProbe {PoseReference from, to, goal;};
  ForwardProbe forwardProbe(const PoseReference & feet)
  {
    if(path_.empty())throw std::logic_error("No active pose path");
    if(index_>=path_.size())return {feet,feet,path_.back()};
    if(probe_<index_ || probe_>=path_.size())probe_=index_;
    const auto i=probe_++;
    return {i==index_?feet:path_[i-1],path_[i],path_.back()};
  }
  PoseReference terminal()const {return path_.back();}
  bool hasIntermediate()const {return index_+1<path_.size();}
  // The caller has verified this exact connector on both maps. Leave the
  // terminal yaw in the tracker and let Nav2 decide arrival independently.
  void useVerifiedTerminal(const PoseReference & feet) {
    const auto goal=terminal();
    path_={feet,goal};index_=1;probe_=1;turn_watch_active_=false;
  }
  PoseReference currentTarget() const {return path_.at(index_);}
  std::size_t index() const {return index_;}
  PoseCommand turnPositionCorrection(const PoseReference & measured,double max_speed,double horizon) const
  {
    if(index_==0 || index_>=path_.size()) {return {};}
    const auto & target=path_[index_];const auto & previous=path_[index_-1];
    if(std::hypot(target.x-previous.x,target.y-previous.y)>1e-8 ||
      std::abs(angle(target.yaw-previous.yaw))<1e-8) {return {};}
    const double ex=target.x-measured.x,ey=target.y-measured.y,distance=std::hypot(ex,ey);
    if(distance<=.003) {return {};}
    const double speed=std::min({std::max(0.0,max_speed),distance/std::max(.1,horizon),2*distance});
    const double wx=speed*ex/distance,wy=speed*ey/distance;
    return {std::cos(measured.yaw)*wx+std::sin(measured.yaw)*wy,
      -std::sin(measured.yaw)*wx+std::cos(measured.yaw)*wy,0};
  }
  double heightOffset() const {return height_offset_;}
  double initialSurfaceHeight() const {return path_.front().z;}

private:
  std::size_t probe_{0};
  std::vector<PoseReference> path_;
  std::size_t index_{0};
  bool have_height_offset_{false};
  bool turn_watch_active_{false};
  std::size_t turn_watch_index_{0};
  double best_turn_error_{0},best_turn_distance_{0},turn_progress_time_{0},turn_watch_clock_{0};
  double height_offset_{0.0};
};
}  // namespace scan_planner_nav2_controller
#endif
