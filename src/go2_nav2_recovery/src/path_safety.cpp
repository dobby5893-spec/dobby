#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace go2_nav2_recovery
{

// Humble NavigateToPose does not propagate a custom error code. Fence the
// parked notification by BT goal, frame and execution start before aborting.
class StationExecution : public BT::DecoratorNode {
  using Pose=geometry_msgs::msg::PoseStamped;
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Pose>::SharedPtr sub_,path_sub_;
  bool path_failure_{};
  rclcpp::Subscription<Pose>::SharedPtr exhausted_sub_;
  Pose exhausted_;
  bool escape_failed_{}, waiting_{};
  int64_t escape_started_{};
  rclcpp::Publisher<Pose>::SharedPtr rejected_,completed_,path_failed_;
  std::vector<BT::TreeNode::StatusChangeSubscriber> traces_;
  Pose event_,goal_;
  int64_t start_{};
  bool aborting_{};
  std::chrono::steady_clock::time_point announced_;
public:
  StationExecution(const std::string & name,const BT::NodeConfiguration & cfg)
  : BT::DecoratorNode(name,cfg) {
    node_=cfg.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    rclcpp::SubscriptionOptions opt;opt.callback_group=group_;
    sub_=node_->create_subscription<Pose>("/planning/go2_station_parked",4,
      [this](Pose::ConstSharedPtr p){event_=*p;path_failure_=false;},opt);
    path_sub_=node_->create_subscription<Pose>("/planning/go2_path_parked",4,
      [this](Pose::ConstSharedPtr p){event_=*p;path_failure_=true;},opt);
    exhausted_sub_=node_->create_subscription<Pose>("/planning/go2_escape_exhausted",4,
      [this](Pose::ConstSharedPtr p){exhausted_=*p;},opt);
    path_failed_=node_->create_publisher<Pose>("/planning/go2_path_blocked",4);
    rejected_=node_->create_publisher<Pose>("/planning/go2_station_blocked",4);
    completed_=node_->create_publisher<Pose>("/planning/go2_station_completed",4);
    executor_.add_callback_group(group_,node_->get_node_base_interface());
  }
  static BT::PortsList providedPorts(){return {BT::InputPort<Pose>("goal")};}
  BT::NodeStatus tick() override {
    Pose g;
    if(!getInput("goal",g))return BT::NodeStatus::FAILURE;
    const auto now=node_->now().nanoseconds();
    if(status()==BT::NodeStatus::IDLE || !(goal_.pose==g.pose) || now<start_){
      start_=now;goal_=g;event_=Pose();aborting_=false;
      waiting_=escape_failed_=false;escape_started_=0;exhausted_=Pose();
    }
    // Keep the child halted while the reliable rejection notification travels
    // to the action client. Never tick EscapeMove on this terminal result.
    if(aborting_)return std::chrono::steady_clock::now()-announced_>=std::chrono::milliseconds(150)
      ?BT::NodeStatus::FAILURE:BT::NodeStatus::RUNNING;
    executor_.spin_some();
    if(waiting_){
      // Only an aborted EscapeMove with a matching repeated-stall event can
      // request a stop check. A late/missing event remains a normal abort.
      const auto t=rclcpp::Time(exhausted_.header.stamp).nanoseconds();
      const auto & p=exhausted_.pose.position;
      if(escape_started_>=start_ && t>escape_started_ && t<=now && now-t<500000000 &&
         exhausted_.header.frame_id==g.header.frame_id &&
         std::hypot(p.x-g.pose.position.x,p.y-g.pose.position.y)<1e-5){
        g.header.stamp=node_->now();rejected_->publish(g);
        RCLCPP_WARN(node_->get_logger(),"Escape exhausted; requesting measured dual-map stop check");
        waiting_=false;aborting_=true;announced_=std::chrono::steady_clock::now();
      }else if(std::chrono::steady_clock::now()-announced_>=std::chrono::milliseconds(150))
        return BT::NodeStatus::FAILURE;
      return BT::NodeStatus::RUNNING;
    }
    const auto t=rclcpp::Time(event_.header.stamp).nanoseconds();
    const auto & a=g.pose;const auto & b=event_.pose;
    const auto yaw=[](const auto & q){return 2.*std::atan2(q.z,q.w);};
    if(t>start_ && t<=now && now-t<500000000 && event_.header.frame_id==g.header.frame_id &&
      std::hypot(a.position.x-b.position.x,a.position.y-b.position.y)<.025 &&
      std::abs(std::remainder(yaw(a.orientation)-yaw(b.orientation),2*M_PI))<.03){
      haltChild();
      RCLCPP_WARN(node_->get_logger(),"%s execution blocked after safe stop; bypassing escape",path_failure_?"Path":"Station");
      g.header.stamp=node_->now();(path_failure_?path_failed_:rejected_)->publish(g);
      announced_=std::chrono::steady_clock::now();aborting_=true;
      return BT::NodeStatus::RUNNING;
    }
    if(traces_.empty()){
      BT::applyRecursiveVisitor(child_node_,[this](BT::TreeNode * child){
        traces_.push_back(child->subscribeToStatusChange(
          [this,logger=node_->get_logger()](auto,const BT::TreeNode & n,auto prev,auto status){
            if(n.registrationName()=="EscapeMove"){
              if(prev==BT::NodeStatus::IDLE && status==BT::NodeStatus::RUNNING){
                escape_started_=node_->now().nanoseconds();escape_failed_=false;
              }
              if(status==BT::NodeStatus::FAILURE)escape_failed_=true;
            }
            if(status==BT::NodeStatus::FAILURE)
              RCLCPP_WARN(logger,"BT node=%s name=%s uid=%u status=FAILURE",
                n.registrationName().c_str(),n.name().c_str(),unsigned(n.UID()));
          }));
      });
    }
    const auto result=child_node_->executeTick();
    if(result==BT::NodeStatus::SUCCESS)completed_->publish(g);
    if(result!=BT::NodeStatus::RUNNING)haltChild();
    if(result==BT::NodeStatus::FAILURE && escape_failed_){
      waiting_=true;announced_=std::chrono::steady_clock::now();return BT::NodeStatus::RUNNING;
    }
    return result;
  }
};

class GoalMatches : public BT::ConditionNode
{
public:
  GoalMatches(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("path_goal")
    };
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    geometry_msgs::msg::PoseStamped path_goal;
    if (!getInput("goal", goal) || !getInput("path_goal", path_goal)) {
      return BT::NodeStatus::FAILURE;
    }

    return goal.header.frame_id == path_goal.header.frame_id &&
           goal.pose == path_goal.pose ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class ValidateCurrentPath : public BT::SyncActionNode
{
public:
  ValidateCurrentPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config)
  {
    node_=config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    rclcpp::SubscriptionOptions options;options.callback_group=group_;
    subscription_=node_->create_subscription<std_msgs::msg::Header>(
      "/planning/go2_replan_request",rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Header::SharedPtr message){replan_=*message;},options);
    executor_.add_callback_group(group_,node_->get_node_base_interface());
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("candidate"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::OutputPort<nav_msgs::msg::Path>("path"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("path_goal")
    };
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path candidate;
    geometry_msgs::msg::PoseStamped goal;
    const auto fail=[&](const char * why){
      const auto & g=goal.pose.position;
      const auto end=candidate.poses.empty()?geometry_msgs::msg::Point{}:candidate.poses.back().pose.position;
      RCLCPP_WARN(node_->get_logger(),
        "ValidateCurrentPath uid=%u status=FAILURE reason=%s frames=%s/%s stamp=%.9f cutoff=%.9f size=%zu end=(%.4f,%.4f) goal=(%.4f,%.4f) delta=%.4f",
        unsigned(UID()),why,candidate.header.frame_id.c_str(),goal.header.frame_id.c_str(),
        rclcpp::Time(candidate.header.stamp).seconds(),rclcpp::Time(replan_.stamp).seconds(),
        candidate.poses.size(),candidate.poses.empty()?NAN:end.x,candidate.poses.empty()?NAN:end.y,
        g.x,g.y,candidate.poses.empty()?NAN:std::hypot(end.x-g.x,end.y-g.y));
      return BT::NodeStatus::FAILURE;
    };
    if(!getInput("candidate",candidate)||!getInput("goal",goal))return fail("missing_input");
    if(candidate.poses.empty())return fail("empty");
    if(candidate.header.frame_id.empty()||candidate.header.frame_id!=goal.header.frame_id)
      return fail("frame");

    executor_.spin_some();
    const rclcpp::Time cutoff(replan_.stamp);
    if(replan_.frame_id==candidate.header.frame_id && cutoff.nanoseconds()>0 &&
      rclcpp::Time(candidate.header.stamp)<=cutoff) {
      return fail("stale_stamp");
    }
    const auto & end = candidate.poses.back().pose.position;
    const double dx = end.x - goal.pose.position.x;
    const double dy = end.y - goal.pose.position.y;
    if (std::hypot(dx, dy) > 0.25) {
      return fail("endpoint");
    }

    // The planner already uses the global costmap, the smoother checks its
    // result for collisions, and the controller checks the live local costmap.
    // This node binds the accepted path to the exact current goal so a path
    // from an earlier frontier cannot be reused.
    setOutput("path", candidate);
    setOutput("path_goal", goal);
    return BT::NodeStatus::SUCCESS;
  }
private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr subscription_;
  std_msgs::msg::Header replan_;
};

}  // namespace go2_nav2_recovery

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<go2_nav2_recovery::StationExecution>("StationExecution");
  factory.registerNodeType<go2_nav2_recovery::GoalMatches>("GoalMatches");
  factory.registerNodeType<go2_nav2_recovery::ValidateCurrentPath>("ValidateCurrentPath");
}
