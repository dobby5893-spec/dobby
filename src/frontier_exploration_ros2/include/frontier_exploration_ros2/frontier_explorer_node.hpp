#include <std_msgs/msg/float64_multi_array.hpp>
/*
Copyright 2026 Mert Güler

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/

#pragma once

#include "frontier_exploration_ros2/floor_completion_v5.hpp"
#include "frontier_exploration_ros2/floor_inventory.hpp"
#include <atomic>

#include <chrono>
#include "frontier_exploration_ros2/msg/floor_map_snapshot.hpp"
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/drive_on_heading.hpp>
#include "frontier_exploration_ros2/recovery_start.hpp"
#include "frontier_exploration_ros2/residual_region_audit.hpp"
#include "frontier_exploration_ros2/floor_termination.hpp"
#include "frontier_exploration_ros2/active_residual.hpp"
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include "frontier_exploration_ros2/visited_open_return.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include "frontier_exploration_ros2/random_recovery.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/msg/octomap.hpp>
#include "go2_surface_3d_planner/surface_graph.hpp"

#include "frontier_exploration_ros2/srv/control_exploration.hpp"
#include "frontier_exploration_ros2/qos_utils.hpp"
#include "frontier_exploration_ros2/validation_retry_queue.hpp"
#include "frontier_exploration_ros2/localization_freshness.hpp"
#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

namespace frontier_exploration_ros2
{

// ROS 2 wiring layer for FrontierExplorerCore (subscriptions, actions, worker queue, diagnostics).
class FrontierExplorerNode : public rclcpp::Node
{
  friend struct MapConsistencyNodeTestAccess;
  friend struct ActiveResidualNodeTestAccess;
public:
  explicit FrontierExplorerNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~FrontierExplorerNode() override;
  bool hasActiveExplorationSubscriptions() const;
  bool hasControlService() const;
  bool quitRequested() const;

private:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using NavigateGoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  void occupancyGridCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void localCostmapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void publishCompletionEvent();

  std::optional<geometry_msgs::msg::Pose> getCurrentPose();
  void publishFrontierMarkers(const FrontierSequence & frontiers);
  void publishSelectedFrontierPose(const geometry_msgs::msg::PoseStamped & pose);
  void publishOptimizedMap(const nav_msgs::msg::OccupancyGrid & map_msg);
  bool frontierMapOptimizationEnabled() const;
  bool debugOutputsEnabled() const;
  void ensureMapProcessingTimer();
  void resetMapProcessingCalibrationWindow();
  bool maybeFinalizeMapProcessingRateEstimate();

  void dispatchGoalRequest(const GoalDispatchRequest & request);
  void createMapSubscription(rclcpp::DurabilityPolicy map_durability);
  void mapAutodetectTimeoutCallback();
  void logMapAutodetectStart(rclcpp::DurabilityPolicy selected_durability);
  void logMapAutodetectSwitch(rclcpp::DurabilityPolicy selected_durability);
  void logMapAutodetectComplete(
    const std::string & result,
    rclcpp::DurabilityPolicy selected_durability);
  double mapAutodetectElapsedSeconds() const;
  void mapProcessingTimerCallback();
  void suppressionWatchdogCallback();
  void controlTimerCallback();
  void stopCompletionPollCallback();
  void deferredShutdownCallback();
  void applyFloorSession(const msg::FloorSession & session);
  void floorSessionHeartbeat();
  void revokeFloorCompletion(const char * reason);
  bool acceptManagedControl(const srv::ControlExploration::Request & request,
    srv::ControlExploration::Response & response);
  void handleControlRequest(
    const std::shared_ptr<srv::ControlExploration::Request> request,
    std::shared_ptr<srv::ControlExploration::Response> response);
  void startExplorationRuntime(bool preserve_progress=false);
  void localizationWatchdogCallback();
  bool localization_watchdog_enabled_{false};
  LocalizationFreshness localization_freshness_;
  rclcpp::TimerBase::SharedPtr localization_watchdog_timer_;
  void requestStopExplorationRuntime(bool quit_after_stop,const std::string & reason,bool preserve_progress=false);
  void pauseFloorSession(const char * reason);
  void enterColdIdle();
  void ensureWatchdogTimer();
  void ensureControlTimerCanceled();
  void ensureStopCompletionTimerCanceled();
  void ensureDeferredShutdownTimerCanceled();
  void scheduleControlRequest(
    uint8_t action,
    double delay_seconds,
    bool quit_after_stop);
  uint8_t controlState() const;
  std::string controlStateMessage() const;
  static int mapResultCodeToGoalStatus(rclcpp_action::ResultCode code);

  FrontierExplorerCoreParams params_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr stair_regions_sub_;
  std::vector<double> stair_region_values_;
  bool random_recovery_enabled_{true},random_stair_mode_{false};
  bool clearance_request_ready_{false};
  bool force_no_goal_recovery_{false};
  using ClearanceAction=nav2_msgs::action::DriveOnHeading;
  rclcpp_action::Client<ClearanceAction>::SharedPtr clearance_client_;
  void dispatchClearanceRequest(const GoalDispatchRequest & request);
  bool measuredClearanceRestored(bool hard_only=false);
  bool takeClearanceRecoveryRequest();
  NominalRecoveryProbe nominal_probe_;
  double contact_probe_at_{-1},contact_request_at_{-1};
  void serviceResidualAudit();
  void serviceActiveResidual();
  void cancelResidualNavigation(SpatialOutcome,const char * reason="");
  const char * residual_cancel_reason_{""};
  void residualCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr);
  bool residualScanAtTarget(int64_t);
  void activeResidualNavigationResult(int dispatch,int status);
  void beginResidualNav2Check(const SpatialAttempt & option,uint64_t region,const AuditMapEvidence & evidence);
  void finishResidualAttempt(SpatialOutcome outcome,const char * reason="");
  void dispatchResidualPath();
  std::optional<nav_msgs::msg::Path> residual_path_;
  geometry_msgs::msg::PoseStamped residual_requested_goal_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr station_blocked_sub_,path_blocked_sub_;
  std::optional<geometry_msgs::msg::PoseStamped> station_blocked_,path_blocked_;
  const char * residual_scan_gate_{"await_baseline"};
  unsigned dispatch_ticks_{},wait_transitions_{};
  std::map<std::string,unsigned> dispatch_counts_;
  void traceDispatch(const char * reason);
  const char * residual_wait_reason_{"await_path_result"};
  void considerResidualCompletion(const ResidualAudit &,const PairedFloorMap &,const octomap::OcTree *,double now);
  using ResidualCompute=nav2_msgs::action::ComputePathToPose;
  rclcpp_action::Client<ResidualCompute>::SharedPtr residual_compute_client_;
  rclcpp_action::ClientGoalHandle<ResidualCompute>::SharedPtr residual_compute_handle_;
  ActiveResidualBook active_residual_;
  RegionObservationTask active_observation_window_;
  std::future<SpatialPlan> active_plan_future_;
  bool discard_residual_worker_{false};
  std::optional<SpatialPlan> pending_residual_plan_;
  enum class ResidualPhase {Idle,CheckingPath,Navigating,AwaitBaseline,Observing,Parking};
  StationStopWindow station_stop_;
  ResidualPhase residual_phase_{ResidualPhase::Idle};
  std::optional<SpatialAttempt> residual_option_;
  uint64_t residual_region_{0},residual_token_{0},active_residual_epoch_{0},active_layout_digest_{0};
  ResidualLayout active_layout_;
  std::future<FloorInventory> floor_inventory_future_;
  FloorInventory floor_inventory_;
  std::chrono::steady_clock::time_point inventory_retry_after_{};
  InventorySelection inventory_selection_;
  std::optional<uint64_t> inventory_selection_key_;
  bool inventory_audit_requested_{false};
  AuditMapEvidence residual_option_evidence_;
  UnknownVoxelWindow residual_unknown_window_;
  int residual_dispatch_{-1};
  double prefix_origin_distance_{NAN};
  std::optional<SpatialOutcome> residual_cancel_outcome_;
  rclcpp::TimerBase::SharedPtr residual_nav_watchdog_;
  double residual_nav_started_{0},residual_cancel_retry_at_{0};
  int64_t residual_scan_after_{0},residual_last_fused_{0},residual_unmatched_map_{0};
  struct ObservationScan {
    std::string frame;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
    std::optional<std::vector<int>> covered;
    size_t rays{},filtered{},outside_band{},outside_grid{};
  };
  // One observation owns its exact-time input and any derived intersection.
  std::map<int64_t,ObservationScan> residual_input_scans_;
  int64_t residual_evicted_through_{-1};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr residual_cloud_sub_;
  double residual_phase_started_{0},residual_arrived_at_{0};
  uint64_t residual_arrival_generation_{0},active_sync_octomap_{0},active_sync_floor_{0};
  double active_clock_{-1};
  bool residual_localization_missing_{false},residual_waiting_evidence_{false};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr transition_mask_sub_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr transition_mask_;
  std::shared_ptr<const PairedFloorMap> floor_space_source_;
  std::shared_ptr<const std::vector<uint8_t>> floor_space_exclusions_;
  std::filesystem::path floor_termination_dir_, floor_termination_resume_dir_;
  FloorTerminationMask floor_termination_;
  bool ingress_review_requested_{false}, ingress_record_fault_{false};
  bool saveIngressReviewProgress();
  int ingress_review_worker_{0};
  bool review_yield_{false};
  ReviewInputs review_inputs_;
  EmptyReviewWindow empty_review_;
  std::map<int,ReviewMisses> missed_stations_;
  std::map<int,uint64_t> review_cursor_inputs_;
  std::optional<ResidualCommitment> residual_commitment_;
  void releaseResidualCommitment(const char * reason);
  bool handleStationVeto(uint64_t region,int review,int cell,const char * reason);
  bool retryResidualLeg(uint64_t region,int review,const char * reason,uint64_t generation);
  bool preferIngressReview(bool ordinary_ready) const;
  void recordReviewCoverage(ProvisionalIngress &,const std::vector<int> &,int64_t);
  void resumeResidualPrefix(SpatialRegion & task);
  std::map<int,uint64_t> review_batches_;
  int review_start_cursor_{0};
  // Retain only an ordering permutation during a yielded scan. No pose,
  // visibility, reachability or collision result survives a map update.
  struct ReviewOrder {
    std::vector<int> frontier;
    std::shared_ptr<const std::vector<int>> cells;
  };
  std::map<int,ReviewOrder> review_orders_;
  std::map<int,int> review_cursors_,review_remaining_;
  std::map<int,std::pair<uint64_t,std::pair<double,double>>> review_wait_;
  bool serviceIngressReview(const std::shared_ptr<const PairedFloorMap> & pair,
    const std::shared_ptr<const octomap::OcTree> & live,const geometry_msgs::msg::Pose & pose);
  bool projectIngressScan(ObservationScan &,int64_t,const PairedFloorMap &);
  void restoreFloorTerminations(const PairedFloorMap & pair);
  void publishFloorSpaceExclusions(
    const ResidualLayout &,const std::map<uint64_t,SpatialRegion> &,size_t);

  std::future<ResidualAudit> residual_audit_future_;
  std::optional<ResidualAudit> residual_audit_cache_;
  std::shared_ptr<const PairedFloorMap> paired_floor_map_;
  rclcpp::Subscription<msg::FloorMapSnapshot>::SharedPtr paired_floor_sub_;
  FloorCoveragePolicy residual_closed_policy_;
  ResidualAuditStability residual_audit_stability_;
  uint64_t residual_audit_epoch_{std::numeric_limits<uint64_t>::max()};
  double residual_audit_next_{0},residual_audit_clock_{-1},residual_audit_budget_{5.};

  double random_recovery_budget_{3.0};
  RecoveryPolicy random_policy_;
  VisitedOpenHistory visited_open_;
  double last_open_sample_{-1};
  void recordVisitedOpen(const geometry_msgs::msg::Pose & current);
  KnownMapProgress random_map_progress_;
  IdleRecoveryHistory idle_recovery_;
  RandomRecoveryConfig random_sampling_;
  std::mt19937 random_rng_{std::random_device{}()};
  // Only session, motion-mode and recovery fences invalidate active motion.
  uint64_t random_epoch_{0},residual_context_{0};
  struct RecoveryResult {
    std::optional<geometry_msgs::msg::PoseStamped> goal;
    geometry_msgs::msg::Pose start;
    uint64_t epoch{0};
    int64_t stamp_ns{0};
    double floor_z{0};
    bool clearance_needed{false};
    bool historical_return{false};
    bool idle_relocation{false};
    RecoveryStartState start_state{RecoveryStartState::ready};
    double start_gap{-1};
  };
  std::future<RecoveryResult> random_future_;
  std::future<RecoveryResult> symmetry_future_;
  RelocationPoint symmetry_worker_target_{0,0};
  double symmetry_retry_at_{0},symmetry_clock_{-1};
  RelocationStep requestSymmetricRelocationStep(
    const geometry_msgs::msg::Pose & current,RelocationPoint destination);
  std::deque<std::pair<double,go2_surface_3d_planner::SurfacePoint>> random_avoid_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr random_stair_sub_;
  std::optional<geometry_msgs::msg::PoseStamped> requestRandomRecovery(
    const geometry_msgs::msg::Pose & current,bool blocked);
  bool surface_goal_validation_enabled_{false};
  bool floor_cleanup_mode_{false};
  bool entrance_search_requested_{false};
  bool visibility_3d_enabled_{false};
  std::string visibility_sensor_frame_{"livox_frame"};
  double visibility_min_pitch_{-7.22},visibility_max_pitch_{55.22};
  std::pair<double,double> observation_reference_{0,0};
  std::map<std::string,std::pair<double,double>> surface_goal_references_;
  double surface_goal_max_retreat_{1.5};
  double surface_goal_budget_s_{1.0};
  void serviceSurfaceValidation();
  ValidationRetryQueue surface_goal_queue_;
  std::map<std::string, geometry_msgs::msg::PoseStamped> surface_goal_requests_;
  std::map<std::string, std::vector<geometry_msgs::msg::PoseStamped>> surface_goal_options_;
  std::vector<geometry_msgs::msg::PoseStamped> submitted_surface_options_;
  std::vector<std::pair<double,double>> observation_exclusions_;
  std::map<std::string,std::vector<std::pair<double,double>>> surface_goal_exclusions_;
  std::optional<geometry_msgs::msg::Pose> surface_retry_anchor_;
  struct SurfaceValidationResult
  {
    std::string key;
    geometry_msgs::msg::Pose start;
    std::optional<geometry_msgs::msg::PoseStamped> goal;
    bool timed_out{false};
    geometry_msgs::msg::PoseStamped requested;
    double budget{0.0}, elapsed{0.0};
    unsigned attempt{0};
    go2_surface_3d_planner::SearchDiagnostics search;
    uint64_t paired_generation{},live_digest{};
    unsigned options_available{0},options_tested{0},hidden_options{0},route_rejections{0},timeout_options{0};
    uint64_t epoch{0};
    std::chrono::steady_clock::time_point completed;
  };
  std::future<SurfaceValidationResult> surface_goal_future_;
  std::map<std::string, SurfaceValidationResult> surface_goal_cache_;
  uint64_t surface_goal_epoch_{0};
  std::mutex surface_map_mutex_;
  std::shared_ptr<const octomap::OcTree> surface_map_;
  double surface_map_time_s_{-1};uint64_t surface_map_source_digest_{0},surface_map_sequence_{0};
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr surface_hint_map_;
  go2_surface_3d_planner::SurfaceSearchConfig surface_goal_config_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr surface_map_sub_;
  std::unique_ptr<FrontierExplorerCore> core_;
  struct CompletionEventConfig
  {
    bool enabled{false};
    // A transient-local Empty message keeps the event transport generic and cheap.
    std::string topic{"exploration_complete"};
  } completion_event_config_;

  // Parsed QoS policy and startup autodetect configuration.
  TopicQosProfiles topic_qos_profiles_;
  bool autostart_{true};
  bool control_service_enabled_{true};
  bool map_qos_autodetect_on_startup_{false};
  double map_qos_autodetect_timeout_s_{2.0};

  enum class RuntimeState
  {
    COLD_IDLE,
    RUNNING,
    STOPPING,
    SHUTDOWN_PENDING,
  };

  struct ScheduledControlRequest
  {
    uint8_t action{srv::ControlExploration::Request::ACTION_START};
    bool quit_after_stop{false};
  };

  // ROS interfaces.
  rclcpp_action::Client<NavigateToPose>::SharedPtr navigate_to_pose_client_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Service<srv::ControlExploration>::SharedPtr control_service_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr completion_event_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr floor_exhausted_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr verified_completion_pub_;
  rclcpp::Publisher<msg::FloorCompletion>::SharedPtr floor_completion_v5_pub_;
  rclcpp::Publisher<msg::FloorParticipant>::SharedPtr floor_participant_pub_;
  rclcpp::Subscription<msg::FloorSession>::SharedPtr floor_session_sub_;
  rclcpp::TimerBase::SharedPtr floor_session_timer_;
  msg::FloorSession floor_session_;
  std::string explorer_instance_;
  bool managed_floor_sessions_{false}, floor_session_fenced_{false}, floor_session_paused_{false};
  std::chrono::steady_clock::time_point floor_session_seen_;
  int64_t floor_session_clock_{0};
  std::atomic<bool> floor_clock_rewound_{false};
  rclcpp::JumpHandler::SharedPtr floor_clock_jump_;
  double floor_session_lease_s_{10.0};
  uint64_t command_sequence_{0}, completion_sequence_{0}, completion_key_{0}, completion_checked_generation_{0};
  uint8_t last_session_command_{0};
  std::optional<msg::FloorCompletion> current_floor_completion_;
  std::optional<AuditMapEvidence> current_completion_evidence_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr selected_frontier_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr optimized_map_pub_;

  // Subscriptions and timers.
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr local_costmap_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
  rclcpp::TimerBase::SharedPtr map_autodetect_timer_;
  rclcpp::TimerBase::SharedPtr map_processing_timer_;
  rclcpp::TimerBase::SharedPtr suppression_watchdog_timer_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr stop_completion_timer_;
  rclcpp::TimerBase::SharedPtr deferred_shutdown_timer_;
  std::optional<ScheduledControlRequest> scheduled_control_request_;
  bool pending_quit_after_stop_{false};
  bool quit_requested_{false};
  RuntimeState runtime_state_{RuntimeState::COLD_IDLE};
  bool suppression_activation_logged_{false};
  std::optional<std::chrono::steady_clock::time_point> suppression_activation_at_;

  // Startup-only map QoS autodetect state.
  std::mutex map_autodetect_mutex_;
  std::mutex pending_map_mutex_;
  bool map_received_once_{false};
  bool map_autodetect_complete_logged_{false};
  std::chrono::steady_clock::time_point map_autodetect_started_at_;
  std::optional<MapQosStartupAutodetect> map_qos_autodetect_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_pending_map_msg_;
  bool pending_map_update_{false};
  std::optional<double> effective_map_processing_rate_hz_;
  std::optional<std::chrono::steady_clock::time_point> last_map_arrival_at_;
  std::vector<double> startup_map_interval_samples_s_;

  // Completion can be observed multiple times while the frontier set stays empty.
  bool completion_event_published_{false};

  // TF warning throttling state to avoid log spam.
  std::optional<int64_t> last_tf_warning_time_ns_;
  double tf_warning_throttle_seconds_{5.0};
};

}  // namespace frontier_exploration_ros2
