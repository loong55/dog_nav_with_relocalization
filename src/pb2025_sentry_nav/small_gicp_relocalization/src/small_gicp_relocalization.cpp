// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("max_gicp_iterations", 30);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");
  this->declare_parameter("use_quatro", false);
  this->declare_parameter("quatro_source_leaf_size", 0.25);
  this->declare_parameter("quatro_map_leaf_size", 0.25);
  this->declare_parameter("quatro_normal_radius", 0.5);
  this->declare_parameter("quatro_fpfh_radius", 1.2);
  this->declare_parameter("quatro_noise_bound", 0.2);
  this->declare_parameter("quatro_rotation_gnc_factor", 1.39);
  this->declare_parameter("quatro_rotation_cost_threshold", 0.0001);
  this->declare_parameter("quatro_distance_threshold", 30.0);
  this->declare_parameter("quatro_rotation_max_iterations", 200);
  this->declare_parameter("quatro_num_max_correspondences", 100);
  this->declare_parameter("quatro_estimate_scale", false);
  this->declare_parameter("quatro_use_optimized_matching", true);

  this->declare_parameter("tracking_window_sec", 0.5);
  this->declare_parameter("recovery_window_sec", 3.0);
  this->declare_parameter("global_recovery_cooldown", 3.0);
  this->declare_parameter("max_accumulated_scans", 60);
  this->declare_parameter("lost_failure_count", 3);
  this->declare_parameter("min_registration_inliers", 20);
  this->declare_parameter("min_inlier_ratio", 0.1);
  this->declare_parameter("max_registration_error", 1.0e9);
  this->declare_parameter("max_translation_jump", 1.0);
  this->declare_parameter("max_rotation_jump", 0.5235987755982988);

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("max_gicp_iterations", max_gicp_iterations_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);
  this->get_parameter("use_quatro", use_quatro_);
  this->get_parameter("quatro_source_leaf_size", quatro_source_leaf_size_);
  this->get_parameter("quatro_map_leaf_size", quatro_map_leaf_size_);
  this->get_parameter("quatro_normal_radius", quatro_normal_radius_);
  this->get_parameter("quatro_fpfh_radius", quatro_fpfh_radius_);
  this->get_parameter("quatro_noise_bound", quatro_noise_bound_);
  this->get_parameter("quatro_rotation_gnc_factor", quatro_rotation_gnc_factor_);
  this->get_parameter(
    "quatro_rotation_cost_threshold", quatro_rotation_cost_threshold_);
  this->get_parameter("quatro_distance_threshold", quatro_distance_threshold_);
  this->get_parameter("quatro_rotation_max_iterations", quatro_rotation_max_iterations_);
  this->get_parameter(
    "quatro_num_max_correspondences", quatro_num_max_correspondences_);
  this->get_parameter("quatro_estimate_scale", quatro_estimate_scale_);
  this->get_parameter(
    "quatro_use_optimized_matching", quatro_use_optimized_matching_);

  this->get_parameter("tracking_window_sec", tracking_window_sec_);
  this->get_parameter("recovery_window_sec", recovery_window_sec_);
  this->get_parameter("global_recovery_cooldown", global_recovery_cooldown_);
  this->get_parameter("max_accumulated_scans", max_accumulated_scans_);
  this->get_parameter("lost_failure_count", lost_failure_count_);
  this->get_parameter("min_registration_inliers", min_registration_inliers_);
  this->get_parameter("min_inlier_ratio", min_inlier_ratio_);
  this->get_parameter("max_registration_error", max_registration_error_);
  this->get_parameter("max_translation_jump", max_translation_jump_);
  this->get_parameter("max_rotation_jump", max_rotation_jump_);

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  previous_result_t_ = result_t_;
  tracking_state_ = TrackingState::TRACKING;

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_downsampled_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);

  // Estimate covariances of points
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);

  // Create KdTree for target
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (use_quatro_) {
    global_map_downsampled_ = small_gicp::voxelgrid_sampling_omp<
      pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointXYZ>>(
      *global_map_, quatro_map_leaf_size_, num_threads_);
    quatro_ = std::make_shared<quatro<pcl::PointXYZ>>(
      quatro_normal_radius_, quatro_fpfh_radius_, quatro_noise_bound_,
      quatro_rotation_gnc_factor_, quatro_rotation_cost_threshold_,
      quatro_rotation_max_iterations_, quatro_estimate_scale_,
      quatro_use_optimized_matching_, quatro_distance_threshold_,
      quatro_num_max_correspondences_);
    RCLCPP_INFO(
      this->get_logger(), "Quatro global relocalization enabled (%zu map points)",
      global_map_downsampled_->size());
  }

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, 10,
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  // NOTE: Transform global pcd_map (based on `lidar_odom` frame) to the `odom` frame
  Eigen::Affine3d odom_to_lidar_odom;
  auto context = this->get_node_base_interface()->get_context();
  while (rclcpp::ok(context)) {
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(0.5));
      odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
      RCLCPP_INFO_STREAM(
        this->get_logger(), "odom_to_lidar_odom: translation = "
                              << odom_to_lidar_odom.translation().transpose() << ", rpy = "
                              << odom_to_lidar_odom.rotation().eulerAngles(0, 1, 2).transpose());
      break;
    } catch (tf2::TransformException & ex) {
      if (!rclcpp::ok(context)) {
        RCLCPP_INFO(
          this->get_logger(),
          "Shutdown requested while waiting TF (%s -> %s), stop map transform initialization.",
          lidar_frame_.c_str(), base_frame_.c_str());
        return;
      }
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      if (!rclcpp::sleep_for(std::chrono::milliseconds(200))) {
        return;
      }
    }
  }
  if (!rclcpp::ok(context)) {
    return;
  }
  pcl::transformPointCloud(*global_map_, *global_map_, odom_to_lidar_odom);
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;

  if (!odom_frame_.empty() && !msg->header.frame_id.empty() &&
    msg->header.frame_id != odom_frame_)
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Input cloud frame '%s' differs from odom frame '%s'; accumulating points as-is.",
      msg->header.frame_id.c_str(), odom_frame_.c_str());
  }

  auto scan = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::fromROSMsg(*msg, *scan);
  if (scan->empty()) {
    return;
  }

  scan_buffer_.push_back({this->now(), scan});

  const double keep_sec = std::max(tracking_window_sec_, recovery_window_sec_);
  const rclcpp::Time now = this->now();
  while (!scan_buffer_.empty()) {
    const bool too_old = (now - scan_buffer_.front().stamp).seconds() > keep_sec;
    const bool too_many =
      max_accumulated_scans_ > 0 &&
      scan_buffer_.size() > static_cast<size_t>(max_accumulated_scans_);
    if (!too_old && !too_many) {
      break;
    }
    scan_buffer_.pop_front();
  }
}

pcl::PointCloud<pcl::PointXYZ>::Ptr SmallGicpRelocalizationNode::collectCloud(double window_sec)
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  const rclcpp::Time now = this->now();
  for (const auto & frame : scan_buffer_) {
    if ((now - frame.stamp).seconds() <= window_sec) {
      *cloud += *frame.cloud;
    }
  }
  return cloud;
}

void SmallGicpRelocalizationNode::buildGicpSource(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & cloud)
{
  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *cloud, registered_leaf_size_);
  if (source_->empty()) {
    return;
  }

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);
  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));
}

bool SmallGicpRelocalizationNode::isRegistrationHealthy(
  const small_gicp::RegistrationResult & result,
  const Eigen::Isometry3d & reference,
  bool check_jump) const
{
  if (!result.converged || !result.T_target_source.matrix().allFinite() ||
    !std::isfinite(result.error))
  {
    return false;
  }

  if (result.num_inliers < static_cast<size_t>(std::max(0, min_registration_inliers_))) {
    return false;
  }

  if (source_ && !source_->empty() &&
    static_cast<double>(result.num_inliers) / static_cast<double>(source_->size()) <
    min_inlier_ratio_)
  {
    return false;
  }

  if (result.error > max_registration_error_) {
    return false;
  }

  if (check_jump) {
    const Eigen::Isometry3d delta = reference.inverse() * result.T_target_source;
    if (delta.translation().norm() > max_translation_jump_) {
      return false;
    }
    const double rotation_delta = std::abs(Eigen::AngleAxisd(delta.linear()).angle());
    if (rotation_delta > max_rotation_jump_) {
      return false;
    }
  }

  return true;
}

void SmallGicpRelocalizationNode::performRegistration()
{
  if (use_quatro_ && tracking_state_ == TrackingState::LOST) {
    tryGlobalRecovery();
    return;
  }

  accumulated_cloud_ = collectCloud(tracking_window_sec_);
  if (accumulated_cloud_->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }

  buildGicpSource(accumulated_cloud_);
  if (!source_ || source_->empty()) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = std::max(1, max_gicp_iterations_);

  auto result = register_->align(*target_, *source_, *target_tree_, previous_result_t_);
  if (isRegistrationHealthy(result, previous_result_t_, true)) {
    result_t_ = previous_result_t_ = result.T_target_source;
    consecutive_failures_ = 0;
    tracking_state_ = TrackingState::TRACKING;
    return;
  }

  consecutive_failures_++;
  RCLCPP_WARN_THROTTLE(
    this->get_logger(), *this->get_clock(), 1000,
    "GICP result rejected (converged=%d, error=%.3f, inliers=%zu/%zu).",
    static_cast<int>(result.converged), result.error, result.num_inliers,
    source_->size());

  const int lost_failures = std::max(1, lost_failure_count_);
  if (use_quatro_ && consecutive_failures_ >= lost_failures) {
    tracking_state_ = TrackingState::LOST;
    RCLCPP_ERROR(
      this->get_logger(), "Localization lost after %d failed registrations; trying Quatro recovery.",
      consecutive_failures_);
  } else {
    tracking_state_ = TrackingState::SUSPECT;
  }
}

void SmallGicpRelocalizationNode::tryGlobalRecovery()
{
  if (!use_quatro_ || !quatro_ || !global_map_downsampled_ ||
    global_map_downsampled_->empty())
  {
    return;
  }

  auto recovery_cloud = collectCloud(recovery_window_sec_);
  if (recovery_cloud->empty()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "No points in recovery window; cannot run global relocalization.");
    return;
  }

  if (recovery_candidate_.has_value()) {
    buildGicpSource(recovery_cloud);
    if (!source_ || source_->empty()) {
      recovery_candidate_.reset();
      return;
    }

    register_->reduction.num_threads = num_threads_;
    register_->rejector.max_dist_sq = max_dist_sq_;
    register_->optimizer.max_iterations = std::max(1, max_gicp_iterations_);

    auto result = register_->align(*target_, *source_, *target_tree_, *recovery_candidate_);
    if (isRegistrationHealthy(result, *recovery_candidate_, true)) {
      result_t_ = previous_result_t_ = result.T_target_source;
      consecutive_failures_ = 0;
      tracking_state_ = TrackingState::TRACKING;
      recovery_candidate_.reset();
      RCLCPP_INFO(this->get_logger(), "Recovery confirmed; global relocalization restored.");
    } else {
      recovery_candidate_.reset();
      RCLCPP_WARN(
        this->get_logger(), "Recovery candidate failed confirmation (converged=%d, error=%.3f, inliers=%zu/%zu).",
        static_cast<int>(result.converged), result.error, result.num_inliers,
        source_->size());
    }
    return;
  }

  const rclcpp::Time now = this->now();
  if (has_recovery_attempt_ &&
    (now - last_recovery_attempt_).seconds() < global_recovery_cooldown_)
  {
    return;
  }
  has_recovery_attempt_ = true;
  last_recovery_attempt_ = now;

  auto source_downsampled = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointXYZ>>(
    *recovery_cloud, quatro_source_leaf_size_, num_threads_);
  if (source_downsampled->size() < 10) {
    RCLCPP_WARN(
      this->get_logger(), "Too few points for Quatro: %zu", source_downsampled->size());
    return;
  }

  bool valid = false;
  const auto start = std::chrono::steady_clock::now();
  const Eigen::Matrix4d quatro_result = quatro_->align(
    *source_downsampled, *global_map_downsampled_, valid);
  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - start).count();
  RCLCPP_INFO(
    this->get_logger(), "Quatro global search finished in %ld ms (valid=%d, source points=%zu).",
    static_cast<long>(elapsed_ms), static_cast<int>(valid), source_downsampled->size());

  if (!valid) {
    return;
  }

  Eigen::Isometry3d initial_guess = Eigen::Isometry3d::Identity();
  initial_guess.matrix() = quatro_result;

  buildGicpSource(recovery_cloud);
  if (!source_ || source_->empty()) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = std::max(1, max_gicp_iterations_);

  const auto refined = register_->align(*target_, *source_, *target_tree_, initial_guess);
  if (!isRegistrationHealthy(refined, initial_guess, false)) {
    RCLCPP_WARN(
      this->get_logger(), "Quatro initial pose rejected after GICP refinement (converged=%d, error=%.3f, inliers=%zu/%zu).",
      static_cast<int>(refined.converged), refined.error, refined.num_inliers, source_->size());
    return;
  }

  recovery_candidate_ = refined.T_target_source;
  const Eigen::Vector3d candidate_translation = refined.T_target_source.translation();
  RCLCPP_INFO(
    this->get_logger(),
    "Quatro candidate ready for verification: x=%.2f y=%.2f z=%.2f (inliers=%zu/%zu).",
    candidate_translation.x(), candidate_translation.y(), candidate_translation.z(),
    refined.num_inliers, source_->size());
}

void SmallGicpRelocalizationNode::publishTransform()
{
  if (result_t_.matrix().isZero()) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  // `+ 0.1` means transform into future. according to https://robotics.stackexchange.com/a/96615
  transform_stamped.header.stamp = last_scan_time_ + rclcpp::Duration::from_seconds(0.1);
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = result_t_.translation();
  const Eigen::Quaterniond rotation(result_t_.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, current_scan_frame_id_, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    previous_result_t_ = result_t_ = map_to_odom;
    tracking_state_ = TrackingState::TRACKING;
    consecutive_failures_ = 0;
    recovery_candidate_.reset();
    has_recovery_attempt_ = false;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), current_scan_frame_id_.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
