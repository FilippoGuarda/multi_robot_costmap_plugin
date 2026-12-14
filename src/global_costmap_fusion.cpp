// Copyright 2025 Filippo Guarda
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

#include "multi_robot_costmap_plugin/global_costmap_fusion.hpp"
#include <chrono>
#include <functional>
#include <memory>
#include <cmath>
#include <algorithm>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>

using namespace std::chrono_literals;

namespace multi_robot_costmap_plugin
{

GlobalCostmapFusion::GlobalCostmapFusion(const rclcpp::NodeOptions & options)
: Node("global_costmap_fusion", options)
{
  // Declare and get basic parameters
  this->declare_parameter("robot_ids", std::vector<std::string>{"robot1", "robot2"});
  this->declare_parameter("robot_radius", 0.35);
  this->declare_parameter("exclusion_buffer", 0.1);
  this->declare_parameter("update_frequency", 10.0);
  this->declare_parameter("robot_timeout", 5.0);
  this->declare_parameter("global_frame", "map");
  this->declare_parameter("scan_topic", "scan");
  this->declare_parameter("map_topic", "map");
  this->declare_parameter("map_service", "map_server/map");
  this->declare_parameter("base_frame_suffix", "_base_link");
  // Lidar maximum range in meters. Readings that are inf or at/beyond this range
  // are treated as "no detection" (free space up to the max range).
  // Set to 0.0 (or negative) to use the range_max reported in the LaserScan message.
  // The effective range is never larger than the scan's own range_max.
  this->declare_parameter("lidar_max_range", 0.0);
  // Maximum time (s) to wait for the robot transform at the scan timestamp.
  // If it is not available in time, the latest transform is used instead.
  this->declare_parameter("transform_tolerance", 0.1);
  
  // Memory management parameters for persistent obstacles
  this->declare_parameter("obstacle_decay_time", 30.0);
  this->declare_parameter("max_obstacle_age", 300.0);
  this->declare_parameter("min_detection_count", 2);
  this->declare_parameter("enable_memory_cleanup", true);
  this->declare_parameter("cleanup_period", 15.0);

  // Retrieve parameters
  robot_ids_ = this->get_parameter("robot_ids").as_string_array();
  robot_radius_ = this->get_parameter("robot_radius").as_double();
  exclusion_buffer_ = this->get_parameter("exclusion_buffer").as_double();
  update_frequency_ = this->get_parameter("update_frequency").as_double();
  robot_timeout_ = this->get_parameter("robot_timeout").as_double();
  global_frame_ = this->get_parameter("global_frame").as_string();
  scan_topic_ = this->get_parameter("scan_topic").as_string();
  map_topic_ = this->get_parameter("map_topic").as_string();
  map_service_ = this->get_parameter("map_service").as_string();
  base_frame_suffix_ = this->get_parameter("base_frame_suffix").as_string();
  lidar_max_range_ = this->get_parameter("lidar_max_range").as_double();
  transform_tolerance_ = this->get_parameter("transform_tolerance").as_double();
  
  obstacle_decay_time_ = this->get_parameter("obstacle_decay_time").as_double();
  max_obstacle_age_ = this->get_parameter("max_obstacle_age").as_double();
  min_detection_count_ = this->get_parameter("min_detection_count").as_int();
  enable_memory_cleanup_ = this->get_parameter("enable_memory_cleanup").as_bool();
  cleanup_period_ = this->get_parameter("cleanup_period").as_double();

  // Initialize TF system
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Initialize state
  map_initialized_ = false;

  // Create publisher for shared obstacle grid
  grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "shared_obstacles", rclcpp::QoS(1).reliable());

  // Create periodic timers on the node clock (not wall clock), so that periods
  // follow simulated time when use_sim_time is true
  transform_update_timer_ = rclcpp::create_timer(
    this, this->get_clock(), rclcpp::Duration::from_seconds(0.1),
    [this]() {
      try {
        this->updateRobotTransforms();
      } catch (const std::runtime_error& e) {
        RCLCPP_DEBUG(this->get_logger(), "Transform update error: %s", e.what());
      }
    });

  publish_timer_ = rclcpp::create_timer(
    this, this->get_clock(), rclcpp::Duration::from_seconds(1.0 / update_frequency_),
    [this]() {
      try {
        this->publishSharedObstacles();
      } catch (const std::runtime_error& e) {
        RCLCPP_DEBUG(this->get_logger(), "Publish error: %s", e.what());
      }
    });

  activity_check_timer_ = rclcpp::create_timer(
    this, this->get_clock(), rclcpp::Duration::from_seconds(3.0),  // 3-second delay to avoid startup race
    [this]() {
      try {
        this->checkRobotActivity();
      } catch (const std::runtime_error& e) {
        RCLCPP_DEBUG(this->get_logger(), "Activity check error: %s", e.what());
      }
    });

  if (enable_memory_cleanup_) {
    memory_cleanup_timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration::from_seconds(cleanup_period_),
      [this]() {
        try {
          this->cleanupOldObstacles();
        } catch (const std::runtime_error& e) {
          RCLCPP_DEBUG(this->get_logger(), "Cleanup error: %s", e.what());
        }
      });
  }

  // Setup robot info and initialize from map
  setupRobotInfo();
  initializeFromMap();

  RCLCPP_INFO(this->get_logger(), 
              "Global Costmap Fusion initialized with persistent memory for %zu robots", 
              robot_ids_.size());
}

GlobalCostmapFusion::~GlobalCostmapFusion()
{
}

void GlobalCostmapFusion::setupRobotInfo()
{
  std::lock_guard<std::mutex> lock(robot_info_mutex_);
  
  for (const auto& robot_id : robot_ids_) {
    RobotInfo info;
    info.active = false;
    info.base_frame = robot_id + base_frame_suffix_;
    info.last_update = this->get_clock()->now(); 
    robot_info_[robot_id] = info;

    // Create laser scan subscriber for each robot
    std::string full_scan_topic = "/" + robot_id + "/" + scan_topic_;
    scan_subs_[robot_id] = this->create_subscription<sensor_msgs::msg::LaserScan>(
      full_scan_topic, rclcpp::QoS(10), 
      [this, robot_id](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        this->processLaserScan(msg, robot_id);
      });
      
    RCLCPP_INFO(this->get_logger(), "Subscribed to %s for robot %s", 
                full_scan_topic.c_str(), robot_id.c_str());
  }
}

void GlobalCostmapFusion::initializeFromMap()
{
  // Subscribe to map topic
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_, rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&GlobalCostmapFusion::mapCallback, this, std::placeholders::_1));
  
  // Also try to get map from service as fallback
  requestMapFromService();
}

void GlobalCostmapFusion::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!map_initialized_) {
    RCLCPP_INFO(this->get_logger(), "Received map, initializing persistent obstacle memory");
    
    // Store map parameters
    grid_resolution_ = msg->info.resolution;
    grid_width_ = msg->info.width * grid_resolution_;
    grid_height_ = msg->info.height * grid_resolution_;
    grid_origin_ = msg->info.origin;
    
    map_initialized_ = true;
    
    // Initialize the persistent obstacle memory
    initializeObstacleMemory();
    
    RCLCPP_INFO(this->get_logger(), 
                "Map initialized: %dx%d cells (%.2fm x %.2fm) at %.3fm resolution", 
                msg->info.width, msg->info.height, grid_width_, grid_height_, grid_resolution_);
  }
}

void GlobalCostmapFusion::requestMapFromService()
{
  map_client_ = this->create_client<nav_msgs::srv::GetMap>(map_service_);
  
  if (!map_client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_WARN(this->get_logger(), "Map service %s not available, relying on topic", map_service_.c_str());
    return;
  }

  auto request = std::make_shared<nav_msgs::srv::GetMap::Request>();
  auto future = map_client_->async_send_request(request);
  
  if (future.wait_for(std::chrono::seconds(5)) == std::future_status::ready) {
    auto response = future.get();
    auto& map = response->map;
    
    grid_resolution_ = map.info.resolution;
    grid_width_ = map.info.width * grid_resolution_;
    grid_height_ = map.info.height * grid_resolution_;
    grid_origin_ = map.info.origin;

    map_initialized_ = true;
    initializeObstacleMemory();
    
    RCLCPP_INFO(this->get_logger(), "Retrieved map from service and initialized memory");
  } else {
    RCLCPP_WARN(this->get_logger(), "Failed to get map from service, waiting for topic");
  }
}

void GlobalCostmapFusion::initializeObstacleMemory()
{
  if (!map_initialized_) {
    RCLCPP_WARN(this->get_logger(), "Cannot initialize obstacle memory: map not ready");
    return;
  }

  if (obstacle_memory_.initialized) {
    RCLCPP_INFO(this->get_logger(), "Obstacle memory already initialized");
    return;
  }

  std::lock_guard<std::mutex> lock(obstacle_memory_.memory_mutex);

  try {
    // Calculate grid dimensions from map parameters
    int grid_width_cells = static_cast<int>(grid_width_ / grid_resolution_);
    int grid_height_cells = static_cast<int>(grid_height_ / grid_resolution_);

    // Initialize OpenCV matrices for persistent memory
    obstacle_memory_.obstacle_grid = cv::Mat::zeros(grid_height_cells, grid_width_cells, CV_8UC1);
    obstacle_memory_.timestamp_grid = cv::Mat::zeros(grid_height_cells, grid_width_cells, CV_64FC1);
    obstacle_memory_.confidence_grid = cv::Mat::zeros(grid_height_cells, grid_width_cells, CV_32FC1);
    obstacle_memory_.occupied_cells.clear();

    obstacle_memory_.initialized = true;

    RCLCPP_INFO(this->get_logger(), 
                "Persistent obstacle memory initialized: %dx%d cells (%.2f x %.2f m) at %.3fm resolution",
                grid_width_cells, grid_height_cells, 
                grid_width_, grid_height_, grid_resolution_);

  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize obstacle memory: %s", e.what());
    obstacle_memory_.initialized = false;
  }
}

void GlobalCostmapFusion::processLaserScan(const sensor_msgs::msg::LaserScan::SharedPtr scan,
                                           const std::string& robot_id)
{
  if (!map_initialized_ || !obstacle_memory_.initialized) return;

  // 1. GET TRANSFORM
  // Use the robot pose at the scan timestamp, so rotations don't smear obstacles
  geometry_msgs::msg::TransformStamped robot_transform;
  if (!getScanTransform(robot_id, scan->header.stamp, robot_transform)) return;
  // 2. PRE-CALCULATE MATH
  double tx = robot_transform.transform.translation.x;
  double ty = robot_transform.transform.translation.y;

  // CORRECTED YAW EXTRACTION
  tf2::Quaternion q(
    robot_transform.transform.rotation.x,
    robot_transform.transform.rotation.y,
    robot_transform.transform.rotation.z,
    robot_transform.transform.rotation.w
  );
  
  // Convert quaternion to RPY matrix to extract yaw safely
  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);

  double c_yaw = cos(yaw);
  double s_yaw = sin(yaw);

  geometry_msgs::msg::Point robot_pos;
  robot_pos.x = tx;
  robot_pos.y = ty;
  robot_pos.z = 0.0;

  std::vector<geometry_msgs::msg::Point> obstacles;
  std::vector<geometry_msgs::msg::Point> hit_endpoints;
  std::vector<geometry_msgs::msg::Point> free_endpoints;
  
  size_t num_ranges = scan->ranges.size();
  obstacles.reserve(num_ranges);
  // We reserve less for hit endpoints because we will downsample them
  hit_endpoints.reserve(num_ranges / 3 + 1);
  free_endpoints.reserve(num_ranges);

  // Effective maximum range: configured lidar range (never beyond the scan's own
  // range_max, readings past it are invalid), or the one reported by the scan
  double max_range = (lidar_max_range_ > 0.0) ?
    std::min(lidar_max_range_, static_cast<double>(scan->range_max)) : scan->range_max;
  double free_range = max_range - 0.01;

  // 3. OPTIMIZED LOOP
  for (size_t i = 0; i < num_ranges; ++i) {
    double range = scan->ranges[i];
    bool is_obstacle = true;

    // Two "no detection" cases: infinite reading and reading at/beyond max range.
    // Both mean the beam hit nothing, so the whole ray up to max range is free.
    if (std::isinf(range)) {
      range = free_range;
      is_obstacle = false;
    } 
    else if (std::isnan(range)) {
      continue;
    }
    else if (range >= max_range * 0.99) {
      range = free_range;
      is_obstacle = false;
    }
    else if (range < scan->range_min) {
      continue;
    }

    // Calculate scan angle
    double angle = scan->angle_min + i * scan->angle_increment;
    
    // OPTIMIZATION: Manual Rotation & Translation
    // Convert polar (range, angle) to Cartesian (local_x, local_y)
    double lx = range * cos(angle);
    double ly = range * sin(angle);

    // Apply rotation and translation manually (2D transformation)
    // x' = x*cos(theta) - y*sin(theta) + tx
    // y' = x*sin(theta) + y*cos(theta) + ty
    double wx = (lx * c_yaw - ly * s_yaw) + tx;
    double wy = (lx * s_yaw + ly * c_yaw) + ty;

    geometry_msgs::msg::Point world_point;
    world_point.x = wx;
    world_point.y = wy;
    world_point.z = 0.0;

    if (!is_obstacle) {
      // No-detection rays are always traced (no downsampling): they are the only
      // source of clearing in empty areas, and at long range skipped beams leave
      // gaps wider than a cell where stale obstacles would survive.
      free_endpoints.push_back(world_point);
      continue;
    }

    // Simple distance check is faster than calling isRobotLocation immediately
    // Only do the expensive check if it matters
    double dx = wx - tx;
    double dy = wy - ty;
    // Squared distance check avoids sqrt()
    if ((dx*dx + dy*dy) > (robot_radius_ * robot_radius_)) {
        obstacles.push_back(world_point);
    }

    // 4. RAYTRACE DOWNSAMPLING
    // Ray-tracing is expensive (Bresenham algorithm). 
    // We don't need to clear space for *every* single degree.
    // Skipping 2 or 3 beams (downsampling) still clears the area effectively
    // but reduces ray-tracing cost by 66%.
    if (i % 3 == 0 || i == num_ranges - 1) {
      hit_endpoints.push_back(world_point);
    }
  }

  updateObstacleMemory(obstacles, robot_pos);
  rayTraceClearance(robot_pos, hit_endpoints, false);
  rayTraceClearance(robot_pos, free_endpoints, true);
}

geometry_msgs::msg::Point GlobalCostmapFusion::convertScanPointToWorld(
  const sensor_msgs::msg::LaserScan::SharedPtr scan,
  size_t point_index,
  const geometry_msgs::msg::TransformStamped& robot_transform)
{
  double angle = scan->angle_min + point_index * scan->angle_increment;
  double range = scan->ranges[point_index];

  // Clamp range to maximum if needed
  if (range > scan->range_max) {
    range = scan->range_max;
  }

  // Convert to scan frame coordinates
  geometry_msgs::msg::PointStamped local_point;
  local_point.header.frame_id = scan->header.frame_id;
  local_point.point.x = range * cos(angle);
  local_point.point.y = range * sin(angle);
  local_point.point.z = 0.0;

  // Transform to world frame
  geometry_msgs::msg::PointStamped world_point;
  tf2::doTransform(local_point, world_point, robot_transform);

  return world_point.point;
}

bool GlobalCostmapFusion::getScanTransform(const std::string& robot_id,
                                           const rclcpp::Time& stamp,
                                           geometry_msgs::msg::TransformStamped& transform)
{
  try {
    // Waits up to transform_tolerance for TF to catch up with the scan stamp.
    // The TF listener runs on its own thread, so the buffer keeps filling meanwhile.
    transform = tf_buffer_->lookupTransform(
      global_frame_, robot_id + base_frame_suffix_, stamp,
      rclcpp::Duration::from_seconds(transform_tolerance_));
    return true;
  } catch (const tf2::TransformException& ex) {
    // Fall back to the latest transform rather than dropping the scan
    RCLCPP_DEBUG(this->get_logger(),
                 "No transform at scan time for %s, using latest: %s",
                 robot_id.c_str(), ex.what());
    return getRobotTransform(robot_id, transform);
  }
}

bool GlobalCostmapFusion::getRobotTransform(const std::string& robot_id, 
                                            geometry_msgs::msg::TransformStamped& transform)
{
  try {
    transform = tf_buffer_->lookupTransform(
      global_frame_, robot_id + base_frame_suffix_, tf2::TimePointZero);
    return true;
  } catch (const tf2::TransformException& ex) {
    static std::map<std::string, int> error_count;
    error_count[robot_id]++;
    
    if (error_count[robot_id] % 10 == 1) {
      RCLCPP_WARN(this->get_logger(), "Transform failed for %s (attempt %d): %s", 
                  robot_id.c_str(), error_count[robot_id], ex.what());
    }
    return false;
  }
}

bool GlobalCostmapFusion::isRobotLocation(const geometry_msgs::msg::Point& point)
{
  std::lock_guard<std::mutex> lock(robot_info_mutex_);
  
  for (const auto& [robot_id, info] : robot_info_) {
    if (!info.active) continue;
    
    double dx = point.x - info.transform.transform.translation.x;
    double dy = point.y - info.transform.transform.translation.y;
    double distance = sqrt(dx*dx + dy*dy);
    
    if (distance < robot_radius_ + exclusion_buffer_) {
      return true;
    }
  }
  return false;
}

void GlobalCostmapFusion::updateObstacleMemory(const std::vector<geometry_msgs::msg::Point>& obstacles, 
                                               const geometry_msgs::msg::Point& robot_pos)
{
  if (!obstacle_memory_.initialized) return;
  
  std::lock_guard<std::mutex> lock(obstacle_memory_.memory_mutex);
  
  double current_time = this->get_clock()->now().seconds();
  
  // Add new obstacles to persistent memory
  for (const auto& obstacle : obstacles) {
    cv::Point2i grid_point = worldToGrid(obstacle);
    
    if (grid_point.x >= 0 && grid_point.x < obstacle_memory_.obstacle_grid.cols &&
        grid_point.y >= 0 && grid_point.y < obstacle_memory_.obstacle_grid.rows) {
      
      // Increment confidence for this detection
      float& confidence = obstacle_memory_.confidence_grid.at<float>(grid_point.y, grid_point.x);
      confidence += 1.0f;
      
      // Update last seen timestamp
      obstacle_memory_.timestamp_grid.at<double>(grid_point.y, grid_point.x) = current_time;
      
      // Mark as occupied if confidence threshold is met
      if (confidence >= min_detection_count_) {
        obstacle_memory_.obstacle_grid.at<uint8_t>(grid_point.y, grid_point.x) = 100;
        obstacle_memory_.occupied_cells.insert(
          grid_point.y * obstacle_memory_.obstacle_grid.cols + grid_point.x);
      }
    }
  }
}

void GlobalCostmapFusion::rayTraceClearance(const geometry_msgs::msg::Point& robot_pos, 
                                            const std::vector<geometry_msgs::msg::Point>& endpoints,
                                            bool clear_endpoint)
{
  if (!obstacle_memory_.initialized) return;
  
  std::lock_guard<std::mutex> lock(obstacle_memory_.memory_mutex);
  
  cv::Point2i robot_grid = worldToGrid(robot_pos);
  
  // For each laser ray endpoint
  for (const auto& endpoint : endpoints) {
    cv::Point2i end_grid = worldToGrid(endpoint);
    
    // Get all points along the ray using Bresenham's algorithm
    std::vector<cv::Point2i> ray_points;
    rayTraceLine(robot_grid, end_grid, ray_points);
    
    // Clear obstacles along the ray. The endpoint is kept for real hits and
    // cleared for no-detection rays (nothing was seen there either).
    size_t num_points = clear_endpoint ? ray_points.size() : ray_points.size() - 1;
    for (size_t i = 0; i < num_points; ++i) {
      const auto& point = ray_points[i];
      
      // Check bounds
      if (point.x >= 0 && point.x < obstacle_memory_.obstacle_grid.cols &&
          point.y >= 0 && point.y < obstacle_memory_.obstacle_grid.rows) {
        
        // Only clear cells that were previously marked as obstacles
        if (obstacle_memory_.obstacle_grid.at<uint8_t>(point.y, point.x) > 0) {
          obstacle_memory_.obstacle_grid.at<uint8_t>(point.y, point.x) = 0;
          obstacle_memory_.confidence_grid.at<float>(point.y, point.x) = 0.0f;
          obstacle_memory_.occupied_cells.erase(
            point.y * obstacle_memory_.obstacle_grid.cols + point.x);
          // Don't reset timestamp - keep for decay tracking
        }
      }
    }
  }
}

void GlobalCostmapFusion::rayTraceLine(const cv::Point2i& start, const cv::Point2i& end, 
                                       std::vector<cv::Point2i>& line_points) const
{
  line_points.clear();
  
  // Bresenham's line algorithm for efficient ray tracing
  int x0 = start.x, y0 = start.y;
  int x1 = end.x, y1 = end.y;
  
  int dx = abs(x1 - x0);
  int dy = abs(y1 - y0);
  int sx = (x0 < x1) ? 1 : -1;
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;
  
  int x = x0, y = y0;
  
  while (true) {
    line_points.emplace_back(x, y);
    
    if (x == x1 && y == y1) break;
    
    int e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x += sx;
    }
    if (e2 < dx) {
      err += dx;
      y += sy;
    }
  }
}

cv::Point2i GlobalCostmapFusion::worldToGrid(const geometry_msgs::msg::Point& world_point) const
{
  int grid_x = static_cast<int>((world_point.x - grid_origin_.position.x) / grid_resolution_);
  int grid_y = static_cast<int>((world_point.y - grid_origin_.position.y) / grid_resolution_);
  return cv::Point2i(grid_x, grid_y);
}

geometry_msgs::msg::Point GlobalCostmapFusion::gridToWorld(const cv::Point2i& grid_point) const
{
  geometry_msgs::msg::Point world_point;
  world_point.x = grid_origin_.position.x + grid_point.x * grid_resolution_;
  world_point.y = grid_origin_.position.y + grid_point.y * grid_resolution_;
  world_point.z = 0.0;
  return world_point;
}

void GlobalCostmapFusion::updateRobotTransforms()
{
  std::lock_guard<std::mutex> lock(robot_info_mutex_);
  
  for (auto& [robot_id, info] : robot_info_) {
    geometry_msgs::msg::TransformStamped tf;
    if (getRobotTransform(robot_id, tf)) {
      info.transform = tf;
      info.last_update = this->get_clock()->now();
      info.active = true;
    }
  }
}

void GlobalCostmapFusion::checkRobotActivity()
{
  std::lock_guard<std::mutex> lock(robot_info_mutex_);
  
  if (robot_info_.empty()) {
    return;
  }
  
  try {
    int64_t current_ns = this->get_clock()->now().nanoseconds();
    int64_t timeout_ns = static_cast<int64_t>(robot_timeout_ * 1e9); // Convert seconds to nanoseconds
    
    for (auto& [robot_id, info] : robot_info_) {
      if (info.active) {
        int64_t time_diff_ns = current_ns - info.last_update.nanoseconds();
        
        if (time_diff_ns > timeout_ns) {
          info.active = false;
          RCLCPP_WARN(this->get_logger(), "Robot %s marked as inactive due to timeout", robot_id.c_str());
        }
      }
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Activity check failed: %s", e.what());
  }
}

void GlobalCostmapFusion::cleanupOldObstacles()
{
  if (!obstacle_memory_.initialized) return;
  
  std::lock_guard<std::mutex> lock(obstacle_memory_.memory_mutex);
  
  double current_time = this->get_clock()->now().seconds();
  int cleaned_count = 0;
  
  // Apply aging only to occupied cells (tracked incrementally), so the cost
  // scales with the number of obstacles instead of the map area
  const int cols = obstacle_memory_.obstacle_grid.cols;
  auto& occupied = obstacle_memory_.occupied_cells;
  for (auto it = occupied.begin(); it != occupied.end(); ) {
    int x = *it % cols;
    int y = *it / cols;
    bool remove = false;

    double last_seen = obstacle_memory_.timestamp_grid.at<double>(y, x);
    double age = current_time - last_seen;

    if (age > max_obstacle_age_) {
      // Remove very old obstacles
      obstacle_memory_.obstacle_grid.at<uint8_t>(y, x) = 0;
      obstacle_memory_.confidence_grid.at<float>(y, x) = 0.0f;
      obstacle_memory_.timestamp_grid.at<double>(y, x) = 0.0;
      remove = true;
    } else if (age > obstacle_decay_time_) {
      // Apply gradual decay
      float decay_factor = 1.0f - (age - obstacle_decay_time_) / (max_obstacle_age_ - obstacle_decay_time_);
      float current_confidence = obstacle_memory_.confidence_grid.at<float>(y, x);
      float new_confidence = current_confidence * decay_factor;

      if (new_confidence < min_detection_count_) {
        obstacle_memory_.obstacle_grid.at<uint8_t>(y, x) = 0;
        obstacle_memory_.confidence_grid.at<float>(y, x) = 0.0f;
        remove = true;
      } else {
        obstacle_memory_.confidence_grid.at<float>(y, x) = new_confidence;
      }
    }

    if (remove) {
      it = occupied.erase(it);
      cleaned_count++;
    } else {
      ++it;
    }
  }
  
  if (cleaned_count > 0) {
    RCLCPP_DEBUG(this->get_logger(), "Cleaned up %d old obstacles from memory", cleaned_count);
  }
}

void GlobalCostmapFusion::publishSharedObstacles()
{
  if (!map_initialized_ || !obstacle_memory_.initialized) return;

  std::lock_guard<std::mutex> lock(obstacle_memory_.memory_mutex);

  nav_msgs::msg::OccupancyGrid grid;
  grid.header.stamp = this->get_clock()->now();
  grid.header.frame_id = global_frame_;
  grid.info.resolution = grid_resolution_;
  grid.info.width = obstacle_memory_.obstacle_grid.cols;
  grid.info.height = obstacle_memory_.obstacle_grid.rows;
  grid.info.origin = grid_origin_;

  size_t data_size = grid.info.width * grid.info.height;
  grid.data.resize(data_size);

  if (obstacle_memory_.obstacle_grid.isContinuous()) {
    std::memcpy(grid.data.data(), obstacle_memory_.obstacle_grid.data, data_size);
  } else {
    // Fallback for non-continuous memory
    for (int y = 0; y < obstacle_memory_.obstacle_grid.rows; ++y) {
      const uint8_t* row_ptr = obstacle_memory_.obstacle_grid.ptr<uint8_t>(y);
      std::copy(row_ptr, row_ptr + obstacle_memory_.obstacle_grid.cols, 
                grid.data.begin() + y * grid.info.width);
    }
  }
  
  // Mark robot footprints as free space
  {
    std::lock_guard<std::mutex> robot_lock(robot_info_mutex_);
    for (const auto& [robot_id, info] : robot_info_) {
      if (info.active) {
        markRobotFootprint(grid, 
                          info.transform.transform.translation.x,
                          info.transform.transform.translation.y);
      }
    }
  }
  
  grid_pub_->publish(grid);
}

void GlobalCostmapFusion::markRobotFootprint(nav_msgs::msg::OccupancyGrid& grid, 
                                             double robot_x, double robot_y)
{
  geometry_msgs::msg::Point robot_point;
  robot_point.x = robot_x;
  robot_point.y = robot_y;
  
  cv::Point2i robot_grid = worldToGrid(robot_point);
  int radius_cells = static_cast<int>((robot_radius_ + exclusion_buffer_) / grid_resolution_) + 1;
  
  // Clear circular area around robot
  for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
    for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
      int grid_x = robot_grid.x + dx;
      int grid_y = robot_grid.y + dy;
      
      if (grid_x >= 0 && grid_x < static_cast<int>(grid.info.width) &&
          grid_y >= 0 && grid_y < static_cast<int>(grid.info.height)) {
        
        double distance = sqrt(dx*dx + dy*dy) * grid_resolution_;
        if (distance <= robot_radius_ + exclusion_buffer_) {
          int index = grid_y * grid.info.width + grid_x;
          grid.data[index] = 0;  // Mark as free
        }
      }
    }
  }
}

} // namespace multi_robot_costmap_plugin
