#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <utility>

using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TransformStamped;
using nav_msgs::msg::OccupancyGrid;
using nav_msgs::msg::Path;
using std::string;
using Indices = std::pair<int, int>;
using std::map;
using std::set;

class AStarCalculator : public rclcpp::Node
{
public:
  AStarCalculator() : Node("a_star")
  {
    auto pose_callback = [this](PoseStamped::UniquePtr pose) -> void {
      TransformStamped trans;
      try
      {
        trans = tf_buffer->lookupTransform(fixed_frame, robot_frame, tf2::TimePointZero);
      }
      catch (const tf2::TransformException& ex)
      {
        RCLCPP_WARN(this->get_logger(), "Could not transform %s to %s: %s", robot_frame.c_str(), fixed_frame.c_str(),
                    ex.what());
        return;
      }
      PoseStamped start;
      start.header.frame_id = "map";
      start.header.stamp = now();
      start.pose.position.x = trans.transform.translation.x;
      start.pose.position.y = trans.transform.translation.y;
      start.pose.position.z = trans.transform.translation.z;
      start.pose.orientation = trans.transform.rotation;
      a_star(start, *pose);
    };

    subscription = this->create_subscription<PoseStamped>("/goal_pose", 10, pose_callback);
    auto map_qos = rclcpp::QoS(1).transient_local().reliable();
    dilated_map_subscription = this->create_subscription<OccupancyGrid>(
        "/map_dilated", map_qos, [this](OccupancyGrid::UniquePtr map) { map_dilated = std::move(map); });
    cost_map_subscription = this->create_subscription<OccupancyGrid>(
        "/map_cost", map_qos, [this](OccupancyGrid::UniquePtr map) { map_cost = std::move(map); });
    publisher = this->create_publisher<Path>("/path", 10);
    tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer);
  }

private:
  rclcpp::Subscription<PoseStamped>::SharedPtr subscription;
  rclcpp::Subscription<OccupancyGrid>::SharedPtr dilated_map_subscription;
  rclcpp::Subscription<OccupancyGrid>::SharedPtr cost_map_subscription;
  rclcpp::Publisher<Path>::SharedPtr publisher;
  OccupancyGrid::UniquePtr map_dilated;
  OccupancyGrid::UniquePtr map_cost;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener;
  string fixed_frame = "map";
  string robot_frame = "base_link";
  void a_star(PoseStamped start, PoseStamped end);
  void run_follower(Path path);
  PoseStamped indices_to_point(Indices indices);
  Indices point_to_indices(PoseStamped pose);
  std::vector<Indices> get_neighbors(Indices id);
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AStarCalculator>());
  rclcpp::shutdown();
}

double euclidean_distance(PoseStamped point1, PoseStamped point2)
{
  return std::hypot(point1.pose.position.x - point2.pose.position.x, point1.pose.position.y - point2.pose.position.y);
}

PoseStamped AStarCalculator::indices_to_point(Indices indices)
{
  double resolution = map_dilated->info.resolution;
  PoseStamped pose;
  pose.header.frame_id = fixed_frame;
  pose.header.stamp = now();
  pose.pose.position.x = map_dilated->info.origin.position.x + (indices.first + 0.5) * resolution;
  pose.pose.position.y = map_dilated->info.origin.position.y + (indices.second + 0.5) * resolution;
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = 0.0;
  pose.pose.orientation.w = 1.0;
  return pose;
}

Indices AStarCalculator::point_to_indices(PoseStamped pose)
{
  Indices indices;
  double resolution = map_dilated->info.resolution;
  indices.first = std::floor((pose.pose.position.x - map_dilated->info.origin.position.x) / resolution);
  indices.second = std::floor((pose.pose.position.y - map_dilated->info.origin.position.y) / resolution);
  return indices;
}

std::vector<Indices> AStarCalculator::get_neighbors(Indices id)
{
  std::vector<Indices> neighbors;
  for (int x = -1; x <= 1; x++)
  {
    for (int y = -1; y <= 1; y++)
    {
      if (x == 0 && y == 0)
      {
        continue;
      }

      Indices neigh_ind;
      neigh_ind.first = id.first + x;
      neigh_ind.second = id.second + y;
      int arr_id = (id.second + y) * map_dilated->info.width + (id.first + x);
      if (neigh_ind.first < 0 || neigh_ind.first >= map_dilated->info.width || neigh_ind.second < 0 ||
          neigh_ind.second >= map_dilated->info.height)
      {
        continue;
      }
      if (map_dilated->data[arr_id] >= 0 && map_dilated->data[arr_id] < 65)
      {
        neighbors.push_back(neigh_ind);
      }
    }
  }
  return neighbors;
}

void AStarCalculator::a_star(PoseStamped start, PoseStamped end)
{
  Indices start_id = point_to_indices(start);
  Indices end_id = point_to_indices(end);
  set<Indices> visited;
  map<Indices, double> g_cost;
  map<Indices, Indices> parent;
  g_cost[start_id] = 0.0;
  set<std::pair<double, Indices>> f_cost;
  f_cost.insert({ euclidean_distance(start, end), start_id });
  bool path_found = false;

  while (!f_cost.empty())
  {
    auto [_, current_node] = f_cost.extract(f_cost.begin()).value();
    if (current_node == end_id)
    {
      path_found = true;
      break;
    }
    if (visited.find(current_node) != visited.end())
    {
      continue;
    }
    visited.insert(current_node);

    for (Indices neigh_id : get_neighbors(current_node))
    {
      if (visited.find(neigh_id) != visited.end())
      {
        continue;
      }
      PoseStamped curr_pose = indices_to_point(current_node);
      PoseStamped neigh_pose = indices_to_point(neigh_id);
      double temp_g = g_cost[current_node] + euclidean_distance(curr_pose, neigh_pose);
      if (g_cost.find(neigh_id) == g_cost.end() || temp_g < g_cost[neigh_id])
      {
        parent[neigh_id] = current_node;
        g_cost[neigh_id] = temp_g;
        f_cost.insert({ g_cost[neigh_id] + euclidean_distance(neigh_pose, end), neigh_id });
      }
    }
  }

  Path calculated_path;
  calculated_path.header.frame_id = "map";
  calculated_path.header.stamp = now();
  if (path_found)
  {
    Indices curr_id = end_id;
    calculated_path.poses.insert(calculated_path.poses.begin(), indices_to_point(curr_id));
    while (curr_id != start_id)
    {
      curr_id = parent[curr_id];
      calculated_path.poses.insert(calculated_path.poses.begin(), indices_to_point(curr_id));
    }
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "Could not find path");
  }
  publisher->publish(calculated_path);
}