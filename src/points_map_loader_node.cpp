#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tf2_ros/static_transform_broadcaster.h>

#include <memory>
#include <stdexcept>
#include <string>

class PointsMapLoader : public rclcpp::Node
{
  using PointType = pcl::PointXYZ;
  using PointCloud = pcl::PointCloud<PointType>;

public:
  explicit PointsMapLoader(const rclcpp::NodeOptions & options)
  : Node("points_map_loader", options)
  {
    map_path_ = this->declare_parameter("map_path", "points_map.pcd");
    use_downsample_ = this->declare_parameter("use_downsample", false);
    leaf_size_ = this->declare_parameter("leaf_size", 0.2);

    static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    points_map_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "points_map", rclcpp::QoS{1}.transient_local().keep_last(1));

    auto points_map_msg = loadPCD(map_path_);
    points_map_publisher_->publish(points_map_msg);
  }
  ~PointsMapLoader() = default;

private:
  sensor_msgs::msg::PointCloud2 loadPCD(const std::string & map_path)
  {
    auto pcd = std::make_shared<PointCloud>();
    if (pcl::io::loadPCDFile(map_path, *pcd) == -1) {
      RCLCPP_ERROR(get_logger(), "map file '%s' not found.", map_path.c_str());
      throw std::runtime_error("failed to load PCD: " + map_path);
    }
    if (pcd->points.empty()) {
      RCLCPP_ERROR(get_logger(), "map file '%s' is empty.", map_path.c_str());
      throw std::runtime_error("PCD is empty: " + map_path);
    }

    if (use_downsample_) {
      auto filtered = std::make_shared<PointCloud>();
      pcl::VoxelGrid<PointType> voxel_grid;
      voxel_grid.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
      voxel_grid.setInputCloud(pcd);
      voxel_grid.filter(*filtered);
      pcd = filtered;

      if (pcd->points.empty()) {
        RCLCPP_ERROR(get_logger(), "downsampled map is empty (leaf_size=%f too large?)", leaf_size_);
        throw std::runtime_error("downsampled PCD is empty");
      }
    }

    geometry_msgs::msg::Vector3 centroid;
    for (const auto & p : pcd->points) {
      centroid.x += p.x;
      centroid.y += p.y;
      centroid.z += p.z;
    }
    const auto n = static_cast<double>(pcd->points.size());
    centroid.x /= n;
    centroid.y /= n;
    centroid.z /= n;
    publishMapTF(centroid);

    sensor_msgs::msg::PointCloud2 points_map_msg;
    pcl::toROSMsg(*pcd, points_map_msg);
    points_map_msg.header.frame_id = "map";
    return points_map_msg;
  }

  void publishMapTF(const geometry_msgs::msg::Vector3 & vec)
  {
    geometry_msgs::msg::TransformStamped map_transform;

    map_transform.header.stamp = this->now();
    map_transform.header.frame_id = "map";
    map_transform.child_frame_id = "world";
    map_transform.transform.translation.x = vec.x;
    map_transform.transform.translation.y = vec.y;
    map_transform.transform.translation.z = vec.z;
    map_transform.transform.rotation.w = 1.0;

    static_broadcaster_->sendTransform(map_transform);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_map_publisher_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;

  std::string map_path_;
  bool use_downsample_;
  double leaf_size_;
};

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(PointsMapLoader)
