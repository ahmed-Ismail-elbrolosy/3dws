#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>

class CloudFilterNode : public rclcpp::Node
{
public:
  CloudFilterNode()
  : Node("cloud_filter_node")
  {
    declare_parameter("voxel_size", 0.01);
    declare_parameter("sor_mean_k", 50);
    declare_parameter("sor_stddev_thresh", 1.0);

    voxel_size_ = get_parameter("voxel_size").as_double();
    sor_mean_k_ = get_parameter("sor_mean_k").as_int();
    sor_stddev_ = get_parameter("sor_stddev_thresh").as_double();

    auto qos = rclcpp::SensorDataQoS();
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/rov/stereo/rtabmap/cloud_map", qos,
      std::bind(&CloudFilterNode::cloud_callback, this, std::placeholders::_1));

    filtered_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/rov/stereo/cloud_filtered", qos);

    RCLCPP_INFO(get_logger(), "Cloud filter node started (voxel=%.3f, SOR k=%d, std=%.1f)",
      voxel_size_, sor_mean_k_, sor_stddev_);
  }

private:
  void cloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
  {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(*msg, *cloud);

    if (cloud->empty()) return;

    // Voxel grid downsampling
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr voxeled(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::VoxelGrid<pcl::PointXYZRGB> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    vg.filter(*voxeled);

    // Statistical outlier removal
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
    sor.setInputCloud(voxeled);
    sor.setMeanK(sor_mean_k_);
    sor.setStddevMulThresh(sor_stddev_);
    sor.filter(*filtered);

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*filtered, output);
    output.header = msg->header;
    filtered_pub_->publish(output);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
      "Filtered cloud: %zu -> %zu -> %zu points",
      cloud->size(), voxeled->size(), filtered->size());
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_pub_;
  double voxel_size_;
  int sor_mean_k_;
  double sor_stddev_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudFilterNode>());
  rclcpp::shutdown();
  return 0;
}
