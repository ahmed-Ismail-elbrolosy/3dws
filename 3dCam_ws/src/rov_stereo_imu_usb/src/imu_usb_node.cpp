#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>

// Stub IMU node — publishes synthetic IMU data for testing.
// Replace with actual USB HID/libusb reader after Phase 0 feasibility.

class ImuUsbNode : public rclcpp::Node
{
public:
  ImuUsbNode()
  : Node("imu_usb_node")
  {
    declare_parameter("frame_id", "rov_imu_link");
    declare_parameter("publish_rate", 200.0);
    declare_parameter("simulate", true);  // synthetic data for testing

    frame_id_ = get_parameter("frame_id").as_string();
    double rate = get_parameter("publish_rate").as_double();
    simulate_ = get_parameter("simulate").as_bool();

    auto qos = rclcpp::SensorDataQoS();
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/rov/stereo/imu/data_raw", qos);
    mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("/rov/stereo/imu/mag", qos);

    if (simulate_) {
      RCLCPP_WARN(get_logger(), "IMU running in SIMULATION mode — publishing synthetic gravity vector");
      auto period = std::chrono::duration<double>(1.0 / rate);
      timer_ = create_wall_timer(period, std::bind(&ImuUsbNode::publish_simulated, this));
    } else {
      RCLCPP_INFO(get_logger(), "IMU USB mode — attempting to open HID device");
      // TODO: Implement actual USB HID reader after Phase 0
      RCLCPP_ERROR(get_logger(), "Real USB IMU reader not yet implemented. Use simulate:=true");
    }
  }

private:
  void publish_simulated()
  {
    auto stamp = now();

    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = stamp;
    imu_msg.header.frame_id = frame_id_;

    // Simulate gravity on Z axis (camera pointing forward)
    imu_msg.linear_acceleration.x = 0.0;
    imu_msg.linear_acceleration.y = 0.0;
    imu_msg.linear_acceleration.z = 9.81;

    // Zero angular velocity at rest
    imu_msg.angular_velocity.x = 0.0;
    imu_msg.angular_velocity.y = 0.0;
    imu_msg.angular_velocity.z = 0.0;

    // Unknown orientation
    imu_msg.orientation_covariance[0] = -1.0;

    imu_pub_->publish(imu_msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string frame_id_;
  bool simulate_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuUsbNode>());
  rclcpp::shutdown();
  return 0;
}
