#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <cmath>

#include "sensorcapture.hpp"

// ZED Open Capture outputs gyro in deg/s; ROS needs rad/s
static constexpr double DEG_TO_RAD = M_PI / 180.0;
// Magnetometer from ZED is in µT; ROS MagneticField is Tesla
static constexpr double UT_TO_T = 1e-6;

class ImuUsbNode : public rclcpp::Node
{
public:
  ImuUsbNode()
  : Node("imu_usb_node")
  {
    declare_parameter("frame_id", "rov_imu_link");
    declare_parameter("publish_rate", 200.0);
    declare_parameter("simulate", false);

    frame_id_ = get_parameter("frame_id").as_string();
    double rate = get_parameter("publish_rate").as_double();
    simulate_ = get_parameter("simulate").as_bool();

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/rov/stereo/imu/data_raw", qos);
    mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("/rov/stereo/imu/mag", qos);

    if (simulate_) {
      RCLCPP_WARN(get_logger(), "IMU running in SIMULATION mode");
      auto period = std::chrono::duration<double>(1.0 / rate);
      timer_ = create_wall_timer(period, std::bind(&ImuUsbNode::publish_simulated, this));
      return;
    }

    // Real ZED IMU via zed-open-capture
    RCLCPP_INFO(get_logger(), "Initializing ZED IMU via USB HID...");
    sensor_capture_ = std::make_unique<sl_oc::sensors::SensorCapture>();

    std::vector<int> devs = sensor_capture_->getDeviceList();
    if (devs.empty()) {
      RCLCPP_FATAL(get_logger(), "No ZED camera found for IMU! Check USB and udev rules.");
      throw std::runtime_error("No ZED sensor device found");
    }

    if (!sensor_capture_->initializeSensors(devs[0])) {
      RCLCPP_FATAL(get_logger(), "Failed to initialize ZED sensor module (serial: %d)", devs[0]);
      throw std::runtime_error("ZED sensor init failed");
    }

    RCLCPP_INFO(get_logger(), "ZED IMU initialized (serial: %d)", devs[0]);

    auto period = std::chrono::duration<double>(1.0 / rate);
    timer_ = create_wall_timer(period, std::bind(&ImuUsbNode::publish_zed_imu, this));
  }

private:
  void publish_zed_imu()
  {
    // Poll IMU with 5ms timeout
    const sl_oc::sensors::data::Imu imu_data = sensor_capture_->getLastIMUData(5);

    if (imu_data.valid != sl_oc::sensors::data::Imu::NEW_VAL) {
      return;  // no new data yet
    }

    auto stamp = now();

    // Publish IMU
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = stamp;
    imu_msg.header.frame_id = frame_id_;

    // Accelerometer: m/s² (ZED open capture already outputs m/s²)
    imu_msg.linear_acceleration.x = imu_data.aX;
    imu_msg.linear_acceleration.y = imu_data.aY;
    imu_msg.linear_acceleration.z = imu_data.aZ;

    // Gyroscope: convert deg/s → rad/s
    imu_msg.angular_velocity.x = imu_data.gX * DEG_TO_RAD;
    imu_msg.angular_velocity.y = imu_data.gY * DEG_TO_RAD;
    imu_msg.angular_velocity.z = imu_data.gZ * DEG_TO_RAD;

    // Orientation unknown (let madgwick filter compute it)
    imu_msg.orientation_covariance[0] = -1.0;

    imu_pub_->publish(imu_msg);

    // Publish magnetometer if available
    const sl_oc::sensors::data::Magnetometer mag_data =
      sensor_capture_->getLastMagnetometerData(1);

    if (mag_data.valid == sl_oc::sensors::data::Magnetometer::NEW_VAL) {
      sensor_msgs::msg::MagneticField mag_msg;
      mag_msg.header.stamp = stamp;
      mag_msg.header.frame_id = frame_id_;
      // µT → Tesla
      mag_msg.magnetic_field.x = mag_data.mX * UT_TO_T;
      mag_msg.magnetic_field.y = mag_data.mY * UT_TO_T;
      mag_msg.magnetic_field.z = mag_data.mZ * UT_TO_T;
      mag_pub_->publish(mag_msg);
    }

    imu_count_++;
    if (imu_count_ % 1000 == 1) {
      RCLCPP_INFO(get_logger(), "IMU published %lu samples (aZ=%.2f m/s², gZ=%.3f rad/s)",
        imu_count_, imu_data.aZ, imu_data.gZ * DEG_TO_RAD);
    }
  }

  void publish_simulated()
  {
    auto stamp = now();
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = stamp;
    imu_msg.header.frame_id = frame_id_;
    imu_msg.linear_acceleration.z = 9.81;
    imu_msg.orientation_covariance[0] = -1.0;
    imu_pub_->publish(imu_msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string frame_id_;
  bool simulate_;
  std::unique_ptr<sl_oc::sensors::SensorCapture> sensor_capture_;
  uint64_t imu_count_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuUsbNode>());
  rclcpp::shutdown();
  return 0;
}
