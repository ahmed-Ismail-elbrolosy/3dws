#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/imgproc.hpp>

class StereoCameraNode : public rclcpp::Node
{
public:
  StereoCameraNode()
  : Node("stereo_camera_node")
  {
    // Parameters
    declare_parameter("device_path", "/dev/video0");
    declare_parameter("frame_width", 2560);   // Side-by-side HD720
    declare_parameter("frame_height", 720);
    declare_parameter("fps", 30.0);
    declare_parameter("frame_id_left", "rov_left_optical_frame");
    declare_parameter("frame_id_right", "rov_right_optical_frame");
    declare_parameter("camera_info_url_left", "");
    declare_parameter("camera_info_url_right", "");

    device_path_ = get_parameter("device_path").as_string();
    frame_width_ = get_parameter("frame_width").as_int();
    frame_height_ = get_parameter("frame_height").as_int();
    fps_ = get_parameter("fps").as_double();
    frame_id_left_ = get_parameter("frame_id_left").as_string();
    frame_id_right_ = get_parameter("frame_id_right").as_string();

    // Camera info managers
    left_info_mgr_ = std::make_shared<camera_info_manager::CameraInfoManager>(
      this, "left", get_parameter("camera_info_url_left").as_string());
    right_info_mgr_ = std::make_shared<camera_info_manager::CameraInfoManager>(
      this, "right", get_parameter("camera_info_url_right").as_string());

    // Publishers with image_transport
    auto qos = rclcpp::SensorDataQoS();
    left_pub_ = image_transport::create_camera_publisher(this, "/rov/stereo/left/image_raw", qos.get_rmw_qos_profile());
    right_pub_ = image_transport::create_camera_publisher(this, "/rov/stereo/right/image_raw", qos.get_rmw_qos_profile());

    // Open camera by device path
    RCLCPP_INFO(get_logger(), "Opening camera: %s", device_path_.c_str());
    cap_.open(device_path_, cv::CAP_V4L2);
    if (!cap_.isOpened()) {
      RCLCPP_FATAL(get_logger(), "Failed to open camera device: %s", device_path_.c_str());
      throw std::runtime_error("Camera open failed");
    }

    // ZED 2i only supports YUYV — let OpenCV handle the conversion
    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'));
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, frame_width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, frame_height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);

    double actual_w = cap_.get(cv::CAP_PROP_FRAME_WIDTH);
    double actual_h = cap_.get(cv::CAP_PROP_FRAME_HEIGHT);
    double actual_fps = cap_.get(cv::CAP_PROP_FPS);
    RCLCPP_INFO(get_logger(), "Camera opened: %.0fx%.0f @ %.1f FPS (requested %dx%d @ %.1f)",
      actual_w, actual_h, actual_fps, frame_width_, frame_height_, fps_);

    half_width_ = static_cast<int>(actual_w) / 2;
    actual_height_ = static_cast<int>(actual_h);

    // Capture timer at target FPS
    auto period = std::chrono::duration<double>(1.0 / fps_);
    timer_ = create_wall_timer(period, std::bind(&StereoCameraNode::capture_callback, this));

    RCLCPP_INFO(get_logger(), "Stereo camera node started");
  }

private:
  void capture_callback()
  {
    cv::Mat frame;
    if (!cap_.read(frame)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Frame capture failed");
      dropped_frames_++;
      return;
    }

    auto stamp = now();

    // Split side-by-side frame into left and right
    cv::Mat left_frame = frame(cv::Rect(0, 0, half_width_, actual_height_));
    cv::Mat right_frame = frame(cv::Rect(half_width_, 0, half_width_, actual_height_));

    // Build and publish left image + camera_info
    auto left_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", left_frame).toImageMsg();
    left_msg->header.stamp = stamp;
    left_msg->header.frame_id = frame_id_left_;

    auto left_info = left_info_mgr_->getCameraInfo();
    left_info.header = left_msg->header;

    left_pub_.publish(*left_msg, left_info);

    // Build and publish right image + camera_info
    auto right_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", right_frame).toImageMsg();
    right_msg->header.stamp = stamp;
    right_msg->header.frame_id = frame_id_right_;

    auto right_info = right_info_mgr_->getCameraInfo();
    right_info.header = right_msg->header;

    right_pub_.publish(*right_msg, right_info);

    frame_count_++;
    if (frame_count_ % 300 == 0) {
      RCLCPP_INFO(get_logger(), "Published %lu frames (dropped: %lu)", frame_count_, dropped_frames_);
    }
  }

  cv::VideoCapture cap_;
  image_transport::CameraPublisher left_pub_;
  image_transport::CameraPublisher right_pub_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> left_info_mgr_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> right_info_mgr_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string device_path_;
  int frame_width_;
  int frame_height_;
  double fps_;
  std::string frame_id_left_;
  std::string frame_id_right_;
  int half_width_;
  int actual_height_;
  uint64_t frame_count_ = 0;
  uint64_t dropped_frames_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StereoCameraNode>());
  rclcpp::shutdown();
  return 0;
}
