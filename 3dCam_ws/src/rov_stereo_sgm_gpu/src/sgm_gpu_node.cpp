#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <limits>
#include <mutex>

#ifdef HAVE_CUDA_STEREO
#include <opencv2/cudastereo.hpp>
#include <opencv2/cudaimgproc.hpp>
#include <opencv2/cudawarping.hpp>
#endif

class SgmGpuNode : public rclcpp::Node
{
public:
  SgmGpuNode()
  : Node("sgm_gpu_node")
  {
    declare_parameter("num_disparities", 128);
    declare_parameter("block_size", 5);
    declare_parameter("p1", 10);
    declare_parameter("p2", 120);
    declare_parameter("min_disparity", 0);
    declare_parameter("uniqueness_ratio", 5);

    num_disparities_ = get_parameter("num_disparities").as_int();
    block_size_ = get_parameter("block_size").as_int();
    p1_ = get_parameter("p1").as_int();
    p2_ = get_parameter("p2").as_int();

    // Publishers
    auto qos = rclcpp::SensorDataQoS();
    left_rect_pub_ = image_transport::create_publisher(this, "/rov/stereo/left/image_rect", qos.get_rmw_qos_profile());
    right_rect_pub_ = image_transport::create_publisher(this, "/rov/stereo/right/image_rect", qos.get_rmw_qos_profile());
    disparity_pub_ = create_publisher<stereo_msgs::msg::DisparityImage>("/rov/stereo/disparity", qos);
    colorized_pub_ = create_publisher<sensor_msgs::msg::Image>("/rov/stereo/disparity/colorized", qos);
    depth_pub_ = create_publisher<sensor_msgs::msg::Image>("/rov/stereo/depth", qos);
    left_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("/rov/stereo/left/camera_info_rect", qos);
    right_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("/rov/stereo/right/camera_info_rect", qos);

    // Subscribe to all topics with simple callbacks (cache latest)
    auto sub_qos = rclcpp::SensorDataQoS();
    left_img_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/rov/stereo/left/image_raw", sub_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { left_img_ = msg; });
    right_img_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/rov/stereo/right/image_raw", sub_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { right_img_ = msg; });
    left_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/rov/stereo/left/camera_info", sub_qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { left_info_ = msg; });
    right_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/rov/stereo/right/camera_info", sub_qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { right_info_ = msg; });

    // Process at a fixed rate — grab latest cached images each tick
    // Use 5 Hz to ensure SGBM has enough time (~1s per frame on this CPU)
    process_timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      std::bind(&SgmGpuNode::process_latest, this));

    // Create stereo matcher
#ifdef HAVE_CUDA_STEREO
    RCLCPP_INFO(get_logger(), "Using CUDA StereoSGM (GPU accelerated)");
    cuda_sgm_ = cv::cuda::createStereoSGM(
      get_parameter("min_disparity").as_int(),
      num_disparities_, p1_, p2_, get_parameter("uniqueness_ratio").as_int());
#else
    RCLCPP_INFO(get_logger(), "Using CPU StereoSGBM (no CUDA available)");
    cpu_sgbm_ = cv::StereoSGBM::create(
      get_parameter("min_disparity").as_int(),
      num_disparities_, block_size_, p1_ * block_size_ * block_size_,
      p2_ * block_size_ * block_size_, -1, 0,
      get_parameter("uniqueness_ratio").as_int());
#endif

    RCLCPP_INFO(get_logger(), "SGM node started (disparities=%d, block=%d, timer=5Hz)",
      num_disparities_, block_size_);
  }

private:
  void process_latest()
  {
    // Skip if still processing previous frame
    if (processing_) return;

    // Need all inputs
    auto left_msg = left_img_;
    auto right_msg = right_img_;
    auto left_info = left_info_;
    auto right_info = right_info_;

    if (!left_msg || !right_msg || !left_info || !right_info) {
      return;  // not all topics received yet
    }

    // Skip if left/right are from different camera frames (race between publishes)
    if (left_msg->header.stamp != right_msg->header.stamp) {
      return;
    }

    // Skip if we already processed this frame (same timestamp)
    if (left_msg->header.stamp == last_processed_stamp_) {
      return;
    }

    processing_ = true;

    // Initialize rectification maps on first valid CameraInfo
    if (!maps_initialized_) {
      if (left_info->k[0] == 0.0 || left_info->width == 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "CameraInfo has no calibration data — waiting for calibration.");
        processing_ = false;
        return;
      }
      init_rectification_maps(*left_info, *right_info);
      maps_initialized_ = true;
    }

    // Convert to OpenCV
    cv::Mat left_raw, right_raw;
    try {
      left_raw = cv_bridge::toCvShare(left_msg, "mono8")->image;
      right_raw = cv_bridge::toCvShare(right_msg, "mono8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge: %s", e.what());
      processing_ = false;
      return;
    }

    cv::Mat left_rect, right_rect, disparity_16s;

    try {
#ifdef HAVE_CUDA_STEREO
      cv::cuda::GpuMat d_left_raw(left_raw), d_right_raw(right_raw);
      cv::cuda::GpuMat d_left_rect, d_right_rect, d_disparity;
      cv::cuda::remap(d_left_raw, d_left_rect, d_map1_left_, d_map2_left_, cv::INTER_LINEAR);
      cv::cuda::remap(d_right_raw, d_right_rect, d_map1_right_, d_map2_right_, cv::INTER_LINEAR);
      cuda_sgm_->compute(d_left_rect, d_right_rect, d_disparity);
      d_left_rect.download(left_rect);
      d_right_rect.download(right_rect);
      d_disparity.download(disparity_16s);
#else
      cv::remap(left_raw, left_rect, map1_left_, map2_left_, cv::INTER_LINEAR);
      cv::remap(right_raw, right_rect, map1_right_, map2_right_, cv::INTER_LINEAR);
      cpu_sgbm_->compute(left_rect, right_rect, disparity_16s);
#endif
    } catch (const cv::Exception & e) {
      RCLCPP_ERROR(get_logger(), "OpenCV error: %s", e.what());
      processing_ = false;
      return;
    }

    auto stamp = left_msg->header.stamp;
    last_processed_stamp_ = stamp;

    // Publish rectified images
    auto left_rect_msg = cv_bridge::CvImage(left_msg->header, "mono8", left_rect).toImageMsg();
    left_rect_pub_.publish(*left_rect_msg);
    auto right_rect_msg = cv_bridge::CvImage(right_msg->header, "mono8", right_rect).toImageMsg();
    right_rect_pub_.publish(*right_rect_msg);

    // Re-publish camera_info with matching timestamps
    auto left_ci = *left_info;
    left_ci.header = left_rect_msg->header;
    left_info_pub_->publish(left_ci);
    auto right_ci = *right_info;
    right_ci.header = right_rect_msg->header;
    right_info_pub_->publish(right_ci);

    // Build and publish DisparityImage
    stereo_msgs::msg::DisparityImage disp_msg;
    disp_msg.header.stamp = stamp;
    disp_msg.header.frame_id = left_msg->header.frame_id;
    disp_msg.f = Q_.at<double>(2, 3);
    disp_msg.t = -1.0 / Q_.at<double>(3, 2);
    disp_msg.min_disparity = 0.0;
    disp_msg.max_disparity = static_cast<float>(num_disparities_);
    disp_msg.delta_d = 1.0 / 16.0;

    cv::Mat disparity_f;
    disparity_16s.convertTo(disparity_f, CV_32F, 1.0 / 16.0);

    auto disp_image_msg = cv_bridge::CvImage(
      disp_msg.header, sensor_msgs::image_encodings::TYPE_32FC1, disparity_f).toImageMsg();
    disp_msg.image = *disp_image_msg;
    disparity_pub_->publish(disp_msg);

    // Publish colorized disparity
    cv::Mat disparity_vis;
    cv::normalize(disparity_f, disparity_vis, 0, 255, cv::NORM_MINMAX, CV_8U);
    cv::Mat disparity_color;
    cv::applyColorMap(disparity_vis, disparity_color, cv::COLORMAP_JET);
    auto color_msg = cv_bridge::CvImage(disp_msg.header, "bgr8", disparity_color).toImageMsg();
    colorized_pub_->publish(*color_msg);

    // Compute and publish depth: Z = f * baseline / disparity
    double f = Q_.at<double>(2, 3);
    double baseline = std::abs(-1.0 / Q_.at<double>(3, 2));
    cv::Mat depth(disparity_f.size(), CV_32F, std::numeric_limits<float>::quiet_NaN());
    for (int y = 0; y < disparity_f.rows; y++) {
      const float * disp_row = disparity_f.ptr<float>(y);
      float * depth_row = depth.ptr<float>(y);
      for (int x = 0; x < disparity_f.cols; x++) {
        if (disp_row[x] > 0.0f) {
          depth_row[x] = static_cast<float>(f * baseline / disp_row[x]);
        }
      }
    }
    auto depth_msg = cv_bridge::CvImage(
      disp_msg.header, sensor_msgs::image_encodings::TYPE_32FC1, depth).toImageMsg();
    depth_pub_->publish(*depth_msg);

    sgm_frame_count_++;
    if (sgm_frame_count_ % 10 == 1) {
      RCLCPP_INFO(get_logger(), "SGM processed %lu frames (latest took %.0fms)",
        sgm_frame_count_,
        (get_clock()->now() - rclcpp::Time(stamp)).seconds() * 1000.0);
    }
    processing_ = false;
  }

  void init_rectification_maps(
    const sensor_msgs::msg::CameraInfo & left_info,
    const sensor_msgs::msg::CameraInfo & right_info)
  {
    cv::Size img_size(left_info.width, left_info.height);

    cv::Mat K_left(3, 3, CV_64F, const_cast<double *>(left_info.k.data()));
    cv::Mat K_right(3, 3, CV_64F, const_cast<double *>(right_info.k.data()));
    cv::Mat D_left(1, left_info.d.size(), CV_64F, const_cast<double *>(left_info.d.data()));
    cv::Mat D_right(1, right_info.d.size(), CV_64F, const_cast<double *>(right_info.d.data()));

    cv::Mat R_left(3, 3, CV_64F, const_cast<double *>(left_info.r.data()));
    cv::Mat R_right(3, 3, CV_64F, const_cast<double *>(right_info.r.data()));
    cv::Mat P_left(3, 4, CV_64F, const_cast<double *>(left_info.p.data()));
    cv::Mat P_right(3, 4, CV_64F, const_cast<double *>(right_info.p.data()));

    cv::initUndistortRectifyMap(K_left, D_left, R_left,
      P_left(cv::Rect(0, 0, 3, 3)), img_size, CV_32FC1, map1_left_, map2_left_);
    cv::initUndistortRectifyMap(K_right, D_right, R_right,
      P_right(cv::Rect(0, 0, 3, 3)), img_size, CV_32FC1, map1_right_, map2_right_);

    double fx = P_left.at<double>(0, 0);
    double cx = P_left.at<double>(0, 2);
    double cy = P_left.at<double>(1, 2);
    double Tx = P_right.at<double>(0, 3) / P_right.at<double>(0, 0);

    Q_ = cv::Mat::zeros(4, 4, CV_64F);
    Q_.at<double>(0, 0) = 1.0;
    Q_.at<double>(1, 1) = 1.0;
    Q_.at<double>(0, 3) = -cx;
    Q_.at<double>(1, 3) = -cy;
    Q_.at<double>(2, 3) = fx;
    Q_.at<double>(3, 2) = -1.0 / Tx;

#ifdef HAVE_CUDA_STEREO
    d_map1_left_.upload(map1_left_);
    d_map2_left_.upload(map2_left_);
    d_map1_right_.upload(map1_right_);
    d_map2_right_.upload(map2_right_);
    RCLCPP_INFO(get_logger(), "Rectification maps uploaded to GPU");
#endif

    RCLCPP_INFO(get_logger(), "Rectification maps initialized (image: %dx%d, fx=%.1f, baseline=%.4f)",
      img_size.width, img_size.height, fx, std::abs(Tx));
  }

  // Subscriptions
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_img_sub_, right_img_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_sub_, right_info_sub_;

  // Cached latest messages
  sensor_msgs::msg::Image::ConstSharedPtr left_img_, right_img_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr left_info_, right_info_;

  // Publishers
  image_transport::Publisher left_rect_pub_, right_rect_pub_;
  rclcpp::Publisher<stereo_msgs::msg::DisparityImage>::SharedPtr disparity_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr colorized_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_pub_, right_info_pub_;

  rclcpp::TimerBase::SharedPtr process_timer_;

  // Rectification maps
  cv::Mat map1_left_, map2_left_, map1_right_, map2_right_;
  cv::Mat Q_;
  bool maps_initialized_ = false;
  bool processing_ = false;
  uint64_t sgm_frame_count_ = 0;
  builtin_interfaces::msg::Time last_processed_stamp_;

#ifdef HAVE_CUDA_STEREO
  cv::cuda::GpuMat d_map1_left_, d_map2_left_, d_map1_right_, d_map2_right_;
  cv::Ptr<cv::cuda::StereoSGM> cuda_sgm_;
#else
  cv::Ptr<cv::StereoSGBM> cpu_sgbm_;
#endif

  int num_disparities_, block_size_, p1_, p2_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SgmGpuNode>());
  rclcpp::shutdown();
  return 0;
}
