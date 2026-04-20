// Native GStreamer appsink capture for ZED 2i side-by-side UVC stream.
// Pipeline: v4l2src -> YUY2 caps -> videoconvert -> BGR -> appsink
// On each new-sample the buffer is split in-place into two sensor_msgs::Image
// halves (left/right) and published via image_transport::CameraPublisher.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <image_transport/image_transport.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video.h>

#include <atomic>
#include <cstring>
#include <sstream>
#include <string>
#include <thread>

class StereoCameraNode : public rclcpp::Node
{
public:
  StereoCameraNode()
  : Node("stereo_camera_node")
  {
    declare_parameter("device_path", "/dev/video0");
    declare_parameter("frame_width", 2560);
    declare_parameter("frame_height", 720);
    declare_parameter("fps", 30);
    declare_parameter("frame_id_left", "rov_left_optical_frame");
    declare_parameter("frame_id_right", "rov_right_optical_frame");
    declare_parameter("camera_info_url_left", "");
    declare_parameter("camera_info_url_right", "");
    declare_parameter("pipeline_override", "");

    device_path_    = get_parameter("device_path").as_string();
    frame_width_    = get_parameter("frame_width").as_int();
    frame_height_   = get_parameter("frame_height").as_int();
    fps_            = get_parameter("fps").as_int();
    frame_id_left_  = get_parameter("frame_id_left").as_string();
    frame_id_right_ = get_parameter("frame_id_right").as_string();
    const auto info_url_left  = get_parameter("camera_info_url_left").as_string();
    const auto info_url_right = get_parameter("camera_info_url_right").as_string();
    const auto pipeline_override = get_parameter("pipeline_override").as_string();

    half_width_ = frame_width_ / 2;

    left_info_mgr_ = std::make_shared<camera_info_manager::CameraInfoManager>(
      this, "left", info_url_left);
    right_info_mgr_ = std::make_shared<camera_info_manager::CameraInfoManager>(
      this, "right", info_url_right);

    auto qos = rclcpp::SensorDataQoS();
    left_pub_  = image_transport::create_camera_publisher(
      this, "/rov/stereo/left/image_raw",  qos.get_rmw_qos_profile());
    right_pub_ = image_transport::create_camera_publisher(
      this, "/rov/stereo/right/image_raw", qos.get_rmw_qos_profile());

    gst_init(nullptr, nullptr);

    std::string pipeline_str;
    if (!pipeline_override.empty()) {
      pipeline_str = pipeline_override;
    } else {
      std::ostringstream ss;
      ss << "v4l2src device=" << device_path_
         << " io-mode=mmap do-timestamp=true"
         << " ! video/x-raw,format=YUY2,width=" << frame_width_
         << ",height=" << frame_height_
         << ",framerate=" << fps_ << "/1"
         << " ! videoconvert n-threads=2"
         << " ! video/x-raw,format=BGR"
         << " ! appsink name=sink emit-signals=true drop=true max-buffers=2 sync=false";
      pipeline_str = ss.str();
    }

    RCLCPP_INFO(get_logger(), "GStreamer pipeline: %s", pipeline_str.c_str());

    GError * err = nullptr;
    pipeline_ = gst_parse_launch(pipeline_str.c_str(), &err);
    if (!pipeline_ || err) {
      const std::string msg = err ? err->message : "unknown";
      if (err) g_error_free(err);
      RCLCPP_FATAL(get_logger(), "gst_parse_launch failed: %s", msg.c_str());
      throw std::runtime_error("gst_parse_launch failed");
    }

    appsink_ = gst_bin_get_by_name(GST_BIN(pipeline_), "sink");
    if (!appsink_) {
      RCLCPP_FATAL(get_logger(), "appsink 'sink' not found in pipeline");
      throw std::runtime_error("appsink missing");
    }

    GstAppSinkCallbacks cbs = {};
    cbs.new_sample = &StereoCameraNode::on_new_sample_cb;
    gst_app_sink_set_callbacks(GST_APP_SINK(appsink_), &cbs, this, nullptr);

    const auto state_ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    if (state_ret == GST_STATE_CHANGE_FAILURE) {
      RCLCPP_FATAL(get_logger(), "Failed to set pipeline PLAYING");
      throw std::runtime_error("pipeline PLAYING failed");
    }

    bus_watch_thread_ = std::thread(&StereoCameraNode::bus_watch_loop, this);

    RCLCPP_INFO(get_logger(), "Stereo camera node started (GStreamer, %dx%d @ %d)",
                frame_width_, frame_height_, fps_);
  }

  ~StereoCameraNode() override
  {
    running_ = false;
    if (pipeline_) {
      gst_element_set_state(pipeline_, GST_STATE_NULL);
    }
    if (bus_watch_thread_.joinable()) {
      bus_watch_thread_.join();
    }
    if (appsink_) {
      gst_object_unref(appsink_);
      appsink_ = nullptr;
    }
    if (pipeline_) {
      gst_object_unref(pipeline_);
      pipeline_ = nullptr;
    }
  }

private:
  static GstFlowReturn on_new_sample_cb(GstAppSink * sink, gpointer user_data)
  {
    return static_cast<StereoCameraNode *>(user_data)->on_new_sample(sink);
  }

  GstFlowReturn on_new_sample(GstAppSink * sink)
  {
    GstSample * sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_ERROR;

    GstBuffer * buf = gst_sample_get_buffer(sample);
    GstCaps * caps  = gst_sample_get_caps(sample);
    if (!buf || !caps) {
      gst_sample_unref(sample);
      return GST_FLOW_ERROR;
    }

    GstVideoInfo vinfo;
    if (!gst_video_info_from_caps(&vinfo, caps)) {
      gst_sample_unref(sample);
      return GST_FLOW_ERROR;
    }
    const int w = GST_VIDEO_INFO_WIDTH(&vinfo);
    const int h = GST_VIDEO_INFO_HEIGHT(&vinfo);

    GstMapInfo map;
    if (!gst_buffer_map(buf, &map, GST_MAP_READ)) {
      gst_sample_unref(sample);
      return GST_FLOW_ERROR;
    }

    const int half_w = w / 2;
    const size_t src_stride = static_cast<size_t>(w) * 3;   // BGR packed
    const size_t half_stride = static_cast<size_t>(half_w) * 3;

    const auto stamp = now();

    sensor_msgs::msg::Image left_msg;
    left_msg.header.stamp = stamp;
    left_msg.header.frame_id = frame_id_left_;
    left_msg.height = h;
    left_msg.width  = half_w;
    left_msg.encoding = "bgr8";
    left_msg.is_bigendian = 0;
    left_msg.step = static_cast<uint32_t>(half_stride);
    left_msg.data.resize(half_stride * h);

    sensor_msgs::msg::Image right_msg;
    right_msg.header.stamp = stamp;
    right_msg.header.frame_id = frame_id_right_;
    right_msg.height = h;
    right_msg.width  = half_w;
    right_msg.encoding = "bgr8";
    right_msg.is_bigendian = 0;
    right_msg.step = static_cast<uint32_t>(half_stride);
    right_msg.data.resize(half_stride * h);

    const uint8_t * src = map.data;
    uint8_t * dst_l = left_msg.data.data();
    uint8_t * dst_r = right_msg.data.data();
    for (int y = 0; y < h; ++y) {
      const uint8_t * row = src + y * src_stride;
      std::memcpy(dst_l + y * half_stride, row, half_stride);
      std::memcpy(dst_r + y * half_stride, row + half_stride, half_stride);
    }

    gst_buffer_unmap(buf, &map);
    gst_sample_unref(sample);

    auto left_info  = left_info_mgr_->getCameraInfo();
    auto right_info = right_info_mgr_->getCameraInfo();
    left_info.header  = left_msg.header;
    right_info.header = right_msg.header;

    left_pub_.publish(left_msg, left_info);
    right_pub_.publish(right_msg, right_info);

    const uint64_t n = ++frame_count_;
    if (n % 300 == 0) {
      RCLCPP_INFO(get_logger(), "Published %lu frames", n);
    }
    return GST_FLOW_OK;
  }

  void bus_watch_loop()
  {
    GstBus * bus = gst_element_get_bus(pipeline_);
    while (running_ && rclcpp::ok()) {
      GstMessage * msg = gst_bus_timed_pop_filtered(
        bus, 200 * GST_MSECOND,
        static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS | GST_MESSAGE_WARNING));
      if (!msg) continue;
      switch (GST_MESSAGE_TYPE(msg)) {
        case GST_MESSAGE_ERROR: {
          GError * e = nullptr; gchar * dbg = nullptr;
          gst_message_parse_error(msg, &e, &dbg);
          RCLCPP_ERROR(get_logger(), "GStreamer ERROR: %s (%s)",
                       e ? e->message : "?", dbg ? dbg : "");
          if (e) g_error_free(e);
          g_free(dbg);
          break;
        }
        case GST_MESSAGE_WARNING: {
          GError * e = nullptr; gchar * dbg = nullptr;
          gst_message_parse_warning(msg, &e, &dbg);
          RCLCPP_WARN(get_logger(), "GStreamer WARN: %s (%s)",
                      e ? e->message : "?", dbg ? dbg : "");
          if (e) g_error_free(e);
          g_free(dbg);
          break;
        }
        case GST_MESSAGE_EOS:
          RCLCPP_WARN(get_logger(), "GStreamer EOS");
          break;
        default: break;
      }
      gst_message_unref(msg);
    }
    gst_object_unref(bus);
  }

  GstElement * pipeline_{nullptr};
  GstElement * appsink_{nullptr};
  std::thread bus_watch_thread_;
  std::atomic<bool> running_{true};

  image_transport::CameraPublisher left_pub_;
  image_transport::CameraPublisher right_pub_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> left_info_mgr_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> right_info_mgr_;

  std::string device_path_;
  int frame_width_{2560};
  int frame_height_{720};
  int fps_{30};
  int half_width_{1280};
  std::string frame_id_left_;
  std::string frame_id_right_;
  std::atomic<uint64_t> frame_count_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StereoCameraNode>());
  rclcpp::shutdown();
  return 0;
}
