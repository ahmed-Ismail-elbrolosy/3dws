#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>

class SBSSplitterNode : public rclcpp::Node {
public:
    SBSSplitterNode() : Node("sbs_splitter_node") {
        // Declare and get parameters for camera info
        // (In a real scenario, you'd load full CameraInfo from yaml, here we simplify or expect it via param file)
        
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/zedcam/image_raw", 10,
            std::bind(&SBSSplitterNode::imageCallback, this, std::placeholders::_1));

        left_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/zedcam/left/image_rect", 10);
        right_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/zedcam/right/image_rect", 10);
        
        left_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/zedcam/left/camera_info", 10);
        right_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/zedcam/right/camera_info", 10);
    }

private:
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        try {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            cv::Mat full_img = cv_ptr->image;
            
            if (full_img.empty()) return;

            int width = full_img.cols;
            int height = full_img.rows;
            int half_width = width / 2;

            cv::Mat left_img = full_img(cv::Rect(0, 0, half_width, height));
            cv::Mat right_img = full_img(cv::Rect(half_width, 0, half_width, height));

            std_msgs::msg::Header header = msg->header;

            sensor_msgs::msg::Image::SharedPtr left_msg = cv_bridge::CvImage(header, "bgr8", left_img).toImageMsg();
            sensor_msgs::msg::Image::SharedPtr right_msg = cv_bridge::CvImage(header, "bgr8", right_img).toImageMsg();

            // Create basic camera info messages (will be filled properly by calibration yaml via params or external node)
            // For now, we publish them with correct frame_ids and dimensions
            sensor_msgs::msg::CameraInfo left_info, right_info;
            left_info.header = header;
            left_info.header.frame_id = "camera_left_optical_frame";
            left_info.width = half_width;
            left_info.height = height;

            right_info.header = header;
            right_info.header.frame_id = "camera_right_optical_frame";
            right_info.width = half_width;
            right_info.height = height;

            left_img_pub_->publish(*left_msg);
            right_img_pub_->publish(*right_msg);
            left_info_pub_->publish(left_info);
            right_info_pub_->publish(right_info);

        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_img_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr right_img_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SBSSplitterNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}