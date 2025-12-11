#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>

using namespace std::placeholders;

class OrbFeatureNode : public rclcpp::Node 
{
public:
    OrbFeatureNode() : Node("orb_feature_extractor") {
        sub = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/color/image_raw", 10, std::bind(&OrbFeatureNode::image_callback, this, _1));
        pub = this->create_publisher<sensor_msgs::msg::Image>("/camera/orb_debug", 10);
        orb_detector = cv::ORB::create(1000, 1.2f);
        RCLCPP_INFO(this->get_logger(), "ORB Extractor Node has been started.");
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) 
    {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "CV Bridge Error: %s", e.what());
            return;
        }
        if (cv_ptr->image.empty()) return;
        std::vector<cv::KeyPoint> keypoints;
        cv::Mat descriptors;
        orb_detector->detectAndCompute(cv_ptr->image, cv::noArray(), keypoints, descriptors);
        cv::Mat debug_img;
        cv::drawKeypoints(cv_ptr->image, keypoints, debug_img,
            cv::Scalar(0, 255, 0),
            cv::DrawMatchesFlags::DRAW_RICH_KEYPOINTS);
        sensor_msgs::msg::Image::SharedPtr out_msg =
            cv_bridge::CvImage(msg->header, "bgr8", debug_img).toImageMsg();
        pub->publish(*out_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub;
    cv::Ptr<cv::ORB> orb_detector;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OrbFeatureNode>());
    rclcpp::shutdown();
    return 0;
}
