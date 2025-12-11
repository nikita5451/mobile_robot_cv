#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <opencv2/opencv.hpp>

using namespace std::placeholders;

class PointCloudGenerator : public rclcpp::Node 
{
public:
    PointCloudGenerator() : Node("point_cloud_generator") 
    {
        fx = 0.0; fy = 0.0; cx = 0.0; cy = 0.0;

        sub_info = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/depth/camera_info", 10, std::bind(&PointCloudGenerator::info_callback, this, _1));

        sub_depth = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/depth/image_raw", 10, std::bind(&PointCloudGenerator::depth_callback, this, _1));

        pub_cloud = this->create_publisher<sensor_msgs::msg::PointCloud2>("/camera/points_generated", 10);
        
        RCLCPP_INFO(this->get_logger(), "PointCloud Generator Node Started");
    }

private:
    double fx, fy, cx, cy;

    void info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) 
    {
        if (fx == 0.0) {
            fx = msg->k[0];
            cx = msg->k[2];
            fy = msg->k[4];
            cy = msg->k[5];
            RCLCPP_INFO(this->get_logger(), "Camera params received: fx=%f, fy=%f", fx, fy);
        }
    }

    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg) 
    {
        if (fx == 0.0) return;

        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "CV Bridge error: %s", e.what());
            return;
        }

        pcl::PointCloud<pcl::PointXYZ> cloud;
        cloud.width = msg->width;
        cloud.height = msg->height;
        cloud.is_dense = false;
        cloud.points.resize(cloud.width * cloud.height);

        for (int v = 0; v < msg->height; ++v) {
            for (int u = 0; u < msg->width; ++u) {
                unsigned short depth = cv_ptr->image.at<unsigned short>(v, u);
                
                pcl::PointXYZ& p = cloud.points[v * msg->width + u];

                if (depth == 0) {
                    p.x = p.y = p.z = std::numeric_limits<float>::quiet_NaN();
                    continue;
                }

                float z = (float)depth / 1000.0f;

                p.z = z;
                p.x = (u - cx) * z / fx;
                p.y = (v - cy) * z / fy;
            }
        }

        sensor_msgs::msg::PointCloud2 output;
        pcl::toROSMsg(cloud, output);
        output.header = msg->header;
        
        pub_cloud->publish(output);
    }

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PointCloudGenerator>());
    rclcpp::shutdown();
    return 0;
}
