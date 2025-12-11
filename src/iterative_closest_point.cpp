#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>

using namespace std::placeholders;

class IcpNode : public rclcpp::Node {
public:
    IcpNode() : Node("icp_node") {
        prev_cloud = nullptr;

        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/points_generated", 10, std::bind(&IcpNode::cloud_callback, this, _1));
            
        RCLCPP_INFO(this->get_logger(), "ICP Odometry Node Started");
    }

private:
    pcl::PointCloud<pcl::PointXYZ>::Ptr prev_cloud;

    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) 
    {
        pcl::PointCloud<pcl::PointXYZ>::Ptr curr_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *curr_cloud);

        if (prev_cloud == nullptr) {
            prev_cloud = curr_cloud;
            RCLCPP_INFO(this->get_logger(), "First frame initialized");
            return;
        }

        pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        icp.setInputSource(curr_cloud);
        icp.setInputTarget(prev_cloud);

        icp.setMaxCorrespondenceDistance(0.15);
        icp.setMaximumIterations(30);
        icp.setTransformationEpsilon(1e-8);
        icp.setEuclideanFitnessEpsilon(1e-5);

        pcl::PointCloud<pcl::PointXYZ> Final;
        icp.align(Final);

        if (icp.hasConverged()) {
            Eigen::Matrix4f transform = icp.getFinalTransformation();
            
            float dx = transform(0, 3);
            float dy = transform(1, 3);
            
            float score = icp.getFitnessScore();

            RCLCPP_INFO(this->get_logger(), "Motion: dx=%.3f, dy=%.3f | Score: %.4f", dx, dy, score);
        } else {
            RCLCPP_WARN(this->get_logger(), "ICP lost track!");
        }

        prev_cloud = curr_cloud;
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IcpNode>());
    rclcpp::shutdown();
    return 0;
}
