#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <Eigen/Dense>


namespace gps_imu_fusion

{
class EKFNode : public rclcpp::Node
{
public:
    explicit EKFNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
//---- Callbacks -------------------------------
void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
void odomCallback(const sensor_msgs::msg::Odometry::SharedPtr msg);
void timerCallback();

// ---- EKF Core-------------------------------
void predict(const Eigen::VectorXd & u, double dt);
void updateGPS(const Eigen::VectorXd & z);
void updateOdom(const Eigen::VectorXd & z);
void publishState();

// ---- State --------------------------------













}
}


