#pragma once

#include <px4_msgs/msg/sensor_combined.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <px4_ros_com/frame_transforms.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace imu_kalman_filter {

class IMUProcessor {
public:
    IMUProcessor();
    
    // Преобразование данных из FRD (PX4) в FLU (ROS 2) с использованием официальной библиотеки
    sensor_msgs::msg::Imu convertToROS2(const px4_msgs::msg::SensorCombined& px4_imu);
    
    // Создание сообщения одометрии
    nav_msgs::msg::Odometry createOdometry(
        const Eigen::Vector3d& position,
        const Eigen::Quaterniond& orientation,
        const Eigen::Vector3d& velocity,
        const rclcpp::Time& timestamp,
        const std::string& frame_id = "map",
        const std::string& child_frame_id = "base_link");
    
    // Преобразование угловой скорости из FRD (PX4) в FLU (ROS 2)
    Eigen::Vector3d convertAngularVelocity(const Eigen::Vector3d& angular_velocity);
    
    // Преобразование линейного ускорения из FRD (PX4) в FLU (ROS 2)
    Eigen::Vector3d convertLinearAcceleration(const Eigen::Vector3d& linear_acceleration);
    
    sensor_msgs::msg::Imu::_angular_velocity_covariance_type getStandardAngularVelocityCovariance();
    sensor_msgs::msg::Imu::_linear_acceleration_covariance_type getStandardLinearAccelerationCovariance();
};

} // namespace imu_kalman_filter