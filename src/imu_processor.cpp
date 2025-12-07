#include "imu_kalman_filter/imu_processor.hpp"
#include <cmath>
#include <px4_ros_com/frame_transforms.h>

namespace imu_kalman_filter {

IMUProcessor::IMUProcessor() {}

Eigen::Vector3d IMUProcessor::convertAngularVelocity(const Eigen::Vector3d& angular_velocity) {
    // Используем официальную библиотеку для преобразования из aircraft frame (FRD) в base_link frame (FLU)
    return px4_ros_com::frame_transforms::aircraft_to_baselink_body_frame(angular_velocity);
}

Eigen::Vector3d IMUProcessor::convertLinearAcceleration(const Eigen::Vector3d& linear_acceleration) {
    // Используем официальную библиотеку для преобразования из aircraft frame (FRD) в base_link frame (FLU)
    return px4_ros_com::frame_transforms::aircraft_to_baselink_body_frame(linear_acceleration);
}

sensor_msgs::msg::Imu::_angular_velocity_covariance_type 
IMUProcessor::getStandardAngularVelocityCovariance() {
    sensor_msgs::msg::Imu::_angular_velocity_covariance_type cov;
    std::fill(cov.begin(), cov.end(), 0.0);
    
    // Диагональные элементы для осей x, y, z
    cov[0] = 0.01;  // x
    cov[4] = 0.01;  // y
    cov[8] = 0.01;  // z
    
    return cov;
}

sensor_msgs::msg::Imu::_linear_acceleration_covariance_type 
IMUProcessor::getStandardLinearAccelerationCovariance() {
    sensor_msgs::msg::Imu::_linear_acceleration_covariance_type cov;
    std::fill(cov.begin(), cov.end(), 0.0);
    
    // Диагональные элементы для осей x, y, z
    cov[0] = 0.1;   // x
    cov[4] = 0.1;   // y
    cov[8] = 0.1;   // z
    
    return cov;
}

sensor_msgs::msg::Imu IMUProcessor::convertToROS2(const px4_msgs::msg::SensorCombined& px4_imu) {
    sensor_msgs::msg::Imu ros_imu;
    
    // Заполнение заголовка
    ros_imu.header.stamp = rclcpp::Time(px4_imu.timestamp);
    ros_imu.header.frame_id = "base_link";
    
    // Преобразование угловой скорости из FRD (PX4) в FLU (ROS 2)
    Eigen::Vector3d gyro_rad(
        px4_imu.gyro_rad[0],
        px4_imu.gyro_rad[1],
        px4_imu.gyro_rad[2]
    );
    
    Eigen::Vector3d transformed_gyro = convertAngularVelocity(gyro_rad);
    ros_imu.angular_velocity.x = transformed_gyro.x();
    ros_imu.angular_velocity.y = transformed_gyro.y();
    ros_imu.angular_velocity.z = transformed_gyro.z();
    
    // Преобразование линейного ускорения из FRD (PX4) в FLU (ROS 2)
    Eigen::Vector3d accel_m_s2(
        px4_imu.accelerometer_m_s2[0],
        px4_imu.accelerometer_m_s2[1],
        px4_imu.accelerometer_m_s2[2]
    );
    
    Eigen::Vector3d transformed_accel = convertLinearAcceleration(accel_m_s2);
    ros_imu.linear_acceleration.x = transformed_accel.x();
    ros_imu.linear_acceleration.y = transformed_accel.y();
    ros_imu.linear_acceleration.z = transformed_accel.z();
    
    // Используем стандартные ковариации
    auto gyro_cov = getStandardAngularVelocityCovariance();
    auto accel_cov = getStandardLinearAccelerationCovariance();
    
    // Копируем ковариации в сообщение
    for (size_t i = 0; i < 9; i++) {
        ros_imu.angular_velocity_covariance[i] = gyro_cov[i];
        ros_imu.linear_acceleration_covariance[i] = accel_cov[i];
    }
    
    // Ковариация ориентации будет заполнена позже, после обработки EKF
    std::fill(ros_imu.orientation_covariance.begin(), ros_imu.orientation_covariance.end(), -1.0);
    
    return ros_imu;
}

nav_msgs::msg::Odometry IMUProcessor::createOdometry(
    const Eigen::Vector3d& position,
    const Eigen::Quaterniond& orientation,
    const Eigen::Vector3d& velocity,
    const rclcpp::Time& timestamp,
    const std::string& frame_id,
    const std::string& child_frame_id) {
    
    nav_msgs::msg::Odometry odom;
    
    // Заполнение заголовка
    odom.header.stamp = timestamp;
    odom.header.frame_id = frame_id;
    odom.child_frame_id = child_frame_id;
    
    // Позиция: X и Y вычисляются из данных IMU, Z фиксируется на -1.0
    odom.pose.pose.position.x = position.x();
    odom.pose.pose.position.y = position.y();
    odom.pose.pose.position.z = -1.0;  // Фиксированная высота, так как IMU не может оценить абсолютную высоту
    
    // Ориентация (уже в системе координат ROS 2 - FLU)
    odom.pose.pose.orientation.x = orientation.x();
    odom.pose.pose.orientation.y = orientation.y();
    odom.pose.pose.orientation.z = orientation.z();
    odom.pose.pose.orientation.w = orientation.w();
    
    // Скорость: X и Y вычисляются из данных IMU, Z устанавливается в 0
    odom.twist.twist.linear.x = velocity.x();
    odom.twist.twist.linear.y = velocity.y();
    odom.twist.twist.linear.z = 0.0;  // Z-компонента скорости не оценивается
    
    // Ковариации (будут обновлены на основе состояния EKF)
    for (int i = 0; i < 36; i++) {
        if (i % 7 < 3) { // Диагональные элементы для позиции
            if (i % 7 == 2) { // Z-компонента позиции
                odom.pose.covariance[i] = 1000.0; // Большое значение для Z, так как мы не оцениваем высоту
            } else {
                odom.pose.covariance[i] = 0.1; // X и Y
            }
        } else if (i % 7 < 6) { // Диагональные элементы для ориентации
            odom.pose.covariance[i] = 0.01;
        }
        
        if (i % 7 < 3) { // Диагональные элементы для линейной скорости
            if (i % 7 == 2) { // Z-компонента скорости
                odom.twist.covariance[i] = 1000.0; // Большое значение для Z
            } else {
                odom.twist.covariance[i] = 0.1; // X и Y
            }
        } else if (i % 7 < 6) { // Диагональные элементы для угловой скорости
            odom.twist.covariance[i] = 0.01;
        }
    }
    
    return odom;
}

} // namespace imu_kalman_filter