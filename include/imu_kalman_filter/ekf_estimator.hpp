#pragma once

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/time.hpp>
#include <px4_ros_com/frame_transforms.h>

namespace imu_kalman_filter {

class EKFEstimator {
public:
    EKFEstimator();
    
    // Инициализация фильтра с параметрами ковариаций
    void initialize(const Eigen::Vector3d& initial_position,
                    const Eigen::Quaterniond& initial_orientation,
                    const Eigen::Vector3d& initial_velocity,
                    const Eigen::MatrixXd& Q,
                    const Eigen::MatrixXd& R);
    
    // Обновление на основе измерений IMU
    void update(const px4_msgs::msg::SensorCombined& imu_data, double dt);
    
    // Получение оценок состояния
    Eigen::Vector3d getPosition() const;
    Eigen::Quaterniond getOrientation() const;
    Eigen::Vector3d getVelocity() const;
    
    // Получение ковариационных матриц
    Eigen::MatrixXd getStateCovariance() const;
    
private:
    // Состояние системы: [позиция(3), ориентация(4), скорость(3)]
    Eigen::VectorXd state_;
    
    // Ковариационная матрица ошибок
    Eigen::MatrixXd P_;
    
    // Матрицы ковариаций шумов
    Eigen::MatrixXd Q_;  // Шум процесса
    Eigen::MatrixXd R_;  // Шум измерений
    
    // Предсказание состояния
    void predict(double dt, const Eigen::Vector3d& angular_velocity, const Eigen::Vector3d& acceleration);
    
    // Коррекция состояния
    void correct(const Eigen::VectorXd& measurement);
    
    // Функции для нелинейной системы
    Eigen::VectorXd f(const Eigen::VectorXd& x, 
                     const Eigen::Vector3d& angular_velocity,
                     const Eigen::Vector3d& acceleration, 
                     double dt);
    
    // Матрицы Якоби
    Eigen::MatrixXd computeFJacobian(const Eigen::VectorXd& x, 
                                    const Eigen::Vector3d& angular_velocity,
                                    double dt);
    
    Eigen::MatrixXd computeHJacobian(const Eigen::VectorXd& x);
    
    bool initialized_ = false;
    rclcpp::Time last_update_time_;
};

} // namespace imu_kalman_filter