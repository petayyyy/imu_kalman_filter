#include "imu_kalman_filter/ekf_estimator.hpp"
#include <cmath>
#include <iostream>
#include <px4_ros_com/frame_transforms.h>

namespace imu_kalman_filter {

EKFEstimator::EKFEstimator() {
}

void EKFEstimator::initialize(const Eigen::Vector3d& initial_position,
                             const Eigen::Quaterniond& initial_orientation,
                             const Eigen::Vector3d& initial_velocity,
                             const Eigen::MatrixXd& Q,
                             const Eigen::MatrixXd& R) {
    // Инициализация вектора состояния
    state_ = Eigen::VectorXd(10);
    state_.segment<3>(0) = initial_position;           // Позиция
    state_.segment<4>(3) = initial_orientation.coeffs(); // Ориентация (x, y, z, w)
    state_.segment<3>(7) = initial_velocity;           // Скорость
    
    // Инициализация ковариационной матрицы
    P_ = Eigen::MatrixXd::Identity(10, 10) * 1.0;
    P_.block<3, 3>(0, 0) *= 1.0;  // Позиция
    P_.block<4, 4>(3, 3) *= 0.1;  // Ориентация
    P_.block<3, 3>(7, 7) *= 0.5;  // Скорость
    
    // Установка матриц ковариаций шумов
    Q_ = Q;
    R_ = R;
    
    initialized_ = true;
}

Eigen::VectorXd EKFEstimator::f(const Eigen::VectorXd& x, 
                               const Eigen::Vector3d& angular_velocity,
                               const Eigen::Vector3d& acceleration, 
                               double dt) {
    Eigen::VectorXd x_new = x;
    
    // Получаем текущую ориентацию (w, x, y, z)
    Eigen::Quaterniond q(x(6), x(3), x(4), x(5));
    q.normalize();
    
    // Обновляем ориентацию с использованием угловой скорости
    Eigen::Vector3d omega = angular_velocity;
    double omega_norm = omega.norm();
    
    if (omega_norm > 1e-6) {
        // Используем экспоненциальное отображение для обновления кватерниона
        Eigen::Quaterniond dq;
        dq.w() = std::cos(omega_norm * dt / 2.0);
        dq.vec() = (omega / omega_norm) * std::sin(omega_norm * dt / 2.0);
        dq.normalize();
        
        q = q * dq;
        q.normalize();
    }
    
    // Сохраняем обновленную ориентацию
    x_new.segment<4>(3) = q.coeffs(); // x, y, z, w
    
    // Преобразуем ускорение из связанной системы в инерциальную
    // Учитываем силу тяжести: a_world = q * (a_body - [0, 0, -g])
    Eigen::Vector3d gravity(0.0, 0.0, 9.81); // Сила тяжести в инерциальной системе
    Eigen::Vector3d accel_corrected = acceleration - q.conjugate()._transformVector(gravity);
    Eigen::Vector3d accel_world = q * accel_corrected;
    
    // Обновляем скорость
    x_new.segment<3>(7) = x.segment<3>(7) + accel_world * dt;
    
    // Обновляем позицию
    x_new.segment<3>(0) = x.segment<3>(0) + x.segment<3>(7) * dt + 0.5 * accel_world * dt * dt;
    
    return x_new;
}

Eigen::MatrixXd EKFEstimator::computeFJacobian(const Eigen::VectorXd& x, 
                                              const Eigen::Vector3d& angular_velocity,
                                              double dt) {
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(10, 10);
    
    // Получаем текущую ориентацию
    Eigen::Quaterniond q(x(6), x(3), x(4), x(5));
    q.normalize();
    
    // Матрица Якоби для позиции по скорости
    F.block<3, 3>(0, 7) = Eigen::Matrix3d::Identity() * dt;
    
    // Матрица Якоби для ориентации (линеаризация вращения)
    Eigen::Matrix3d omega_skew = Eigen::Matrix3d::Zero();
    omega_skew(0, 1) = -angular_velocity.z();
    omega_skew(0, 2) = angular_velocity.y();
    omega_skew(1, 0) = angular_velocity.z();
    omega_skew(1, 2) = -angular_velocity.x();
    omega_skew(2, 0) = -angular_velocity.y();
    omega_skew(2, 1) = angular_velocity.x();
    
    // Приближение для малых углов
    Eigen::Matrix4d orientation_jacobian = Eigen::Matrix4d::Identity();
    orientation_jacobian.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() + omega_skew * dt;
    orientation_jacobian(3, 3) = 1.0;
    
    F.block<4, 4>(3, 3) = orientation_jacobian;
    
    return F;
}

Eigen::MatrixXd EKFEstimator::computeHJacobian(const Eigen::VectorXd& x) {
    // Матрица Якоби для измерений
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(6, 10);
    
    // Упрощенная реализация - используем единичные матрицы для соответствующих частей
    H.block<3, 3>(0, 7) = Eigen::Matrix3d::Identity(); // Угловая скорость зависит от скорости
    H.block<3, 3>(3, 0) = Eigen::Matrix3d::Identity(); // Ускорение зависит от позиции
    
    return H;
}

void EKFEstimator::predict(double dt, const Eigen::Vector3d& angular_velocity, const Eigen::Vector3d& acceleration) {
    if (!initialized_) return;
    
    // Вычисление матрицы Якоби
    Eigen::MatrixXd F = computeFJacobian(state_, angular_velocity, dt);
    
    // Предсказание состояния
    state_ = f(state_, angular_velocity, acceleration, dt);
    
    // Предсказание ковариации
    P_ = F * P_ * F.transpose() + Q_;
}

void EKFEstimator::correct(const Eigen::VectorXd& measurement) {
    if (!initialized_) return;
    
    // Вычисление функции измерений (в упрощенной реализации возвращаем нули)
    Eigen::VectorXd h_x = Eigen::VectorXd::Zero(6);
    
    // Вычисление инновации (разности между измерением и предсказанием)
    Eigen::VectorXd innovation = measurement - h_x;
    
    // Вычисление матрицы Якоби измерений
    Eigen::MatrixXd H = computeHJacobian(state_);
    
    // Вычисление ковариации инновации
    Eigen::MatrixXd S = H * P_ * H.transpose() + R_;
    
    // Проверка на вырожденность матрицы S
    if (S.determinant() < 1e-12) {
        RCLCPP_WARN(rclcpp::get_logger("ekf_estimator"), "Matrix S is nearly singular, adding regularization");
        S += Eigen::MatrixXd::Identity(6, 6) * 1e-6;
    }
    
    // Вычисление коэффициента Калмана
    Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();
    
    // Коррекция состояния
    state_ = state_ + K * innovation;
    
    // Коррекция ковариации
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(P_.rows(), P_.cols());
    P_ = (I - K * H) * P_;
    
    // Нормализация кватерниона
    Eigen::Quaterniond q(state_(6), state_(3), state_(4), state_(5));
    q.normalize();
    state_.segment<4>(3) = q.coeffs();
}

void EKFEstimator::update(const px4_msgs::msg::SensorCombined& imu_data, double dt) {
    if (!initialized_) return;
    
    // Преобразование угловой скорости из FRD (PX4) в FLU (ROS 2)
    Eigen::Vector3d angular_velocity_frd(
        imu_data.gyro_rad[0],
        imu_data.gyro_rad[1],
        imu_data.gyro_rad[2]
    );
    
    Eigen::Vector3d angular_velocity_flu = 
        px4_ros_com::frame_transforms::aircraft_to_baselink_body_frame(angular_velocity_frd);
    
    // Преобразование линейного ускорения из FRD (PX4) в FLU (ROS 2)
    Eigen::Vector3d acceleration_frd(
        imu_data.accelerometer_m_s2[0],
        imu_data.accelerometer_m_s2[1],
        imu_data.accelerometer_m_s2[2]
    );
    
    Eigen::Vector3d acceleration_flu = 
        px4_ros_com::frame_transforms::aircraft_to_baselink_body_frame(acceleration_frd);
    
    // Предсказание с фактическими измерениями
    predict(dt, angular_velocity_flu, acceleration_flu);
    
    // Формирование вектора измерений для коррекции
    Eigen::VectorXd measurement(6);
    measurement.segment<3>(0) = angular_velocity_flu;
    measurement.segment<3>(3) = acceleration_flu;
    
    // Коррекция
    correct(measurement);
}

Eigen::Vector3d EKFEstimator::getPosition() const {
    return state_.segment<3>(0);
}

Eigen::Quaterniond EKFEstimator::getOrientation() const {
    // Возвращаем кватернион в формате (w, x, y, z)
    return Eigen::Quaterniond(state_(6), state_(3), state_(4), state_(5));
}

Eigen::Vector3d EKFEstimator::getVelocity() const {
    return state_.segment<3>(7);
}

Eigen::MatrixXd EKFEstimator::getStateCovariance() const {
    return P_;
}

} // namespace imu_kalman_filter