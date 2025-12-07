#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "imu_kalman_filter/ekf_estimator.hpp"
#include "imu_kalman_filter/imu_processor.hpp"
#include <px4_ros_com/frame_transforms.h>
#include <vector>
#include <string>

using namespace std::chrono_literals;

class IMUEKFNode : public rclcpp::Node {
public:
    IMUEKFNode() : Node("imu_ekf_node") {
        // Загрузка параметров
        declare_parameters();
        
        // Настройка QoS для топика IMU
        rclcpp::QoS qos_sensor_data(10);
        qos_sensor_data.best_effort();
        qos_sensor_data.keep_last(10);
        
        // Подписка на топик IMU
        imu_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
            "/fmu/out/sensor_combined", qos_sensor_data,
            std::bind(&IMUEKFNode::imuCallback, this, std::placeholders::_1));
        
        // Публикация отфильтрованных данных IMU
        filtered_imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "/filtered/imu/data", 10);
        
        // Публикация одометрии
        odometry_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "/filtered/odometry", 10);
        
        // Инициализация EKF
        initialize_ekf();
        
        RCLCPP_INFO(this->get_logger(), "IMU EKF Node initialized with PX4 ROS 2 transforms");
    }
    
private:
    void declare_parameters() {
        // Объявление параметров с значениями по умолчанию
        this->declare_parameter("initial_position", std::vector<double>{0.0, 0.0, 0.0});
        this->declare_parameter("initial_orientation", std::vector<double>{0.0, 0.0, 0.0, 1.0});
        this->declare_parameter("initial_velocity", std::vector<double>{0.0, 0.0, 0.0});
        this->declare_parameter("process_noise_covariance", 0.1);
        this->declare_parameter("measurement_noise_covariance", 0.01);
        this->declare_parameter("frame_id", "map");
        this->declare_parameter("child_frame_id", "base_link");
        this->declare_parameter("imu_noise_acceleration", 0.05);
        this->declare_parameter("imu_noise_angular_velocity", 0.01);
        this->declare_parameter("imu_bias_correlation_time", 1000.0);
        this->declare_parameter("update_rate", 200.0);
        this->declare_parameter("complementary_filter_tau", 0.5);
    }
    
    void initialize_ekf() {
        // Получение параметров
        std::vector<double> initial_position;
        std::vector<double> initial_orientation;
        std::vector<double> initial_velocity;
        double process_noise_covariance;
        double measurement_noise_covariance;
        double imu_noise_acceleration;
        double imu_noise_angular_velocity;
        
        this->get_parameter("initial_position", initial_position);
        this->get_parameter("initial_orientation", initial_orientation);
        this->get_parameter("initial_velocity", initial_velocity);
        this->get_parameter("process_noise_covariance", process_noise_covariance);
        this->get_parameter("measurement_noise_covariance", measurement_noise_covariance);
        this->get_parameter("imu_noise_acceleration", imu_noise_acceleration);
        this->get_parameter("imu_noise_angular_velocity", imu_noise_angular_velocity);
        
        // Проверка размеров векторов
        if (initial_position.size() < 3) {
            RCLCPP_WARN(this->get_logger(), "Invalid initial_position size (%zu), using default [0, 0, 0]", initial_position.size());
            initial_position = {0.0, 0.0, 0.0};
        }
        
        if (initial_orientation.size() < 4) {
            RCLCPP_WARN(this->get_logger(), "Invalid initial_orientation size (%zu), using default [0, 0, 0, 1]", initial_orientation.size());
            initial_orientation = {0.0, 0.0, 0.0, 1.0};
        }
        
        if (initial_velocity.size() < 3) {
            RCLCPP_WARN(this->get_logger(), "Invalid initial_velocity size (%zu), using default [0, 0, 0]", initial_velocity.size());
            initial_velocity = {0.0, 0.0, 0.0};
        }
        
        // Инициализация EKF с параметрами
        Eigen::Vector3d pos(initial_position[0], initial_position[1], initial_position[2]);
        Eigen::Quaterniond quat(initial_orientation[3], initial_orientation[0], 
                               initial_orientation[1], initial_orientation[2]);
        Eigen::Vector3d vel(initial_velocity[0], initial_velocity[1], initial_velocity[2]);
        
        // Настройка матриц ковариации на основе параметров
        Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(10, 10) * process_noise_covariance;
        Q.block<3, 3>(0, 0) *= 0.1;  // Позиция
        Q.block<4, 4>(3, 3) *= 0.01; // Ориентация
        Q.block<3, 3>(7, 7) *= 0.5;  // Скорость
        
        Eigen::MatrixXd R = Eigen::MatrixXd::Identity(6, 6) * measurement_noise_covariance;
        R.block<3, 3>(0, 0) *= 1.0;  // Угловая скорость
        R.block<3, 3>(3, 3) *= 10.0; // Линейное ускорение
        
        ekf_estimator_.initialize(pos, quat, vel, Q, R);
        
        // Получение других параметров
        this->get_parameter("frame_id", frame_id_);
        this->get_parameter("child_frame_id", child_frame_id_);
        this->get_parameter("update_rate", update_rate_);
        this->get_parameter("complementary_filter_tau", complementary_filter_tau_);
        
        dt_ = 1.0 / update_rate_;
    }
    
    void imuCallback(const px4_msgs::msg::SensorCombined::SharedPtr msg) {
        // Получение текущего времени
        auto current_time = this->now();
        
        // Вычисление временного шага
        if (last_imu_time_.nanoseconds() != 0) {
            double dt = (current_time - last_imu_time_).seconds();
            
            // Обновление EKF
            ekf_estimator_.update(*msg, dt);
        } else {
            // Первый вызов - просто сохраняем время
            last_imu_time_ = current_time;
            return;
        }
        
        last_imu_time_ = current_time;
        
        // Получение оценок состояния
        Eigen::Vector3d position = ekf_estimator_.getPosition();
        Eigen::Quaterniond orientation = ekf_estimator_.getOrientation();
        Eigen::Vector3d velocity = ekf_estimator_.getVelocity();
        
        // Публикация отфильтрованных данных IMU
        sensor_msgs::msg::Imu filtered_imu = imu_processor_.convertToROS2(*msg);
        
        // Обновление ориентации в отфильтрованных данных
        filtered_imu.orientation.x = orientation.x();
        filtered_imu.orientation.y = orientation.y();
        filtered_imu.orientation.z = orientation.z();
        filtered_imu.orientation.w = orientation.w();
        
        // Заполнение ковариации ориентации
        Eigen::MatrixXd state_cov = ekf_estimator_.getStateCovariance();
        if (state_cov.rows() >= 10 && state_cov.cols() >= 10) {
            for (int i = 0; i < 3; i++) {
                filtered_imu.orientation_covariance[i*3 + i] = state_cov(i+3, i+3);
            }
        }
        
        filtered_imu_pub_->publish(filtered_imu);
        
        // Публикация одометрии
        nav_msgs::msg::Odometry odometry = imu_processor_.createOdometry(
            position, orientation, velocity, current_time, frame_id_, child_frame_id_);
        
        odometry_pub_->publish(odometry);
    }
    
    rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr filtered_imu_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
    
    imu_kalman_filter::EKFEstimator ekf_estimator_;
    imu_kalman_filter::IMUProcessor imu_processor_;
    rclcpp::Time last_imu_time_;
    
    std::string frame_id_ = "map";
    std::string child_frame_id_ = "base_link";
    double update_rate_ = 200.0;
    double dt_ = 0.005; // 1/200
    double complementary_filter_tau_ = 0.5;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<IMUEKFNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}