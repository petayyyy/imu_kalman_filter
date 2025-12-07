import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Путь к директории пакета
    pkg_dir = get_package_share_directory('imu_kalman_filter')
       
    # Параметры инициализации
    declare_initial_position_cmd = DeclareLaunchArgument(
        'initial_position',
        default_value='[0.0, 0.0, 0.0]',
        description='Начальная позиция [x, y, z] в метрах.'
    )
    
    declare_initial_orientation_cmd = DeclareLaunchArgument(
        'initial_orientation',
        default_value='[0.0, 0.0, 0.0, 1.0]',
        description='Начальная ориентация в виде кватерниона [x, y, z, w].'
    )
    
    declare_initial_velocity_cmd = DeclareLaunchArgument(
        'initial_velocity',
        default_value='[0.0, 0.0, 0.0]',
        description='Начальная скорость [vx, vy, vz] в м/с.'
    )
    
    # Параметры ковариаций
    declare_process_noise_covariance_cmd = DeclareLaunchArgument(
        'process_noise_covariance',
        default_value='0.1',
        description='Ковариационная матрица шума процесса Q.'
    )
    
    declare_measurement_noise_covariance_cmd = DeclareLaunchArgument(
        'measurement_noise_covariance',
        default_value='0.01',
        description='Ковариационная матрица шума измерений R.'
    )
    
    # Параметры фреймов
    declare_frame_id_cmd = DeclareLaunchArgument(
        'frame_id',
        default_value='map',
        description='Имя системы координат для одометрии.'
    )
    
    declare_child_frame_id_cmd = DeclareLaunchArgument(
        'child_frame_id',
        default_value='base_link',
        description='Имя дочерней системы координат для одометрии.'
    )
    
    # Параметры IMU (оставляем без изменений)
    declare_imu_noise_acceleration_cmd = DeclareLaunchArgument(
        'imu_noise_acceleration',
        default_value='0.05',
        description='Шум ускорения IMU (м/с^2).'
    )
    
    declare_imu_noise_angular_velocity_cmd = DeclareLaunchArgument(
        'imu_noise_angular_velocity',
        default_value='0.01',
        description='Шум угловой скорости IMU (рад/с).'
    )
    
    declare_imu_bias_correlation_time_cmd = DeclareLaunchArgument(
        'imu_bias_correlation_time',
        default_value='1000.0',
        description='Время корреляции смещения IMU (с).'
    )
    
    # Параметры фильтрации (оставляем без изменений)
    declare_update_rate_cmd = DeclareLaunchArgument(
        'update_rate',
        default_value='200.0',
        description='Частота обновления фильтра (Гц).'
    )
      
    declare_complementary_filter_tau_cmd = DeclareLaunchArgument(
        'complementary_filter_tau',
        default_value='0.5',
        description='Постоянная времени комплементарного фильтра (с).'
    )
       
    # Запуск узла EKF с параметрами
    ekf_node = Node(
        package='imu_kalman_filter',
        executable='imu_ekf_node',
        name='imu_ekf_node',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'initial_position': LaunchConfiguration('initial_position')},
            {'initial_orientation': LaunchConfiguration('initial_orientation')},
            {'initial_velocity': LaunchConfiguration('initial_velocity')},
            {'process_noise_covariance': LaunchConfiguration('process_noise_covariance')},
            {'measurement_noise_covariance': LaunchConfiguration('measurement_noise_covariance')},
            {'frame_id': LaunchConfiguration('frame_id')},
            {'child_frame_id': LaunchConfiguration('child_frame_id')},
            {'imu_noise_acceleration': LaunchConfiguration('imu_noise_acceleration')},
            {'imu_noise_angular_velocity': LaunchConfiguration('imu_noise_angular_velocity')},
            {'imu_bias_correlation_time': LaunchConfiguration('imu_bias_correlation_time')},
            {'update_rate': LaunchConfiguration('update_rate')},
            {'complementary_filter_tau': LaunchConfiguration('complementary_filter_tau')},
        ]
    )
    
    # Сборка launch описания
    ld = LaunchDescription()
    
    # Добавление объявлений параметров
    ld.add_action(declare_initial_position_cmd)
    ld.add_action(declare_initial_orientation_cmd)
    ld.add_action(declare_initial_velocity_cmd)
    ld.add_action(declare_process_noise_covariance_cmd)
    ld.add_action(declare_measurement_noise_covariance_cmd)
    ld.add_action(declare_frame_id_cmd)
    ld.add_action(declare_child_frame_id_cmd)
    ld.add_action(declare_imu_noise_acceleration_cmd)
    ld.add_action(declare_imu_noise_angular_velocity_cmd)
    ld.add_action(declare_imu_bias_correlation_time_cmd)
    ld.add_action(declare_update_rate_cmd)
    ld.add_action(declare_complementary_filter_tau_cmd)
    
    # Добавление узлов
    ld.add_action(ekf_node)
   
    return ld