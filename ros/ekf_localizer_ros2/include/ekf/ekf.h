#ifndef EKF_H_
#define EKF_H_
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <std_msgs/msg/bool.hpp>
#include "nav_msgs/msg/path.hpp"

#include <tf2/utils.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <Eigen/Dense>

class EKF : public rclcpp::Node
{
public:
	EKF();
	~EKF();
	void process();

private:
	void ndt_pose_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
	void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
	void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
	void gps_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);
	void navsat_callback(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
	void initialpose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);
	
	void initialize(double x,double y,double z,double roll,double pitch,double yaw);
	void set_pose(double x,double y,double z,double roll,double pitch,double yaw);
	void calc_rpy_from_quat(geometry_msgs::msg::Quaternion q,double& roll,double& pitch,double& yaw);
	
	void motion_update_3DoF(double dt);
	void motion_update_6DoF(double dt);
	void motion_update(double dt);
	void motion_update_by_imu(double dt);
	bool transform_imu_data(const sensor_msgs::msg::Imu& imu_in, Eigen::Vector3d& omega_base, Eigen::Vector3d& acc_base);
	void motion_update_by_odom(double dt);
	void measurement_update_3DoF();
	
	void publish_ekf_pose(bool force = false);

	double normalize_angle(double angle);
	double calc_yaw_from_quat(geometry_msgs::msg::Quaternion q);
	geometry_msgs::msg::Quaternion rpy_to_msg(double roll,double pitch,double yaw);
	Eigen::Matrix3d calc_rotation_matrix(Eigen::Vector3d euler_angle);
	Eigen::VectorXd measurement_function(Eigen::VectorXd x,Eigen::MatrixXd h);
	void measurement_update_gps();
	bool has_current_rtk_fix() const;
	bool check_mahalanobis_distance(geometry_msgs::msg::PoseStamped ekf_pose, geometry_msgs::msg::PoseStamped ndt_pose);
	bool check_ekf_covariance(geometry_msgs::msg::PoseStamped ekf_pose);
	void reset_ekf(double x, double y, double yaw);

	// GPS高精度リスポーン関連の関数
	bool is_gps_fix_quality(const geometry_msgs::msg::PoseWithCovarianceStamped& gps_pose);
	bool should_gps_respawn(const geometry_msgs::msg::PoseWithCovarianceStamped& gps_pose);
	void gps_gradual_respawn(double gps_x, double gps_y);
	void update_odometry_reference(double dx, double dy);

	rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr gps_pose_sub_;
	rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr navsat_sub_;
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr ndt_pose_sub_;
	rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
	rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;

	rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ekf_pose_pub_;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

	std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
	std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
	std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

	bool use_imu_tf_ = true;
	bool has_imu_tf_ = false;
	double imu_yaw_sign_ = -1.0;
	bool imu_tf_warned_ = false;
	Eigen::Matrix3d imu_to_base_rot_ = Eigen::Matrix3d::Identity();

	nav_msgs::msg::Odometry odom_;
	nav_msgs::msg::Odometry last_odom_pose;
	Eigen::Vector3d last_odom_eigen = Eigen::Vector3d::Zero();
	geometry_msgs::msg::PoseStamped ndt_pose_;
	geometry_msgs::msg::PoseStamped ekf_pose_;
	sensor_msgs::msg::Imu imu_;
	rclcpp::Time now_time_odom_;
	rclcpp::Time last_time_odom_;
	rclcpp::Time now_time_imu_;
	rclcpp::Time last_time_imu_;
	rclcpp::Time time_publish_;
	rclcpp::Time last_pose_pub_time_;
	double pose_publish_hz_ = 50.0;

	std_msgs::msg::Bool is_measurement_;
	nav_msgs::msg::Path ekf_pose_trajectry;
	std::vector<geometry_msgs::msg::PoseStamped> poses_;
	geometry_msgs::msg::PoseWithCovarianceStamped gps_pose_;

	std::string ndt_pose_topic_name_;
	std::string imu_topic_name_;
	std::string odom_topic_name_;
	std::string ekf_pose_topic_name_;
	std::string map_frame_id_;
	std::string odom_frame_id_;
	std::string base_link_frame_id_;
	std::string gps_pose_topic_name_;
	std::string navsat_topic_name_;
	std::string initialpose_topic_name_;
	std::string measurement_topic_name_;

	bool suppress_measurements_after_reset_ = false;
	rclcpp::Time measurement_suppress_until_;
	double measurement_suppress_duration_ = 2.0;

	bool has_received_odom_;
	bool has_received_imu_;
	bool has_received_ndt_pose_;
	bool has_received_gps_;
	bool is_odom_tf_;

	bool is_first_odom_ = true;
	bool is_first_imu_ = true;
	bool gps_measurement_enable_ = false;
	bool ndt_measurement_enable_ = false;

	double INIT_X_;
	double INIT_Y_;
	double INIT_Z_;
	double INIT_ROLL_;
	double INIT_PITCH_;
	double INIT_YAW_;
	double INIT_SIGMA_;
	double SIGMA_IMU_;
	double SIGMA_ODOM_;
	double SIGMA_NDT_;
	double MOTION_NOISE_NN_;
	double MOTION_NOISE_NO_;
	double MOTION_NOISE_ON_;
	double MOTION_NOISE_OO_;
	double th_mahalanobis_;
	double th_covariance_;
	double th_pose_covariance_;
	double th_direction_covariance_;
	double dt_;
	double SIGMA_GPS_;
	double SIGMA_GPS_NON_RTK_;
	double ekf_hz_;

	// GPS高精度リスポーン関連のパラメータ
	double gps_high_confidence_threshold_;     // 高信頼GPS判定の標準偏差閾値 [m]
	int gps_high_quality_count_;               // 高品質GPS連続受信カウンタ
	int gps_high_quality_count_threshold_;     // リスポーン判定に必要な連続回数
	double gps_respawn_distance_threshold_;    // リスポーン実行の最小距離差 [m]
	double gps_respawn_max_distance_;          // リスポーン実行の最大許容距離 [m]
	bool gps_respawn_in_progress_;             // リスポーン実行中フラグ
	bool gps_respawn_enable_;
	bool require_rtk_fix_for_respawn_ = true;  // RTK-FIX受信時のみリスポーンを許可
	bool has_received_navsat_ = false;
	bool is_rtk_fixed_ = false;
	rclcpp::Time last_navsat_time_;

	int STATE_SIZE_;
	Eigen::VectorXd X_;
	Eigen::MatrixXd P_;

	bool first_callback_ = true;
	bool is_gps_pose_initialized_ = false;
	bool is_gps_yaw_initialized_ = false;
	bool gps_auto_init_enable_ = true;
	bool gps_auto_yaw_init_enable_ = true;
	double gps_init_yaw_min_distance_ = 0.5;
	double gps_init_ref_x_ = 0.0;
	double gps_init_ref_y_ = 0.0;
	double gps_init_ref_z_ = 0.0;
	double odom_accum_since_gps_init_ = 0.0;
	double yaw_accum_since_gps_init_ = 0.0;
	geometry_msgs::msg::Point last_position_;
	Eigen::Vector3d last_odom_pose_ = Eigen::Vector3d::Zero();
	double last_odom_yaw_;

	double max_odom_velocity_;           // [m/s]
    double max_odom_angular_velocity_;   // [rad/s]
    double max_imu_angular_velocity_;    // [rad/s]
    double max_ndt_position_jump_;       // [m]
    double max_ndt_yaw_jump_deg_;            // [deg]
};
#endif	// EKF_H_
