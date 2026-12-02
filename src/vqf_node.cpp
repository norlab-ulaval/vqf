// ROS 2 node wrapping VQF.
//
// Sub: imu/data_raw (sensor_msgs/Imu), imu/mag (sensor_msgs/MagneticField, optional)
// Pub: imu/data (sensor_msgs/Imu): the input message with orientation (in world_frame) filled in.
// TF:  fixed_frame -> imu frame, if publish_tf. fixed_frame is assumed aligned with world_frame.
//
// The sampling time is measured from the first two imu/data_raw stamps, so the first message gives no output.
// The orientation is 9D (heading from the magnetometer) once a magnetometer message was received, otherwise 6D.

#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include "vqf.hpp"

class VqfNode : public rclcpp::Node {
  public:
    VqfNode() : Node("vqf") {
        use_mag_ = declare_parameter("use_mag", true);
        publish_tf_ = declare_parameter("publish_tf", true);
        fixed_frame_ = declare_parameter("fixed_frame", std::string("odom"));
        const std::string world_frame = declare_parameter("world_frame", std::string("enu"));

        // All VQFParams, defaults come from the struct.
        auto param = [this](const char* name, auto& field) { field = declare_parameter(name, field); };
        param("tau_acc", params_.tauAcc);
        param("tau_mag", params_.tauMag);
        param("motion_bias_est_enabled", params_.motionBiasEstEnabled);
        param("rest_bias_est_enabled", params_.restBiasEstEnabled);
        param("mag_dist_rejection_enabled", params_.magDistRejectionEnabled);
        param("bias_sigma_init", params_.biasSigmaInit);
        param("bias_forgetting_time", params_.biasForgettingTime);
        param("bias_clip", params_.biasClip);
        param("bias_sigma_motion", params_.biasSigmaMotion);
        param("bias_vertical_forgetting_factor", params_.biasVerticalForgettingFactor);
        param("bias_sigma_rest", params_.biasSigmaRest);
        param("rest_min_t", params_.restMinT);
        param("rest_filter_tau", params_.restFilterTau);
        param("rest_th_gyr", params_.restThGyr);
        param("rest_th_acc", params_.restThAcc);
        param("mag_current_tau", params_.magCurrentTau);
        param("mag_ref_tau", params_.magRefTau);
        param("mag_norm_th", params_.magNormTh);
        param("mag_dip_th", params_.magDipTh);
        param("mag_new_time", params_.magNewTime);
        param("mag_new_first_time", params_.magNewFirstTime);
        param("mag_new_min_gyr", params_.magNewMinGyr);
        param("mag_min_undisturbed_time", params_.magMinUndisturbedTime);
        param("mag_max_rejection_time", params_.magMaxRejectionTime);
        param("mag_rejection_factor", params_.magRejectionFactor);

        // VQF's world frame has x towards magnetic north and z up (NWU); rotate it to the requested frame.
        if (world_frame == "enu")
            to_world_.setRPY(0, 0, M_PI / 2);
        else if (world_frame == "ned")
            to_world_.setRPY(M_PI, 0, 0);
        else if (world_frame == "nwu")
            to_world_.setRPY(0, 0, 0);
        else
            throw std::runtime_error("world_frame must be enu, ned or nwu");

        pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
        if (publish_tf_)
            tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        if (use_mag_)
            mag_sub_ = create_subscription<sensor_msgs::msg::MagneticField>(
                "imu/mag", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::MagneticField::ConstSharedPtr m) {
                    mag_[0] = m->magnetic_field.x;
                    mag_[1] = m->magnetic_field.y;
                    mag_[2] = m->magnetic_field.z;
                    have_mag_ = true;
                });
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "imu/data_raw", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(*m); });
    }

  private:
    void onImu(const sensor_msgs::msg::Imu& in) {
        const rclcpp::Time stamp(in.header.stamp);
        if (!vqf_) {
            const double dt = last_stamp_.nanoseconds() ? (stamp - last_stamp_).seconds() : 0.0;
            last_stamp_ = stamp;
            if (dt <= 0.0 || dt > 1.0)
                return;
            vqf_ = std::make_unique<VQF>(params_, dt);
        }

        const double gyr[3] = {in.angular_velocity.x, in.angular_velocity.y, in.angular_velocity.z};
        const double acc[3] = {in.linear_acceleration.x, in.linear_acceleration.y, in.linear_acceleration.z};
        double q[4];
        if (have_mag_) {
            vqf_->update(gyr, acc, mag_);
            vqf_->getQuat9D(q);
        } else {
            vqf_->update(gyr, acc);
            vqf_->getQuat6D(q);
        }

        tf2::Quaternion orientation = to_world_ * tf2::Quaternion(q[1], q[2], q[3], q[0]);
        orientation.normalize();

        sensor_msgs::msg::Imu out = in;
        out.orientation.x = orientation.x();
        out.orientation.y = orientation.y();
        out.orientation.z = orientation.z();
        out.orientation.w = orientation.w();
        pub_->publish(out);

        if (tf_pub_) {
            geometry_msgs::msg::TransformStamped ts;
            ts.header.stamp = in.header.stamp;
            ts.header.frame_id = fixed_frame_;
            ts.child_frame_id = in.header.frame_id;
            ts.transform.rotation = out.orientation;
            tf_pub_->sendTransform(ts);
        }
    }

    VQFParams params_;
    std::unique_ptr<VQF> vqf_;
    tf2::Quaternion to_world_;
    std::string fixed_frame_;
    bool use_mag_, publish_tf_;
    rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
    double mag_[3] = {0, 0, 0};
    bool have_mag_ = false;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr mag_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VqfNode>());
    rclcpp::shutdown();
    return 0;
}
