#ifndef KIN_CONTROLLER_HPP
#define KIN_CONTROLLER_HPP

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/compute-all-terms.hpp>
#include "pinocchio/algorithm/joint-configuration.hpp"
#include <pinocchio/math/rpy.hpp>

#include <ros/ros.h>
#include <highlevel_msgs/MoveTo.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/JointState.h>
#include <cmath>

using namespace std;


class KinematicController{
public:
    KinematicController(); //Constructor
    void run();
private:
    void jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states);
    void computeForwardKinematics();
    void computeLinearVel();
    void computeInverseKinematics();

    int loop_rate_;
    //double link_lengths[7]; // Array to store link lengths
    int n_joints_;

    Eigen::VectorXd joint_angles_; // Array to store link lengths
    Eigen::VectorXd q_dots_;
    Eigen::VectorXd x_dots_;
    Eigen::Vector3d ee_pose_;
    Eigen::Matrix3d ee_rotation_;
    Eigen::Quaterniond  ee_quaternion_;
    Eigen::Vector3d angular_vels_ = Eigen::Vector3d::Zero();
    Eigen::MatrixXd J_linear_;
    Eigen::MatrixXd J_;

    pinocchio::Model model_;  // Pinocchio model object
    pinocchio::Data data_;    // Pinocchio data object associated with the model
    pinocchio::JointIndex ee_id_;

    geometry_msgs::Twist twist_;
    geometry_msgs::Pose pose_;

    ros::NodeHandle nh_;  // ROS node handle
    ros::Subscriber subscriber_; // ROS subscriber
    ros::Publisher ee_pose_pub_;
    ros::Publisher ee_twist_pub_;
};

#endif