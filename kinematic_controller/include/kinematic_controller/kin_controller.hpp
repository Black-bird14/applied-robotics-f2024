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
using namespace Eigen;

class KinematicController{
public:
    KinematicController(ros::NodeHandle& nh);
    bool readParameters();
    void run();
private:
    void jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states);
    void computeForwardKinematics();
    void computeXdot();
    void computeInverseKinematics();
    void computePseudoInverse(const MatrixXd& J);

    int loop_rate_;
    int k_att;
    bool redundancy;
    double max_vel;
    int n_joints_;
    string urdf_path;
    string ee_pose_topic;
    string ee_twist_topic;
    string pose_sub_topic;


    VectorXd joint_angles_; // Array to store link lengths
    VectorXd q_dots_;
    VectorXd new_q_dots_;
    VectorXd x_dots_;
    Vector3d ee_pose_;
    Matrix3d ee_rotation_;
    Quaterniond  ee_quaternion_;
    Vector3d angular_vels_ = Vector3d::Zero();
    MatrixXd J_linear_;
    MatrixXd pIJ_linear_;
    MatrixXd J_;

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