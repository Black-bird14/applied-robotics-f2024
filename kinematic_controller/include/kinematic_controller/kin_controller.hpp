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
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64MultiArray.h>
#include <cmath>

using namespace std;
using namespace Eigen;
using namespace pinocchio;

class KinematicController{
public:
    KinematicController(ros::NodeHandle& nh);
    bool readParameters();
    void run();
private:
    void jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states);
    void poseRef_callback(const geometry_msgs::Pose::ConstPtr& reference_pose);
    void jointVel_callback(const std_msgs::Float64MultiArray::ConstPtr& ref_vel);
    void computeForwardKinematics();
    void computeXdot();
    void computeInverseKinematics();
    void computePseudoInverse();

    bool received_joint_states_ = false;
    int loop_rate_;
    int k_att_lin;
    int k_att_ang;
    bool redundancy;
    bool orientation;
    double lin_max_vel;
    double ang_max_vel;
    double joint_max_vel;
    int n_joints_;
    string urdf_path;
    string ee_pose_topic;
    string ee_twist_topic;
    string jS_sub_topic;
    string reF_sub_topic;
    string cmd_pose_topic;
    string joinT_vel_topic;

    std_msgs::Float64MultiArray cmd_positions_;
    VectorXd joint_angles_; // Array to store link lengths
    VectorXd joint_velocity_;//joint velocity q dot
    VectorXd joint_vel_cmd_; // command joint velocity q dot cmd
    VectorXd joint_vel_0_; // q dot 0
    VectorXd joint_pos_cmd_; //command joint position
    VectorXd ee_velocity_; // end effector velocity x dot
    VectorXd ee_vel_ref_; //reference end effector velocity x dot ref
    pinocchio::SE3 ee_ref_pose_; // reference end effector position x ref
    pinocchio::SE3 ee_pose_;// Transformation matrix
    pinocchio::SE3 error_pose_;
    VectorXd ee_fbk_pose_;
    Matrix3d ee_rotation_;
    Quaterniond  ee_quaternion_;
    MatrixXd linear_jacobian_;
    MatrixXd angular_jacobian_;
    MatrixXd linear_pseudoInverse_;
    MatrixXd pseudoInverse_;
    MatrixXd jacobian_;
    MatrixXd N_;
    MatrixXd I_;

    pinocchio::Model model_ ;
    pinocchio::Data data_;
    pinocchio::JointIndex ee_id_;

    geometry_msgs::Twist twist_;
    geometry_msgs::Pose pose_;

    ros::NodeHandle nh_;
    ros::Subscriber jS_subscriber_;
    ros::Subscriber reF_subscriber_;
    ros::Subscriber jVel_subscriber_;
    ros::Publisher ee_pose_pub_;
    ros::Publisher ee_twist_pub_;
    ros::Publisher cmdPos_pub_;
};

#endif