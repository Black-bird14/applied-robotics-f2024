#ifndef POSE_CONTROLLER_HPP
#define POSE_CONTROLLER_HPP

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
#include <highlevel_msgs/SetKD.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64MultiArray.h>
#include <tf/tf.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>

using namespace std;
using namespace Eigen;
using namespace pinocchio;

class PoseController{
public:
    PoseController(ros::NodeHandle& nh);
    bool readParameters();
    void run();
private:
    void jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states);
    void poseRef_callback(const std_msgs::Float64MultiArray::ConstPtr& reference_pose);
    void jointVel_callback(const std_msgs::Float64MultiArray::ConstPtr& ref_vel);
    void ee_poseRef_callback(const geometry_msgs::Pose::ConstPtr& reference_pose);
    void ee_twistRef_callback(const geometry_msgs::Twist::ConstPtr& reference_twist);
    bool set_LinPD_callback(highlevel_msgs::SetKD::Request  &req, highlevel_msgs::SetKD::Response &res);
    bool setPD_callback(highlevel_msgs::SetKD::Request  &req, highlevel_msgs::SetKD::Response &res);

    void computeForwardKinematics();
    void computeXdot();
    void computePseudoInverse();

    void computeX_acc_cmd();
    void computeTorques();
    void computeWrench();

    bool received_joint_states_ = false;
    bool received_ref_pose_ = false;
    bool received_ref_vel_ = false;
    int loop_rate_;
    bool redundancy;
    bool orientation;
    double max_vel;
    int n_joints_;
    double k_task;
    double d_task;
    double k_joint;
    double d_joint;
    double r, p, y;
    string urdf_path;
    string jS_sub_topic;
    string vref_sub_topic;
    string pref_sub_topic;
    string xdot_ref_sub_topic;
    string xref_sub_topic;
    string fbkT_pub_topic;
    string fbkP_pub_topic;
    string ee_pose_topic;
    string ee_twist_topic;
    string jTorque_pub_topic;

    std_msgs::Float64MultiArray torques_;
    pinocchio::SE3 ee_pose_;
    Vector3d ee_fbk_pose_;
    Matrix3d ee_rotation_;
    //Quaterniond  ee_quaternion_;

    MatrixXd linear_jacobian_;
    MatrixXd Tlinear_jacobian_;//Transposed linear jacobian
    MatrixXd linear_pseudo_inverse_;//linear pseudo inverse
    MatrixXd Tlinear_pseudo_inverse_;//pseudo inverse of transpose linear Jacobian
    MatrixXd pseudo_inverse_;//pseudo inverse of full Jacobian
    MatrixXd Tpseudo_inverse_;//pseudo inverse of transpose Jacobian
    MatrixXd jacobian_;
    MatrixXd jacobian_transpose_;//Transposed jacobian
    MatrixXd jacobian_deriv_;
    MatrixXd I_;
    VectorXd ee_fbk_vel_;//x dot fbk
    VectorXd ee_ref_vel_;//x dot ref
    VectorXd ee_ref_pos_;//x ref
    VectorXd ee_fbk_pos_;//x fbk
    tf2::Quaternion ee_fbk_quat_;
    tf2::Quaternion ee_ref_quat_;

    VectorXd joint_fbk_pos_;//q_fbk
    VectorXd joint_fbk_vel_;//q dot fbk
    VectorXd joint_ref_vel_;
    VectorXd joint_ref_pos_;//q_ref
    VectorXd joint_cmd_acc_;//q_dot_dot_cmd
    VectorXd joint_ref_acc_;//q_dot_dot_ref
    VectorXd ee_cmd_acc_;//x_dot_dot_cmd
    VectorXd ee_ref_acc_;//x_dot_dot_ref
    VectorXd h_;
    VectorXd tau_;
    MatrixXd M_;

    MatrixXd lambda_;
    VectorXd ee_wrench_;
    VectorXd eta_;
    MatrixXd Minv_;
    VectorXd tau_joint_;
    VectorXd tau_task_;
    VectorXd tau_null_;
    MatrixXd P_;

    pinocchio::Model model_ ;
    pinocchio::Data data_;
    pinocchio::JointIndex ee_id_;

    geometry_msgs::Twist twist_;
    geometry_msgs::Pose pose_;

    ros::NodeHandle nh_;
    ros::ServiceServer Jservice_;
    ros::ServiceServer Eservice_;
    ros::Subscriber jS_subscriber_;
    ros::Subscriber refV_subscriber_;
    ros::Subscriber refP_subscriber_;
    ros::Subscriber eeT_subscriber_;
    ros::Subscriber eeP_subscriber_;
    ros::Publisher ee_pose_pub_;
    ros::Publisher ee_twist_pub_;
    ros::Publisher joint_torque_pub_;

};

#endif
