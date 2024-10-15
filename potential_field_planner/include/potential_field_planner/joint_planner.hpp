#ifndef JOINT_PLANNER_HPP
#define JOINT_PLANNER_HPP

#include <ros/ros.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64MultiArray.h>
#include <cmath>

using namespace std;
using namespace Eigen;

class JointPlanner{
public:
    JointPlanner(ros::NodeHandle& nh);
    bool readParameters();
    void run();
private:
    void jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states);
    void potentialFields();

    int loop_rate_;
    int k_att;
    int n_joints_;
    vector<double> default_jts_;
    double max_vel;
    string jS_sub_topic;
    string ref_pub_topic;

    std_msgs::Float64MultiArray ref_vel_;
    VectorXd q_fbk_; // Array to store link lengths
    VectorXd q_dots_;
    VectorXd q_tar_;
    VectorXd q_dot_ref_;
    VectorXd q_cmd_;
    VectorXd x_dots_;
    VectorXd x_dot_ref_;
    VectorXd x_ref_;
    Matrix3d ee_rotation_;
    Quaterniond  ee_quaternion_;
    Vector3d angular_vels_;
    MatrixXd J_linear_;
    MatrixXd J_angular_;
    MatrixXd pIJ_linear_;
    MatrixXd J_;

    ros::NodeHandle nh_;
    ros::Subscriber fbK_subscriber_;
    ros::Publisher ref_vel_pub_;
};

#endif