#ifndef JOINT_PLANNER_HPP
#define JOINT_PLANNER_HPP

#include <ros/ros.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64MultiArray.h>
#include <geometry_msgs/Pose.h>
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
    string vref_pub_topic;
    string pref_pub_topic;
    bool received_states_;

    std_msgs::Float64MultiArray ref_vel_;
    std_msgs::Float64MultiArray ref_pose_;
    VectorXd q_fbk_;
    VectorXd q_dots_;
    VectorXd q_tar_;
    VectorXd q_dot_ref_;
    VectorXd q_cmd_;

    ros::NodeHandle nh_;
    ros::Subscriber fbK_subscriber_;
    ros::Publisher ref_vel_pub_;
    ros::Publisher ref_pos_pub_;
};

#endif