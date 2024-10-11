#ifndef CUBIC_POLYNOMIAL_PLANNER_HPP
#define CUBIC_POLYNOMIAL_PLANNER_HPP

#include <ros/ros.h>
#include <highlevel_msgs/MoveTo.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <cmath>

using namespace std;
using namespace Eigen;

class CubicPolynomialPlanner{
public:
    CubicPolynomialPlanner(ros::NodeHandle& nh); //Constructor
    void update_pose();
private:
    void pose_callback(const geometry_msgs::Pose::ConstPtr &initial_pose);
    bool move_callback(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res);
    ros::ServiceServer service_;  // Service server
    ros::Subscriber subscriber_; // ROS subscriber
    ros::Publisher pose_pub_;
    ros::Publisher twist_pub_;
    ros::NodeHandle& nh_;
    bool update_=false;
    double start_time_;
    double current_time_;
    double target_time_;
    //Eigen::Matrix4d transformation_= Eigen::Matrix4d::Identity();
    //Eigen::Matrix3d rotation_;
    Vector3d target_pos_;
    Vector3d current_pos_;
    Vector3d init_pos_;
    Quaterniond orient_quat_;
};

#endif