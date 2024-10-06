#ifndef CUBIC_POLYNOMIAL_PLANNER_HPP
#define CUBIC_POLYNOMIAL_PLANNER_HPP

#include <ros/ros.h>
#include <highlevel_msgs/MoveTo.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <cmath>



class KinematicController{
public:
    KinematicController(); //Constructor
    void update_pose();
private:
    void pose_callback(const geometry_msgs::Pose::ConstPtr &initial_pose);
    bool move_callback(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res);
    ros::NodeHandle nh_;  // ROS node handle
    ros::Subscriber subscriber_; // ROS subscriber
    ros::Publisher ee_pose_pub_;
    ros::Publisher ee_twist_pub_;
    Eigen::Vector3d pose_;
    Eigen::Quaterniond orient_quat_;
};

#endif