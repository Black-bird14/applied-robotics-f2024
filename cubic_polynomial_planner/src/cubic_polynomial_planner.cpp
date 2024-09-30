#include "cubic_polynomial_planner/cubic_polynomial_planner.hpp"

using namespace std;
CubicPolynomialPlanner::CubicPolynomialPlanner(){
    target_time_=1.0; // Set to a valid initial value
    target_pos_ = Eigen::Vector3d::Zero();
    init_pos_ = Eigen::Vector3d::Zero();
    current_pos_ = Eigen::Vector3d::Zero();
    orient_quat_ = Eigen::Quaterniond::Identity();
    service_ = nh_.advertiseService("pose_planner/move_to", &CubicPolynomialPlanner::move_callback, this);
    pose_pub_ = nh_.advertise<geometry_msgs::Pose>("/firefly/command/pose", 2);
    twist_pub_ = nh_.advertise<geometry_msgs::Twist>("/firefly/command/twist", 2);
    subscriber_ = nh_.subscribe("/firefly/ground_truth/pose", 2, &CubicPolynomialPlanner::pose_callback, this);
    ROS_INFO_STREAM("Node initialised.");
}

bool CubicPolynomialPlanner::move_callback(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res){

    if (req.z<=0) {
      res.success = false;
      ROS_INFO_STREAM("Cannot move to zero, drone will crash :/");
      return false;
    }
    else{
      target_pos_(0) = req.x;
      target_pos_(1) = req.y;
      target_pos_(2) = req.z;
      // Store the start time when the movement begins
      start_time_ = ros::Time::now().toSec();
      current_time_ = 0.0;  // Reset the current time
	  update_=true;
      ROS_INFO("Success.");
      res.success = true;
      return true;
    }
}
void CubicPolynomialPlanner::pose_callback(const geometry_msgs::Pose::ConstPtr& initial_pose){
  //current_time_ = ros::Time::now().toSec() - start_time_; // get current time in second
  // Check that the elapsed time doesn't exceed the target time
  //current_time_ = clamp(current_time_, 0.0, target_time_);

  // Store the position values in class attributes
  init_pos_(0) = initial_pose->position.x;
  init_pos_(1) = initial_pose->position.y;
  init_pos_(2) = initial_pose->position.z;
  // Store the orientation values in class attributes
  orient_quat_.coeffs()(0) = initial_pose->orientation.x;
  orient_quat_.coeffs()(1) = initial_pose->orientation.y;
  orient_quat_.coeffs()(2) = initial_pose->orientation.z;
  orient_quat_.coeffs()(3) = initial_pose->orientation.w;
  orient_quat_.normalize();

  //rotation_ = orient_quat_.normalized().toRotationMatrix();
  //transformation_.block<3, 3>(0, 0) = rotation_;
  //transformation_.block<3, 1>(3, 3) = init_pos_;
}
void CubicPolynomialPlanner::update_pose(){
  if (!update_) {
        return; // Do not publish anything until a valid move is requested
    }
  current_time_ = ros::Time::now().toSec() - start_time_;
  // Check if the move is completed (i.e., time has reached the target time)
	if (current_time_ > target_time_) {
          current_time_ = target_time_;  // Clamp to target time
          update_ = false;  // Stop updating after reaching the target
}
  // do the computation and publication
  // pose(t) = initial pose + s(t)*( target pose−initial pose)
  //x(t) = x_start + s(t)(x_final - x_start)
  //s(t)= 3/T^2 * t^2 - 2/T^3 t^3
  double time_deriv;
  double time_step;
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d linear_velocity;
  geometry_msgs::Twist twist;
  geometry_msgs::Pose pose;

  time_step = ((3 * pow(current_time_, 2))/pow(target_time_, 2)) - ((2 * pow(current_time_, 3))/pow(target_time_, 3));

  current_pos_= init_pos_ + (time_step * (target_pos_ - init_pos_));

  //twist
  // v(t) = s dot(t) * (p_final-p_start)
  // s dot(t) = 6t/T^2 - 6t^2/T^3

  time_deriv = ((6 * current_time_)/pow(target_time_, 2)) - ((6 * pow(current_time_, 2))/pow(target_time_, 3));
  linear_velocity = time_deriv * (target_pos_ - init_pos_);
  //double max_velocity = 1.0;  // Adjust based on drone's capabilities
  //linear_velocity = linear_velocity.cwiseMin(max_velocity).cwiseMax(-max_velocity);
  ROS_DEBUG_STREAM("Current time: " << current_time_ << ", Time step: " << time_step);
  ROS_DEBUG_STREAM("Current Position: [" << current_pos_(0) << ", " << current_pos_(1) << ", " << current_pos_(2) << "]");
  ROS_DEBUG_STREAM("Velocity: [" << linear_velocity(0) << ", " << linear_velocity(1) << ", " << linear_velocity(2) << "]");

  twist.linear.x = linear_velocity(0);
  twist.linear.y = linear_velocity(1);
  twist.linear.z = linear_velocity(2);
  twist.angular.x = angular_velocity(0);
  twist.angular.y = angular_velocity(1);
  twist.angular.z = angular_velocity(2);

  pose.position.x = current_pos_(0);
  pose.position.y = current_pos_(1);
  pose.position.z = current_pos_(2);
  pose.orientation.x = orient_quat_.coeffs()(0);
  pose.orientation.y = orient_quat_.coeffs()(1);
  pose.orientation.z = orient_quat_.coeffs()(2);
  pose.orientation.w = orient_quat_.coeffs()(3);

  twist_pub_.publish(twist);
  pose_pub_.publish(pose);

}
int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "pose_planner");

    // Create an object of the MyRosNode class
    CubicPolynomialPlanner planner_node;

    // Set loop rate for publishing messages
    ros::Rate loop_rate(500); // 500 Hz

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
    while (ros::ok())
    {
        ros::spinOnce();               // Call callback if any message received
        planner_node.update_pose();
        loop_rate.sleep();             // Sleep for the remaining time
    }

    return 0;
}
