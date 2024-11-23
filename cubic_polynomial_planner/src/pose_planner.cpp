#include "cubic_polynomial_planner/pose_planner.hpp"

CubicPolynomialPlanner::CubicPolynomialPlanner(ros::NodeHandle& nh) : nh_(nh){
  	update_ = false;
    update_ori_ = false;
    init_pos_ = Eigen::Vector3d::Zero();
    current_pos_ = Eigen::Vector3d::Zero();
    orient_quat_.setValue(0.0, 0.0, 0.0, 1.0);
    string pose_topic, twist_topic, sub_topic; //
    nh_.getParam("topic_names/ref_hand_pose", pose_topic);
    nh_.getParam("topic_names/ref_hand_twist", twist_topic);
    nh_.getParam("topic_names/fbk_hand_pose", sub_topic);
    nh_.getParam("gen3/linear/default", default_transl_);
    nh_.getParam("gen3/angular/default", default_angular_);
    transl_service_ = nh_.advertiseService("pose_planner/move_to", &CubicPolynomialPlanner::move_callback, this);
    ori_service_ = nh_.advertiseService("pose_planner/move_ori", &CubicPolynomialPlanner::orientation_callback, this);
    pose_pub_ = nh_.advertise<geometry_msgs::Pose>(pose_topic, 2);
    twist_pub_ = nh_.advertise<geometry_msgs::Twist>(twist_topic, 2);
    subscriber_ = nh_.subscribe(sub_topic, 2, &CubicPolynomialPlanner::pose_callback, this);
    //A4--STEP IV
	geometry_msgs::Pose pose;
	pose.position.x = default_transl_[0];
	pose.position.y = default_transl_[1];
	pose.position.z = default_transl_[2];
    //target_pos_(0) = default_transl_[0];
    //target_pos_(1) = default_transl_[1];
    //target_pos_(2) = default_transl_[2];
    tf2::Quaternion q;
    q.setRPY(default_angular_[0], default_angular_[1], default_angular_[2]);
	pose.orientation = tf2::toMsg(q);

	geometry_msgs::Twist twist;
	twist.linear.x = 0.0;
	twist.linear.y = 0.0;
	twist.linear.z = 0.0;
	twist.angular.x = 0.0;
	twist.angular.y = 0.0;
	twist.angular.z = 0.0;

	pose_pub_.publish(pose);
	twist_pub_.publish(twist);
    ROS_INFO_STREAM(" Pose Planner Node initialised.");
    ROS_DEBUG_STREAM("Published defaults from constructor");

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
      target_time_ = req.T;
      // Store the start time when the movement begins
      start_time_ = ros::Time::now().toSec();
      current_time_ = 0.0;  // Reset the current time
      fixed_init_pos_(0) = init_pos_(0);
      fixed_init_pos_(1) = init_pos_(1);
      fixed_init_pos_(2) = init_pos_(2);
	  update_ = true;
      ROS_INFO("Success.");
      res.success = true;
      //ROS_INFO_STREAM("target pos: "<<target_pos_);
      return true;
    }
}

bool CubicPolynomialPlanner::orientation_callback(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res){

    if (req.z<0) {
      res.success = false;
      ROS_INFO_STREAM("Cannot move to zero, drone will crash :/");
      return false;
    }
    else{
      target_ori_rpy_(0) = req.x;
      target_ori_rpy_(1) = req.y;
      target_ori_rpy_(2) = req.z;
      target_quat_.setRPY(target_ori_rpy_(0), target_ori_rpy_(1), target_ori_rpy_(2));
      target_time_ = req.T;
      // Store the start time when the movement begins
      start_time_ = ros::Time::now().toSec();
      current_time_ = 0.0;  // Reset the current time
      init_quat_ = orient_quat_;
        fixed_init_pos_(0) = init_pos_(0);
        fixed_init_pos_(1) = init_pos_(1);
        fixed_init_pos_(2) = init_pos_(2);
	  update_ori_ = true;
      ROS_INFO("Success.");
      res.success = true;
      ROS_INFO_STREAM("Received a service call, now update_ori_ is: "<<update_ori_);
      return true;
    }
}

void CubicPolynomialPlanner::pose_callback(const geometry_msgs::Pose::ConstPtr& initial_pose){
  // Store the position values in class attributes
  init_pos_(0) = initial_pose -> position.x;
  init_pos_(1) = initial_pose -> position.y;
  init_pos_(2) = initial_pose -> position.z;
  tf2::fromMsg(initial_pose -> orientation, orient_quat_) ;
  orient_quat_.normalize();

}


void CubicPolynomialPlanner::publish_defaults(){
  //A4--STEP IV--before service call publish default values
  geometry_msgs::Pose pose;
  pose.position.x = default_transl_[0];
  pose.position.y = default_transl_[1];
  pose.position.z = default_transl_[2];
  tf2::Quaternion q;
  q.setRPY(default_angular_[0], default_angular_[1], default_angular_[2]);
  pose.orientation = tf2::toMsg(q);

  geometry_msgs::Twist twist;
  twist.linear.x = 0.0;
  twist.linear.y = 0.0;
  twist.linear.z = 0.0;
  twist.angular.x = 0.0;
  twist.angular.y = 0.0;
  twist.angular.z = 0.0;

  //ROS_INFO_STREAM("Publishing defaults, default translation is: "<<pose.position);
  pose_pub_.publish(pose);
  twist_pub_.publish(twist);
}

void CubicPolynomialPlanner::update_pose(){
  //TODO: FIX THIS
  current_time_ = ros::Time::now().toSec() - start_time_;
  // Check if the move is completed (i.e., time has reached the target time)
  if (current_time_ > target_time_) {
    current_time_ = target_time_;  // Clamp to target time
    //update_ = false;  // Stop updating after reaching the target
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

  current_pos_= fixed_init_pos_ + (time_step * (target_pos_ - fixed_init_pos_));

  //twist
  // v(t) = s dot(t) * (p_final-p_start)
  // s dot(t) = 6t/T^2 - 6t^2/T^3
  time_deriv = ((6 * current_time_)/pow(target_time_, 2)) - ((6 * pow(current_time_, 2))/pow(target_time_, 3));
  linear_velocity = time_deriv * (target_pos_ - fixed_init_pos_);

  //ROS_DEBUG_STREAM("Current time: " << current_time_ << ", Time step: " << time_step);
  //ROS_DEBUG_STREAM("Current Position: [" << current_pos_(0) << ", " << current_pos_(1) << ", " << current_pos_(2) << "]");
  //ROS_DEBUG_STREAM("Velocity: [" << linear_velocity(0) << ", " << linear_velocity(1) << ", " << linear_velocity(2) << "]");

  twist.linear.x = linear_velocity(0);
  twist.linear.y = linear_velocity(1);
  twist.linear.z = linear_velocity(2);
  twist.angular.x = angular_velocity(0);
  twist.angular.y = angular_velocity(1);
  twist.angular.z = angular_velocity(2);

  pose.position.x = current_pos_(0);
  pose.position.y = current_pos_(1);
  pose.position.z = current_pos_(2);
  tf2::Quaternion q;
  q.setRPY(default_angular_[0], default_angular_[1], default_angular_[2]);
  pose.orientation = tf2::toMsg(q);
  //pose.orientation.x = orient_quat_.x();
  //pose.orientation.y = orient_quat_.y();
  //pose.orientation.z = orient_quat_.z();
  //pose.orientation.w = orient_quat_.w();

  twist_pub_.publish(twist);
  pose_pub_.publish(pose);
   /* ROS_DEBUG_STREAM("Publishing Pose: ["
                    << pose.position.x << ", "
                    << pose.position.y << ", "
                    << pose.position.z << "]");
    ROS_DEBUG_STREAM("Publishing Twist: ["
                      << twist.linear.x << ", "
                      << twist.linear.y << ", "
                      << twist.linear.z << ", "
                      << twist.angular.x << ", "
                      << twist.angular.y << ", "
                      << twist.angular.z << "]");

*/
}

void CubicPolynomialPlanner::update_orientation(){
  //TODO: REMEMBER THAT IT SHOULD BEHAVE THE SAME AS UPDATE POSE BUT JUST THAT THIS IS FOR ORI
  //SO MAKE SURE POSE REMAINS THE SAME THROUGHOUT

  current_time_ = ros::Time::now().toSec() - start_time_;
  // Check if the move is completed (i.e., time has reached the target time)
  if (current_time_ > target_time_) {
    current_time_ = target_time_;  // Clamp to target time
    //update_ = false;  // Stop updating after reaching the target
	}
  double s; //time step
  double time_deriv;
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d linear_velocity;
  geometry_msgs::Twist twist;
  geometry_msgs::Pose pose;

  s = current_time_/target_time_;

  current_pos_= fixed_init_pos_;//KEEP POSE THE SAME

  //twist
  // v(t) = s dot(t) * (p_final-p_start)
  // s dot(t) = 6t/T^2 - 6t^2/T^3
  //TODO: FIGURE OUT HOW TO COMPUTE TWIST WITHOUT POSE
  //angle_ = target_quat_.angleShortestPath(init_quat_);
  qs_ = init_quat_.slerp(target_quat_, s);

  time_deriv = ((6 * current_time_)/pow(target_time_, 2)) - ((6 * pow(current_time_, 2))/pow(target_time_, 3));
  linear_velocity = time_deriv * (target_pos_ - fixed_init_pos_);
  //ROS_DEBUG_STREAM("Current time: " << current_time_ << ", Time step: " << s);
  //ROS_DEBUG_STREAM("Current Position: [" << current_pos_(0) << ", " << current_pos_(1) << ", " << current_pos_(2) << "]");
  //ROS_DEBUG_STREAM("Velocity: [" << linear_velocity(0) << ", " << linear_velocity(1) << ", " << linear_velocity(2) << "]");

  twist.linear.x = linear_velocity(0);
  twist.linear.y = linear_velocity(1);
  twist.linear.z = linear_velocity(2);
  twist.angular.x = angular_velocity(0);
  twist.angular.y = angular_velocity(1);
  twist.angular.z = angular_velocity(2);

  pose.position.x = current_pos_(0);
  pose.position.y = current_pos_(1);
  pose.position.z = current_pos_(2);
  pose.orientation.x = qs_.x();
  pose.orientation.y = qs_.y();
  pose.orientation.z = qs_.z();
  pose.orientation.w = qs_.w();

  twist_pub_.publish(twist);
  pose_pub_.publish(pose);

    }


int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "pose_planner");
    ros::NodeHandle nh;
    // Create an object of the MyRosNode class
    CubicPolynomialPlanner planner_node(nh);
    int loop_rate;
    nh.getParam("publish_rate", loop_rate);

    // Set loop rate for publishing messages
    ros::Rate rate(loop_rate); // 500 Hz

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
    while (ros::ok())
    {
        ros::spinOnce();         // Call callback if any message received
        if(!planner_node.update_ori_ && !planner_node.update_){
          planner_node.publish_defaults();
        }
        else if (planner_node.current_time_ < planner_node.target_time_) {
            // Update pose or orientation during movement
            if (planner_node.update_) {
                planner_node.update_pose();
            }
            if (planner_node.update_ori_) {
                planner_node.update_orientation();
            }
        }
        else if (planner_node.current_time_ >= planner_node.target_time_ && planner_node.current_time_ > 0) {
            continue;
        }

        rate.sleep();             // Sleep for the remaining time
    }

    return 0;
}
