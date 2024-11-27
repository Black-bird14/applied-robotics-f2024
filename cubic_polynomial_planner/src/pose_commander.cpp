#include "pose_commander.hpp"

CommanderServer::CommanderServer(ros::NodeHandle& nh) : nh_(nh){
  	update_ = false;
    update_ori_ = false;
    stop_ori_ = false;
    stop_pos_ = false;
    init_pos_ = Eigen::Vector3d::Zero();
    current_pos_ = Eigen::Vector3d::Zero();
    orient_quat_.setValue(0.0, 0.0, 0.0, 1.0);
    nh_.getParam("gen3/linear/default", default_transl_);
    nh_.getParam("gen3/angular/default", default_angular_);
    transl_service_ = nh_.advertiseService("pose_planner/move_to", &CommanderServer::move_callback, this);
    ori_service_ = nh_.advertiseService("pose_planner/move_ori", &CommanderServer::orientation_callback, this);
    pose_pub_ = nh_.advertise<geometry_msgs::Pose>(pose_topic, 2);
    twist_pub_ = nh_.advertise<geometry_msgs::Twist>(twist_topic, 2);
    subscriber_ = nh_.subscribe(sub_topic, 2, &CommanderServer::pose_callback, this);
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
    ROS_INFO_STREAM(" Pose Commander Node initialised.");
}

bool CommanderServer::readParameters() {
    ROS_INFO_STREAM("Reading parameters from PoseCommander.");

    if (!nh_.getParam("topic_names/fbk_hand_pose", sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_hand_pose' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/ref_hand_twist", twist_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_hand_twist' parameter");
        return false;
    }


    if (!nh_.getParam("topic_names/ref_hand_pose", pose_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_hand_pose' parameter");
        return false;
    }


	if (!nh_.getParam("gen3/linear/default", default_transl_)) {
		ROS_ERROR("Failed to get 'gen3/linear/default' parameter");
		return false;
	}


	if (!nh_.getParam("gen3/angular/default", default_angular_)) {
		ROS_ERROR("Failed to get 'gen3/angular/default' parameter");
		return false;
	}

    return true;
}


void CommanderServer::feedback_callback(const highlevel_msgs::PoseCommanderGoalConstPtr& goal) {

	ROS_INFO_STREAM("[CommanderServer::feedback_callback] goal: x = " << goal->x << ", y = " << goal->y << ", z = " << goal->z << ", roll = " << goal->roll << ", pitch = " << goal->pitch << ", yaw = " << goal->yaw << ", T = " << goal->T); ;

	action_feedback_.distance_translation = 0.5 ;

	while (action_feedback_.distance > 0.001 ) {

		// publish the feedback. the client will be able to read it
		action_feedback_.publishFeedback(action_feedback_) ;

		ROS_DEBUG_STREAM("[CommanderServer::feedback_callback] feedback=" << action_feedback_.distance_translation) ;

		rate_.sleep() ;
	}

	action_server_.setSucceeded() ;

	ROS_INFO_STREAM("[CommanderServer::feedback_callback] Action is succesfully done") ;

}


int main(int argc, char **argv)
{
	// Initialize ROS with node name "my_node"
	ros::init(argc, argv, "pose_commander");
	ros::NodeHandle nh;
	// Create an object of the MyRosNode class
	CubicPolynomialPlanner planner_node(nh);
	int loop_rate;
	nh.getParam("publish_rate", loop_rate);

	// Set loop rate for publishing messages
	rate_(loop_rate); // 500 Hz

	if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
		ros::console::notifyLoggerLevelsChanged() ;}
	// Main loop for the node
	while (ros::ok())
	{
		ros::spinOnce();         // Call callback if any message received
		rate_.sleep();             // Sleep for the remaining time
	}

	return 0;
}

