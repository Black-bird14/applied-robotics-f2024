#include "cubic_polynomial_planner/pose_commander.hpp"

CommanderServer::CommanderServer(ros::NodeHandle& nh, ros::Rate loop_rate) : nh_(nh), rate_(loop_rate), action_server_ (nh_, "gen3/action_planner/pose", boost::bind(&CommanderServer::feedback_callback, this, _1 ), false){
    stop_ = false;
    init_pos_ = Eigen::Vector3d::Zero();
    current_pos_ = Eigen::Vector3d::Zero();
    orient_quat_.setValue(0.0, 0.0, 0.0, 1.0);
    //transl_service_ = nh_.advertiseService("pose_planner/move_to", &CommanderServer::move_callback, this);
    //ori_service_ = nh_.advertiseService("pose_planner/move_ori", &CommanderServer::orientation_callback, this);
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
    ROS_INFO("[Server] Action server is ready") ;
    action_server_.start();
}

CommanderServer::~CommanderServer() {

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

ros::Rate& CommanderServer::getRate() { return rate_; }


void CommanderServer::pose_callback(const geometry_msgs::Pose::ConstPtr& initial_pose){
  // Store the position values in class attributes
  init_pos_(0) = initial_pose -> position.x;
  init_pos_(1) = initial_pose -> position.y;
  init_pos_(2) = initial_pose -> position.z;
  tf2::fromMsg(initial_pose -> orientation, orient_quat_) ;
  orient_quat_.normalize();
  //ROS_DEBUG_STREAM("Current Orientation (quaternion): [" << orient_quat_.x() << ", "
                     // << orient_quat_.y() << ", " << orient_quat_.z() << ", " << orient_quat_.w() << "]");
}



void CommanderServer::feedback_callback(const highlevel_msgs::PoseCommandGoalConstPtr& goal) {

	ROS_INFO_STREAM("[Server] goal: x = " << goal->x << ", y = " << goal->y << ", z = " << goal->z << ", roll = " << goal->roll
                                        << ", pitch = " << goal->pitch << ", yaw = " << goal->yaw << ", T = " << goal->T);
    start_time_ = ros::Time::now().toSec();
    target_pos_(0) = goal -> x;
    target_pos_(1) = goal -> y;
    target_pos_(2) = goal -> z;
    target_time_ = goal -> T;
    roll = goal->roll;
	pitch = goal->pitch;
	yaw = goal->yaw;

  	target_quat_.setRPY(roll, pitch, yaw);
    target_quat_.normalize();
    init_quat_ = orient_quat_;
    fixed_init_pos_(0) = init_pos_(0);
    fixed_init_pos_(1) = init_pos_(1);
    fixed_init_pos_(2) = init_pos_(2);
    //TODO: DOUBLE CHECK WHETHER CURRENT_POS INIT CORRECT HERE
    current_pos_(0) = fixed_init_pos_(0);
    current_pos_(1) = fixed_init_pos_(1);
    current_pos_(2) = fixed_init_pos_(2);

	action_feedback_.distance_translation = sqrt(pow(target_pos_(0) - current_pos_(0), 2) + pow(target_pos_(1) - current_pos_(1), 2) + pow(target_pos_(2) - current_pos_(2), 2));
    action_feedback_.time_elapsed = ros::Time::now().toSec() - start_time_;
    action_feedback_.distance_orientation = target_quat_.angleShortestPath(init_quat_);

	while (action_feedback_.distance_translation > 0.001 ) {
		// publish the feedback. the client will be able to read it
		action_server_.publishFeedback(action_feedback_) ;

		ROS_DEBUG_STREAM("[Server] feedback: {translation dist = " << action_feedback_.distance_translation <<", orientation dist = "<<action_feedback_.distance_orientation
                                                                          << ", time elapsed = " << action_feedback_.time_elapsed << "seconds}" );

		rate_.sleep() ;
	}

	action_server_.setSucceeded() ;

	ROS_INFO_STREAM("[Server] Target pose reached");

}


int main(int argc, char **argv)
{
	// Initialize ROS with node name "my_node"
	ros::init(argc, argv, "pose_commander");
	ros::NodeHandle nh;

	int loop_rate;
	nh.getParam("publish_rate", loop_rate);

	CommanderServer server_node(nh, loop_rate);

	if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
		ros::console::notifyLoggerLevelsChanged() ;}
	// Main loop for the node
	while (ros::ok())
	{
		ros::spinOnce();         // Call callback if any message received
		server_node.getRate().sleep();             // Sleep for the remaining time
	}

	return 0;
}

