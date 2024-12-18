#include "highlevel_controller/commander_client.hpp"

CommanderClient::CommanderClient(ros::NodeHandle& nh, ros::Rate loop_rate) : nh_(nh), rate_(loop_rate),
                                                            pose_action_client_("gen3/action_planner/pose", true),
															gripper_action_client_("/gen3/finger_group_action_controller/gripper_cmd", true){


	if (!nh_.getParam("action_list/number_of_target", NUM_TARGETS_)) {
        ROS_ERROR("Failed to get 'action_list/number_of_targets' parameter");
        ros::shutdown();
        return;
    }

    /*target_translation_.resize(NUM_TARGETS_, 3);
    target_orientation_.resize(NUM_TARGETS_, 3);
    target_duration_.resize(NUM_TARGETS_, 1);*/
    actions_.resize(NUM_TARGETS_);
    tmp_transl.resize(3);

    if (!readParameters()) {
      ROS_ERROR("Failed to read parameters. Shutting down node.");
      ros::shutdown();  // Optionally shut down the node if parameter loading fails
      return;
    }
    testing_ = false;
    received_ = false;
	serviceServer_ = nh_.advertiseService("commander_client/move_to", &CommanderClient::test_poses, this);
    ROS_INFO_STREAM(" CommanderClient Node initialised.");
}


CommanderClient::~CommanderClient() {

}


bool CommanderClient::readParameters() {
    ROS_INFO_STREAM("Reading parameters from CommanderClient.");

    for ( int i = 0 ; i < NUM_TARGETS_ ; i++ ) {
      string action_key = "/action_list/action_" + to_string(i);
      if (!nh_.getParam(action_key + "/action_type", actions_[i].type)) {
            ROS_ERROR_STREAM("Failed to get 'action_type' for action " << i);
            return false;
        }

        if (actions_[i].type == "pose_action") {
            if (!getVectorParam(action_key + "/translation", actions_[i].translation, 3) ||
                !getVectorParam(action_key + "/orientation", actions_[i].orientation, 3)) {
                return false;
            }
        } else if (actions_[i].type == "gripper_action") {
            if (!nh_.getParam(action_key + "/position", actions_[i].position) ||
                !nh_.getParam(action_key + "/effort", actions_[i].effort)) {
                ROS_ERROR_STREAM("Failed to get parameters for gripper action " << i);
                return false;
            }
        }

        if (!nh_.getParam(action_key + "/duration", actions_[i].duration)) {
            ROS_ERROR_STREAM("Failed to get 'duration' for action " << i);
            return false;
        }
    }
    return true;
}


bool CommanderClient::getVectorParam(const std::string& param_name, std::vector<double>& output, int expected_size){
  if (nh_.getParam(param_name, output) && output.size() == expected_size) {
        return true;
    }
    ROS_ERROR_STREAM("Failed to get or invalid size for parameter: " << param_name);
    return false;
}


bool CommanderClient::test_poses(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res){
    if (req.z<=0) {
      res.success = false;
      ROS_INFO_STREAM("Cannot move to zero, drone will crash :/");
      return false;
    }
    else{
      received_ = true;
      tmp_transl(0) = req.x;
      tmp_transl(1) = req.y;
      tmp_transl(2) = req.z;
      tmp_duration = req.T;
      roll = 0.0;
      pitch = 0.0;
      yaw = 0.0;
      ROS_INFO("Success.");
      res.success = true;
      //ROS_INFO_STREAM("target pos: "<<target_pos_);
      return true;
    }
}


ros::Rate& CommanderClient::getRate() { return rate_; }


void CommanderClient::test_request() {
  if (testing_) {
   	ROS_INFO("Testing requests...");
  	action_goal_.x = tmp_transl(0);
    action_goal_.y = tmp_transl(1);
    action_goal_.z = tmp_transl(2);
    action_goal_.T = tmp_duration;
    action_goal_.roll = roll;
    action_goal_.pitch = pitch;
    action_goal_.yaw = yaw;
    pose_action_client_.waitForServer();

    pose_action_client_.sendGoal(action_goal_,
                boost::bind(&CommanderClient::poseDoneCallback, this, _1, _2),
                boost::bind(&CommanderClient::activeCallback, this),
                boost::bind(&CommanderClient::poseFeedbackCallback, this, _1) ) ;

    ROS_INFO_STREAM("[Client] Sent action goal. Waiting for the results...") ;
    pose_action_client_.waitForResult( ros::Duration(30.0) );

    if (pose_action_client_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED ) {
        ROS_INFO_STREAM("[Client] Mission accomplished :) ") ;
    }
  }
    ROS_INFO_STREAM("[Client] Done, shutting down") ;
    //ros::shutdown();
}


void CommanderClient::sendPoseGoal(const Action_& action){
  action_goal_.x = action.translation[0];
  action_goal_.y = action.translation[1];
  action_goal_.z = action.translation[2];

  action_goal_.roll = action.orientation[0];
  action_goal_.pitch = action.orientation[1];
  action_goal_.yaw = action.orientation[2];
  action_goal_.T = action.duration;

  pose_action_client_.waitForServer();
  pose_action_client_.sendGoal(action_goal_,
            boost::bind(&CommanderClient::poseDoneCallback, this, _1, _2),
            boost::bind(&CommanderClient::activeCallback, this),
            boost::bind(&CommanderClient::poseFeedbackCallback, this, _1) ) ;

  ROS_INFO_STREAM("[Client] Sent pose_action goal. Waiting for the results...") ;
  pose_action_client_.waitForResult( ros::Duration(30.0) );
}


void CommanderClient::sendGripperGoal(const Action_& action){
  gripper_action_goal_.command.position = action.position;
  gripper_action_goal_.command.max_effort = action.effort;
  //gripper_action_goal_.command.duration = action.duration;

  gripper_action_client_.waitForServer();
  gripper_action_client_.sendGoal(gripper_action_goal_,
            boost::bind(&CommanderClient::gripperDoneCallback, this, _1, _2),
            boost::bind(&CommanderClient::activeCallback, this));
  ROS_INFO_STREAM("[Client] Sent gripper_action goal. Waiting for the results...");
  ros::Duration(action.duration).sleep();
  //gripper_action_client_.waitForResult( ros::Duration(30.0) );
}


void CommanderClient::request() {

    ROS_INFO_STREAM("[Client] Action client is ready. Waiting for the server...");
    for (const auto& action : actions_) {
        if(action.type == "pose_action"){
          sendPoseGoal(action);
          if (pose_action_client_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED ) {
            ROS_INFO_STREAM("[Client] Mission accomplished :) ") ;
        }
        }

        else{
          sendGripperGoal(action);
          if (gripper_action_client_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED ) {
            ROS_INFO_STREAM("[Client] Mission accomplished :) ") ;
          }
        }

    }

    ROS_INFO_STREAM("[Client] Done, shutting down") ;
    ros::shutdown();
}


void CommanderClient::poseDoneCallback(const actionlib::SimpleClientGoalState& state, const highlevel_msgs::PoseCommandResultConstPtr& result) {
    ROS_INFO("[Client] Finished Pose actions in state [%s]", state.toString().c_str());
}


void CommanderClient::gripperDoneCallback(const actionlib::SimpleClientGoalState& state, const control_msgs::GripperCommandResultConstPtr& result){
  ROS_INFO("[Client] Finished Gripper actions in state %s", state.toString().c_str());
}


void CommanderClient::activeCallback() {
    ROS_INFO_STREAM("[Client] Action has become active");
}


void CommanderClient::poseFeedbackCallback(const highlevel_msgs::PoseCommandFeedbackConstPtr& feedback) {
    //ROS_INFO_STREAM("[Client] Feedback:{ transl.dist: " << feedback->distance_translation <<", dist.ori: "
    //    << feedback->distance_orientation << ", t.elapsed: " << feedback->time_elapsed << " secs }");
}




int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "commander_client");
    ros::NodeHandle nh;

    int loop_rate;
    nh.getParam("publish_rate", loop_rate);

    CommanderClient client_node(nh, loop_rate);

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Info)){
        ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
    while (ros::ok())
    {
        ros::spinOnce();         // Call callback if any message received
        if(!client_node.testing_){
			client_node.request();
        }
        else{
          if(client_node.received_){
           client_node.test_request();
          }
        }
		client_node.getRate().sleep();

    }

    return 0;
}