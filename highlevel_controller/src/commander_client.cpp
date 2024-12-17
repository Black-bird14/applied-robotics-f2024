#include "highlevel_controller/commander_client.hpp"

CommanderClient::CommanderClient(ros::NodeHandle& nh, ros::Rate loop_rate) : nh_(nh), rate_(loop_rate),
                                                            pose_action_client_("gen3/action_planner/pose", true),
															gripper_action_client_("/gen3/finger_group_action_controller/gripper_cmd", true){


	if (!nh_.getParam("action_list/number_of_target", NUM_TARGETS_)) {
        ROS_ERROR("Failed to get 'action_list/number_of_targets' parameter");
        ros::shutdown();
        return;
    }

    target_translation_.resize(NUM_TARGETS_, 3);
    target_orientation_.resize(NUM_TARGETS_, 3);
    target_duration_.resize(NUM_TARGETS_, 1);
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
      string action_typestr = "/action_list/action_" + to_string(i) + "/action_type";
      string position = "/action_list/action_" + to_string(i) + "/position";
      string max_effort = "/action_list/action_" + to_string(i) + "/max_effort";
      string transl = "/action_list/action_" + to_string(i) + "/translation";
      string orient = "/action_list/action_" + to_string(i) + "/orientation";
      string dur = "/action_list/action_" + to_string(i) + "/duration";
      vector<double> translation;
      vector<double> orientation;
      int duration;

      if (nh_.getParam(action_typestr, action_type)) {
        ROS_INFO_STREAM("Action type parameter read successfully.");
      }
      else {
        ROS_ERROR_STREAM("Failed to get 'action_list/action_type' parameter");
        return false;
      }

      if(action_type == "pose_action"){
      	if (nh_.getParam(transl, translation)) {
        	if (translation.size() == 3) {
                  target_translation_(i, 0) = translation[0];
          		  target_translation_(i, 1) = translation[1];
          		  target_translation_(i, 2) = translation[2];
          		  ROS_INFO_STREAM(" Translation parameter read successfully.");
          	}
      	}
      	else {
          ROS_ERROR_STREAM("Failed to get 'action_list/translation' parameter");
          return false;
      	}

      	if (nh_.getParam(orient, orientation)) {
        	if (orientation.size() == 3) {
                  target_orientation_(i, 0) = orientation[0];
                  target_orientation_(i, 1) = orientation[1];
                  target_orientation_(i, 2) = orientation[2];
                  ROS_INFO_STREAM("Orientation parameter read successfully.");
          	}
      	}
      	else {
          ROS_ERROR_STREAM("Failed to get 'action_list/orientation' parameter");
          return false;
      	}
	  }


	  else if(action_type == "gripper_action") {
      	if (nh_.getParam(position, gPosition)) {
          ROS_INFO_STREAM("Position parameter read successfully.");
      	}
      	else {
          ROS_ERROR_STREAM("Failed to get 'action_list/position' parameter");
          return false;
      	}
      	if (nh_.getParam(max_effort, gMaxEffort)) {
          ROS_INFO_STREAM("Max effort parameter read successfully.");
      	}
      	else {
          ROS_ERROR_STREAM("Failed to get 'action_list/max_effort' parameter");
          return false;
      	}
      }

      if (nh_.getParam(dur, duration)) {
        if(action_type == "pose_action") {
          target_duration_(i, 0) = duration;
        }
		else{
        	duration_ = duration;
        }
        ROS_INFO_STREAM("Duration parameter read successfully.");
      }
      else {
          ROS_ERROR_STREAM("Failed to get 'action_list/duration' parameter");
          return false;
      }

	}
    return true;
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

void CommanderClient::request() {

    ROS_INFO_STREAM("[Client] Action client is ready. Waiting for the server...");
	//ROS_INFO_STREAM("Action type: "<<action_type);
    //ROS_INFO_STREAM("Number of targets: "<< NUM_TARGETS_);
    for ( int i = 0 ; i < NUM_TARGETS_ ; i++ ) {
        if(action_type == "pose_action"){

          // Fill in goal
          action_goal_.x = target_translation_(i, 0);
          action_goal_.y = target_translation_(i, 1);
          action_goal_.z = target_translation_(i, 2);

          action_goal_.roll = target_orientation_(i, 0);
          action_goal_.pitch = target_orientation_(i, 1);
          action_goal_.yaw = target_orientation_(i, 2);
          action_goal_.T = target_duration_(i, 0);

          pose_action_client_.waitForServer();
          pose_action_client_.sendGoal(action_goal_,
                	boost::bind(&CommanderClient::poseDoneCallback, this, _1, _2),
                	boost::bind(&CommanderClient::activeCallback, this),
                	boost::bind(&CommanderClient::poseFeedbackCallback, this, _1) ) ;

          ROS_INFO_STREAM("[Client] Sent action goal. Waiting for the results...") ;
          pose_action_client_.waitForResult( ros::Duration(30.0) );
        }

        else{
          gripper_action_goal_.command.position = gPosition;
          gripper_action_goal_.command.max_effort = gMaxEffort;
          //gripper_action_goal_.command.duration = duration_;
          gripper_action_client_.waitForServer();
          gripper_action_client_.sendGoal(gripper_action_goal_,
                    boost::bind(&CommanderClient::gripperDoneCallback, this, _1, _2),
                	boost::bind(&CommanderClient::activeCallback, this));
        }

        if (pose_action_client_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED ) {
            ROS_INFO_STREAM("[Client] Mission accomplished :) ") ;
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