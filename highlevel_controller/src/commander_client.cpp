#include "highlevel_controller/commander_client.hpp"

CommanderClient::CommanderClient(ros::NodeHandle& nh, ros::Rate loop_rate) : nh_(nh), rate_(loop_rate),
                                                            action_client_("gen3/action_planner/pose", true) {

    if (!readParameters()) {
      ROS_ERROR("Failed to read parameters. Shutting down node.");
      ros::shutdown();  // Optionally shut down the node if parameter loading fails
      return;
    }
    target_translation_.resize(NUM_TARGETS_, 3);
    target_orientation_.resize(NUM_TARGETS_, 3);
    target_duration_.resize(NUM_TARGETS_, 1);

    ROS_INFO_STREAM(" CommanderClient Node initialised.");
}


CommanderClient::~CommanderClient() {

}


bool CommanderClient::readParameters() {
    ROS_INFO_STREAM("Reading parameters from CommanderClient.");

    if (!nh_.getParam("action_list/number_of_targets", NUM_TARGETS_)) {
        ROS_ERROR("Failed to get 'action_list/number_of_targets' parameter");
        return false;
    }


    for ( int i = 0 ; i < NUM_TARGETS_ ; i++ ) {
      string transl = "/action_list/action_" + std::to_string(i) + "/translation";
      string orient = "/action_list/action_" + std::to_string(i) + "/orientation";
      string dur = "/action_list/action_" + std::to_string(i) + "/duration";
      vector<double> translation;
      vector<double> orientation;
      int duration;

      if (nh_.getParam(transl, translation)) {
        if (translation.size() == 3) {
          target_translation_(i, 0) = translation[0];
          target_translation_(i, 1) = translation[1];
          target_translation_(i, 2) = translation[2];
          }
      }
      else {
          ROS_ERROR_STREAM("Failed to get 'action_list/translation' parameter");
          return false;
      }

      if (nh_.getParam(transl, orientation)) {
        if (orientation.size() == 3) {
          target_orientation_(i, 0) = orientation[0];
          target_orientation_(i, 1) = orientation[1];
          target_orientation_(i, 2) = orientation[2];
          }
      }
      else {
        ROS_ERROR_STREAM("Failed to get 'action_list/orientation' parameter");
        return false;
      }

      if (nh_.getParam(dur, duration)) {
        target_duration_(i, 0) = duration;
      }
      else {
          ROS_ERROR_STREAM("Failed to get 'action_list/duration' parameter");
          return false;
      }
    }

    return true;
}


ros::Rate& CommanderClient::getRate() { return rate_; }


void CommanderClient::request() {

    ROS_INFO_STREAM("[Client] Action client is ready. Waiting for the server...") ;


    for ( int i = 0 ; i < NUM_TARGETS_ ; i++ ) {

        // Fill in goal
        action_goal_.x = target_translation_(i, 0);
        action_goal_.y = target_translation_(i, 1);
        action_goal_.z = target_translation_(i, 2);

        action_goal_.roll = target_translation_(i, 0);
        action_goal_.pitch = target_translation_(i, 1);
        action_goal_.yaw = target_translation_(i, 2);

        action_goal_.T = target_translation_(i, 0);
        // wait for the server
        action_client_.waitForServer();

        action_client_.sendGoal(action_goal_,
                boost::bind(&CommanderClient::doneCallback, this, _1, _2),
                boost::bind(&CommanderClient::activeCallback, this),
                boost::bind(&CommanderClient::feedbackCallback, this, _1) ) ;

        ROS_INFO_STREAM("[Client] Sent action goal. Waiting for the results...") ;
        action_client_.waitForResult( ros::Duration(30.0) );

        if (action_client_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED ) {
            ROS_INFO_STREAM("[Client] Mission accomplished :) ") ;
        }
    }


    ROS_INFO_STREAM("[Client] Done, shutting down") ;
    ros::shutdown();
}


void CommanderClient::doneCallback(const actionlib::SimpleClientGoalState& state, const highlevel_msgs::PoseCommandResultConstPtr& result) {
    ROS_INFO("[Client] Finished in state [%s]", state.toString().c_str());
}

void CommanderClient::activeCallback() {
    ROS_INFO_STREAM("[Client] Action has become active");
}


void CommanderClient::feedbackCallback(const highlevel_msgs::PoseCommandFeedbackConstPtr& feedback) {
    ROS_DEBUG_STREAM("[Client] Feedback:{ transl.dist: " << feedback->distance_translation <<", dist.ori: "
        << feedback->distance_orientation << ", t.elapsed: " << feedback->time_elapsed << " secs }");
}




int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "commander_client");
    ros::NodeHandle nh;

    int loop_rate;
    nh.getParam("publish_rate", loop_rate);

    CommanderClient client_node(nh, loop_rate);

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
        ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
    while (ros::ok())
    {
        ros::spinOnce();         // Call callback if any message received
        client_node.getRate().sleep();    // Sleep for the remaining time
    }

    return 0;
}