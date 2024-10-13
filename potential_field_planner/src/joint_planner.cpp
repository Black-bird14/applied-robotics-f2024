#include "potential_field__planner/joint_planner.hpp"

JointPlanner::JointPlanner(ros::NodeHandle& nh) : nh_(nh){
   if (!readParameters()) {
     ROS_ERROR("Failed to read parameters. Shutting down node.");
     ros::shutdown();  // Optionally shut down the node if parameter loading fails
     return;
    }
  //Number of joints
  n_joints_ = 7;
  joint_angles_.resize(n_joints_);
  q_dots_.resize(n_joints_);
  x_dot_ref_.resize(n_joints_);
  x_ref_.resize(3);

  fbK_subscriber_ = nh_.advertise<std_msgs::Float64MultiArray>(ref_pub_topic, 2);
  jS_subscriber_ = nh_.subscribe(jS_sub_topic, 2, &JointPlanner::jointState_callback, this);
  ROS_INFO_STREAM("Inverse Kinematic node initialised.");

  //ROS_INFO_STREAM("Subscribing to joint state topic: " , pose_sub_topic);
}
bool JointPlanner::readParameters() {
    ROS_INFO_STREAM("Reading parameters from JointPlanner.");
    if (!nh_.getParam("topic_names/fbk_joint_state", jS_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_joint_state' parameter");
        return false;
    }

    if (!nh_.getParam("ref_vel", ref_pub_topic)) {
        ROS_ERROR("Failed to get 'ref_vel' parameter");
        return false;
    }

    if (!nh_.getParam("publish_rate", loop_rate_)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
        return false;
    }
    if (!nh_.getParam("gen3/linear/k_att", k_att)) {
        ROS_ERROR("Failed to get 'gen3/linear/k_att' parameter");
        return false;
    }
    if (!nh_.getParam("gen3/linear/max_velocity", max_vel)) {
        ROS_ERROR("Failed to get 'gen3/linear/max_velocity' parameter");
        return false;
    }

    if (!nh_.getParam("gen3/joint/default", default_jts_)) {
        ROS_ERROR("Failed to get 'gen3/joint/default' parameter");
        return false;
    }

    // All parameters were successfully retrieved
    return true;
}

void JointPlanner::jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states){
  for (int i = 0; i < n_joints_; ++i) {
        if (i < joint_states->position.size()) { // Check to avoid out-of-bounds access
            joint_angles_(i) = joint_states->position[i]; // Retrieve joint angles q
            q_dots_(i) = joint_states -> velocity[i]; //retrieve joint velocities q dot
        }
    }
    std::cout << "Received Joint States: ";
for (const auto& pos : joint_states->position) {
    std::cout << pos << " ";
}
std::cout << std::endl;
  computeForwardKinematics();

}

void JointPlanner::run() {
    ros::Rate rate(loop_rate_);  // Set loop rate

    while (ros::ok()) {
        ros::spinOnce();    // Call callbacks if any messages are received
        rate.sleep();  // Sleep for the remaining time based on the loop rate
    }
}

int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "joint_planner");
    ros::NodeHandle nh;

    // Create an object of the MyRosNode class
    JointPlanner planner(nh);

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
        ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
    planner.run();

    return 0;
}