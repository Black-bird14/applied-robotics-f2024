#include "potential_field_planner/joint_planner.hpp"

JointPlanner::JointPlanner(ros::NodeHandle& nh) : nh_(nh), received_states_(false){
   if (!readParameters()) {
     ROS_ERROR("Failed to read parameters. Shutting down node.");
     ros::shutdown();  // Optionally shut down the node if parameter loading fails
     return;
    }
  //Number of joints
  n_joints_ = 7;
  q_fbk_.resize(n_joints_);
  q_tar_.resize(n_joints_);
  q_dots_.resize(n_joints_);
  q_dot_ref_.resize(n_joints_);
  q_cmd_.resize(n_joints_);
  ref_vel_.data.resize(n_joints_);

  ref_vel_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(vref_pub_topic, 2);
  ref_pos_pub_ = nh_.advertise<geometry_msgs::Pose>(pref_pub_topic, 2);
  fbK_subscriber_ = nh_.subscribe(jS_sub_topic, 2, &JointPlanner::jointState_callback, this);
  ROS_INFO_STREAM("Joint Planner node initialised.");

  //ROS_INFO_STREAM("Subscribing to joint state topic: " , pose_sub_topic);
}
bool JointPlanner::readParameters() {
    ROS_INFO_STREAM("Reading parameters from JointPlanner.");
    if (!nh_.getParam("topic_names/fbk_joint_state", jS_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_joint_state' parameter");
        return false;
    }

    if (!nh_.getParam("ref_vel", vref_pub_topic)) {
        ROS_ERROR("Failed to get 'ref_vel' parameter");
        return false;
    }

    if (!nh_.getParam("ref_pos", pref_pub_topic)) {
        ROS_ERROR("Failed to get 'ref_pos' parameter");
        return false;
    }

    if (!nh_.getParam("publish_rate", loop_rate_)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
        return false;
    }
    if (!nh_.getParam("gen3/joint/k_att", k_att)) {
        ROS_ERROR("Failed to get 'gen3/linear/k_att' parameter");
        return false;
    }
    if (!nh_.getParam("gen3/joint/max_velocity", max_vel)) {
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
            q_fbk_(i) = joint_states->position[i]; // Retrieve joint angles q
            q_dots_(i) = joint_states -> velocity[i]; //retrieve joint velocities q dot
        }
    }
    received_states_ = true;
    //ROS_INFO_STREAM("Received Joint States: ");
    //ROS_INFO_STREAM("Joint Angles: " << q_fbk_.transpose());
    //ROS_INFO_STREAM("Joint Velocities: " << q_dots_.transpose());
    potentialFields();
}

void JointPlanner::potentialFields(){
  if (!received_states_) {
        ROS_WARN_STREAM("No joint state received yet. Skipping potential fields computation.");
        return;  // Exit the function early if no joint states are received
    }
  for (int i = 0; i < n_joints_; ++i) {
    q_tar_(i)= default_jts_[i];
  }
  q_dot_ref_= k_att*(q_tar_- q_fbk_);//joint velocity to be normalised
   for (int i = 0; i < q_dot_ref_.size(); ++i) {
     if (std::abs(q_dot_ref_[i]) > max_vel) {
       q_dot_ref_[i] = (q_dot_ref_[i] / std::abs(q_dot_ref_[i])) * max_vel;
        }
    }

  //q_cmd_ = q_fbk_ + (q_dot_ref_/loop_rate_);
  for (int i = 0; i < n_joints_; ++i) {
    ref_vel_.data[i] = q_dot_ref_[i];
}
	q_cmd_ = q_fbk_ + (q_dot_ref_/loop_rate_);
    ref_pose_.position.x = q_cmd_(0);
    ref_pose_.position.y = q_cmd_(1);
    ref_pose_.position.z = q_cmd_(2);
    ref_pose_.orientation.x = 0.0;
    ref_pose_.orientation.y = 0.0;
    ref_pose_.orientation.z = 0.0;

    ref_vel_pub_.publish(ref_vel_);
    ref_pos_pub_.publish(ref_pose_);
   //ROS_INFO_STREAM("Computed and published joint velocities with potential fields");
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