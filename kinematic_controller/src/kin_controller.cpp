#include "kinematic_controller/kin_controller.hpp"

using namespace std;

KinematicController::KinematicController(){
    orient_quat_ = Eigen::Quaterniond::Identity();
    string ee_pose_topic, ee_twist_topic, pose_sub_topic;
    nh_.getParam("fbk_hand_pose", ee_pose_topic);
    nh_.getParam("fbk_hand_twist", ee_twist_topic);
    nh_.getParam("fbk_joint_state", pose_sub_topic);//Get joint angles
    ee_pose_pub_ = nh_.advertise<geometry_msgs::Pose>(ee_pose_topic, 2);
    ee_twist_pub_ = nh_.advertise<geometry_msgs::Twist>(ee_twist_topic, 2);
    subscriber_ = nh_.subscribe(pose_sub_topic, 2, &KinematicController::pose_callback, this);
    ROS_INFO_STREAM("Node initialised.");
}


int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "inverse_kinematic_controller");

    // Create an object of the MyRosNode class
    KinematicController planner_node;

    // Set loop rate for publishing messages
    int loop_rate;
    nh_.getParam("publish_rate", loop_rate);

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
    while (ros::ok())
    {
        ros::spinOnce();               // Call callback if any message received
        loop_rate.sleep();             // Sleep for the remaining time
    }

    return 0;
}
