#ifndef COMMANDER_SERVER_HPP
#define COMMANDER_SERVER_HPP


#include <actionlib/server/simple_action_server.h>
#include <highlevel_msgs/PoseCommandAction.h>
/*#include <highlevel_msgs/PoseCommandFeedback.h>
#include <highlevel_msgs/PoseCommandGoal.h>
#include <highlevel_msgs/PoseCommandResult.h>*/

#include <ros/ros.h>
#include <highlevel_msgs/MoveTo.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <tf/tf.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>

using namespace std;
using namespace Eigen;
using namespace tf2;

class CommanderServer{

    public:
        CommanderServer(ros::NodeHandle& nh, ros::Rate loop_rate); //Constructor
        ~CommanderServer();
        ros::Rate& getRate();
        void publish_defaults();
        void update();
        bool readParameters();
        bool stop_;
        double current_time_;
        double target_time_;

    private:
        void feedback_callback(const highlevel_msgs::PoseCommandGoalConstPtr& goal);
        void pose_callback(const geometry_msgs::Pose::ConstPtr &initial_pose);
        //bool move_callback(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res);
        //bool orientation_callback(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res);
        ros::ServiceServer transl_service_;  // Service server
        ros::ServiceServer ori_service_;  //
        ros::Subscriber subscriber_; // ROS subscriber
        ros::Publisher pose_pub_;
        ros::Publisher twist_pub_;
        ros::NodeHandle& nh_;
        ros::Rate rate_;
        double start_time_;
        double angle_;
        double roll, pitch, yaw;
        string pose_topic, twist_topic, sub_topic;
        vector<double> default_transl_;
        vector<double> default_angular_;
        Vector3d target_pos_;
        Vector3d current_pos_;
        Vector3d init_pos_;
        Vector3d fixed_init_pos_;
        Vector3d target_ori_rpy_;
        tf2::Quaternion current_ori_quat_;
        tf2::Quaternion init_quat_;
        tf2::Quaternion target_quat_;
        tf2::Quaternion orient_quat_;
        tf2::Quaternion qs_;

	    actionlib::SimpleActionServer<highlevel_msgs::PoseCommandAction> action_server_;
        highlevel_msgs::PoseCommandFeedback action_feedback_;
        highlevel_msgs::PoseCommandResult action_result_;



};
#endif //POSE_COMMANDER_HPP
