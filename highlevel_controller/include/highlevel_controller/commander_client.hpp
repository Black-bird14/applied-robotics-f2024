#ifndef COMMANDER_CLIENT_HPP
#define COMMANDER_CLIENT_HPP


#include <ros/ros.h>
#include <highlevel_msgs/MoveTo.h>
#include <actionlib/client/simple_action_client.h>
#include <highlevel_msgs/PoseCommandAction.h>
#include <control_msgs/GripperCommandAction.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>

using namespace std;
using namespace Eigen;


class CommanderClient{
  public:
    CommanderClient(ros::NodeHandle& nh, ros::Rate loop_rate);
    ~CommanderClient();
    ros::Rate& getRate();
    void request();
    void test_request();
    bool testing_;
    bool received_;

protected:

  void activeCallback() ;
  void poseFeedbackCallback(const highlevel_msgs::PoseCommandFeedbackConstPtr& feedback);
  void gripperFeedbackCallback(const control_msgs::GripperCommandFeedbackConstPtr& feedback);
  void poseDoneCallback(const actionlib::SimpleClientGoalState& state, const highlevel_msgs::PoseCommandResultConstPtr& result);
  void gripperDoneCallback(const actionlib::SimpleClientGoalState& state, const control_msgs::GripperCommandResultConstPtr& result);

  private:
    struct Action_ {
        string type;
        vector<double> translation;  // For pose_action
        vector<double> orientation;  // For pose_action
        double position;                  // For gripper_action
        double effort;                    // For gripper_action
        double duration;                  // Common to all actions
    };

    bool readParameters();
    bool test_poses(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res);
    void sendPoseGoal(const Action_& action);
    void sendGripperGoal(const Action_& action);
    bool getVectorParam(const string& param_name, vector<double>& output, int expected_size);

    vector<Action_> actions_;

    actionlib::SimpleActionClient<highlevel_msgs::PoseCommandAction> pose_action_client_;
    actionlib::SimpleActionClient<control_msgs::GripperCommandAction> gripper_action_client_;
    highlevel_msgs::PoseCommandGoal action_goal_;
    control_msgs::GripperCommandGoal gripper_action_goal_;

    int NUM_TARGETS_;

    MatrixXd target_translation_;
    MatrixXd target_orientation_;
    MatrixXd target_duration_;
    /*MatrixXd gripper_positions_;
    MatrixXd gripper_efforts_;
    vector<string> action_types_;*/

    VectorXd tmp_transl;
    VectorXd tmp_ori;
    double tmp_duration;
    double roll, pitch, yaw;
    double gPosition, gMaxEffort, duration_;
    string action_type;

    ros::Subscriber feedback_subscriber_ ;
    ros::NodeHandle& nh_;
    ros::Rate rate_;
    ros::ServiceServer serviceServer_;
};


#endif //COMMANDER_CLIENT_HPP
