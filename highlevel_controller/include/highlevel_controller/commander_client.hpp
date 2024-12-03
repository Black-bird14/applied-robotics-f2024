#ifndef COMMANDER_CLIENT_HPP
#define COMMANDER_CLIENT_HPP


#include <ros/ros.h>
#include <highlevel_msgs/MoveTo.h>
#include <actionlib/client/simple_action_client.h>
#include <highlevel_msgs/PoseCommandAction.h>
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
  void feedbackCallback(const highlevel_msgs::PoseCommandFeedbackConstPtr& feedback) ;
  void doneCallback(const actionlib::SimpleClientGoalState& state, const highlevel_msgs::PoseCommandResultConstPtr& result);

  private:
    bool readParameters();
    bool test_poses(highlevel_msgs::MoveTo::Request  &req, highlevel_msgs::MoveTo::Response &res);

    actionlib::SimpleActionClient<highlevel_msgs::PoseCommandAction> action_client_;
    highlevel_msgs::PoseCommandGoal action_goal_;

    int NUM_TARGETS_;
    //string feedback_topic_ ;

    MatrixXd target_translation_;
    MatrixXd target_orientation_;
    MatrixXd target_duration_;

    VectorXd tmp_transl;
    VectorXd tmp_ori;
    double tmp_duration;
    double roll, pitch, yaw;

    ros::Subscriber feedback_subscriber_ ;
    ros::NodeHandle& nh_;
    ros::Rate rate_;
    ros::ServiceServer serviceServer_;
};


#endif //COMMANDER_CLIENT_HPP
