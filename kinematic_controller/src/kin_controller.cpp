#include "kinematic_controller/kin_controller.hpp"

KinematicController::KinematicController(){
  string ee_pose_topic, ee_twist_topic, pose_sub_topic, urdf_path;
  nh_.getParam("gen3/urdf_file_name", urdf_path);
  pinocchio::urdf::buildModel(urdf_path, model_, false);
  data_ = pinocchio::Data(model_);  // Create the data object for the model
  //ee_rotation_ = data_.oMi[ee_id_].rotation();
  //ee_quaternion_.coeffs() = Eigen::Quaterniond(ee_rotation_).coeffs();
  //Number of joints
  n_joints_ = model_.nq;
  // 6x7 jacobian matrix
  J_ = Eigen::MatrixXd::Zero(6, model_.nv);
  joint_angles_.resize(n_joints_);
  q_dots_.resize(n_joints_);
  ee_pose_= Eigen::Vector3d::Zero();
  ee_rotation_= Eigen::Matrix3d::Identity();
  nh_.getParam("topic_names/fbk_hand_pose", ee_pose_topic);
  nh_.getParam("topic_names/fbk_hand_twist", ee_twist_topic);
  nh_.getParam("topic_names/fbk_joint_state", pose_sub_topic);//Get joint angles
  ee_pose_pub_ = nh_.advertise<geometry_msgs::Pose>(ee_pose_topic, 2);
  ee_twist_pub_ = nh_.advertise<geometry_msgs::Twist>(ee_twist_topic, 2);
  subscriber_ = nh_.subscribe(pose_sub_topic, 2, &KinematicController::jointState_callback, this);
  nh_.getParam("publish_rate", loop_rate_);
  ee_id_ = model_.getJointId("end_effector_link")-1;
  ROS_INFO_STREAM("Inverse Kinematic node initialised.");

  //ROS_INFO_STREAM("Subscribing to joint state topic: " , pose_sub_topic);
}

void KinematicController::jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states){
  for (int i = 0; i < n_joints_; ++i) {
        if (i < joint_states->position.size()) { // Check to avoid out-of-bounds access
            joint_angles_(i) = joint_states->position[i]; // Retrieve joint angles q
            q_dots_(i) = joint_states -> velocity[i]; //retrieve joint velocities q dot
        }
    }
  pinocchio::forwardKinematics(model_, data_, joint_angles_);
  computeForwardKinematics();
}
void KinematicController::computeLinearVel(){
  pinocchio::getJointJacobian(model_, data_, ee_id_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_);
  J_linear_= J_.block<3, 7>(0,0);// Top 3 rows for linear velocity

  x_dots_ = J_linear_* q_dots_;
}
void KinematicController::computeForwardKinematics(){
  ee_pose_ = data_.oMi[ee_id_].translation();
  ee_rotation_ = data_.oMi[ee_id_].rotation();
  ee_quaternion_.coeffs() = Eigen::Quaterniond(ee_rotation_).coeffs();
  computeLinearVel();
  pose_.position.x = ee_pose_(0);
  pose_.position.y = ee_pose_(1);
  pose_.position.z = ee_pose_(2);
  //ROS_INFO("End-Effector Position: x=%f, y=%f, z=%f", pose_.position.x, pose_.position.y, pose_.position.z);

  pose_.orientation.x =  ee_quaternion_.coeffs()(0);
  pose_.orientation.y = ee_quaternion_.coeffs()(1);
  pose_.orientation.z = ee_quaternion_.coeffs()(2);
  pose_.orientation.w = ee_quaternion_.coeffs()(3);


  twist_.linear.x = x_dots_(0);
  twist_.linear.y = x_dots_(1);
  twist_.linear.z = x_dots_(2);

  twist_.angular.x = angular_vels_(0);
  twist_.angular.y = angular_vels_(1);
  twist_.angular.z = angular_vels_(2);

  ee_pose_pub_.publish(pose_);
  ee_twist_pub_.publish(twist_);
}
void KinematicController::run() {
    ros::Rate loop_rate(loop_rate_);  // Set loop rate

    while (ros::ok()) {
      	//model_.update() ;
        ros::spinOnce();    // Call callbacks if any messages are received
        loop_rate.sleep();  // Sleep for the remaining time based on the loop rate
    }
}

int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "inverse_kinematic_controller");

    // Create an object of the MyRosNode class
    KinematicController controller;

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
	controller.run();

    return 0;
}
