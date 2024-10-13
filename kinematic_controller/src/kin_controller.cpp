#include "kinematic_controller/kin_controller.hpp"

KinematicController::KinematicController(ros::NodeHandle& nh) : nh_(nh){
   if (!readParameters()) {
     ROS_ERROR("Failed to read parameters. Shutting down node.");
     ros::shutdown();  // Optionally shut down the node if parameter loading fails
     return;
    }
  pinocchio::urdf::buildModel(urdf_path, model_, false);
  data_ = Data(model_);  // Create the data object for the model
  //Number of joints
  n_joints_ = model_.nq;
  // 6x7 jacobian matrix
  J_ = Eigen::MatrixXd::Zero(6, model_.nv);
  joint_angles_.resize(n_joints_);
  q_dots_.resize(n_joints_);
  x_dot_ref_.resize(n_joints_);
  x_ref_.resize(3);
  ee_fbk_pose_= Eigen::Vector3d::Zero();
  ee_rotation_= Eigen::Matrix3d::Identity();
  // Initialize the joint limits
    joint_lower_limits_ = model_.lowerPositionLimit;
    joint_upper_limits_ = model_.upperPositionLimit;

    // Debug prints to check if limits were loaded correctly
    for (int i = 0; i < joint_lower_limits_.size(); i++) {
        ROS_INFO("Joint %d limits: [%f, %f]", i, joint_lower_limits_(i), joint_upper_limits_(i));
    }
  ee_pose_pub_ = nh_.advertise<geometry_msgs::Pose>(ee_pose_topic, 2);
  ee_twist_pub_ = nh_.advertise<geometry_msgs::Twist>(ee_twist_topic, 2);
  cmdPos_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(cmd_pose_topic, 2);
  jS_subscriber_ = nh_.subscribe(jS_sub_topic, 2, &KinematicController::jointState_callback, this);
  reF_subscriber_ = nh_.subscribe(reF_sub_topic, 2, &KinematicController::poseRef_callback, this);
  ee_id_ = model_.getJointId("end_effector_link")-1;
  ROS_INFO_STREAM("Inverse Kinematic node initialised.");

  //ROS_INFO_STREAM("Subscribing to joint state topic: " , pose_sub_topic);
}
bool KinematicController::readParameters() {
    ROS_INFO_STREAM("Reading parameters from KinematicController.");
    if (!nh_.getParam("gen3/urdf_file_name", urdf_path)) {
        ROS_ERROR("Failed to get 'gen3/urdf_file_name' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/fbk_hand_pose", ee_pose_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_hand_pose' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/fbk_hand_twist", ee_twist_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_hand_twist' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/fbk_joint_state", jS_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_joint_state' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/ref_hand_pose", reF_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_hand_pose' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/cmd_joint_pos", cmd_pose_topic)) {
        ROS_ERROR("Failed to get 'topic_names/cmd_joint_pos' parameter");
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

    // All parameters were successfully retrieved
    return true;
}

void KinematicController::jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states){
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
  computeForwardKinematics();

}
void KinematicController::poseRef_callback(const geometry_msgs::Pose::ConstPtr& reference_pose){
    x_ref_(0) = reference_pose->position.x; //read reference/target position
    x_ref_(1) = reference_pose->position.y;
    x_ref_(2) = reference_pose->position.z;
  computeInverseKinematics(); //compute the command joint angles using IK

  cmd_positions_.data.resize(q_cmd_.size()); // Resize to fit the command positions
    for (size_t i = 0; i < q_cmd_.size(); ++i) {
        cmd_positions_.data[i] = q_cmd_[i]; // Fill the array with command positions
    }
    //ROS_INFO_STREAM("Publishing command positions: " << cmd_positions_);
    cmdPos_pub_.publish(cmd_positions_);

}
void KinematicController::computeXdot(){
  computeJointJacobians(model_, data_, joint_angles_);
  getJointJacobian(model_, data_, ee_id_, ReferenceFrame::LOCAL_WORLD_ALIGNED, J_);
  J_linear_= J_.block<3, 7>(0,0);// Top 3 rows for linear velocity
  x_dots_ = J_linear_* q_dots_;
  J_angular_ = J_.block<3, 7>(3, 0); // Bottom 3 rows for angular velocity
  angular_vels_ = J_angular_ * q_dots_;
  ROS_INFO_STREAM("Jacobian: \n"<< J_.transpose());
ROS_DEBUG("Linear Velocity: [%f, %f, %f]", x_dots_(0), x_dots_(1), x_dots_(2));
ROS_DEBUG("Angular Velocity: [%f, %f, %f]", angular_vels_(0), angular_vels_(1), angular_vels_(2));

}
void KinematicController::computeForwardKinematics(){
  forwardKinematics(model_, data_, joint_angles_);
  ee_fbk_pose_ = data_.oMi[ee_id_].translation();
  ee_rotation_ = data_.oMi[ee_id_].rotation();
  ee_quaternion_.coeffs() = Eigen::Quaterniond(ee_rotation_).coeffs();
  ee_quaternion_.normalize();
	ROS_INFO_STREAM("End Effector Position: " << ee_fbk_pose_.transpose());
// Print the components of the quaternion
ROS_INFO_STREAM("End Effector Orientation: ["
                << ee_quaternion_.coeffs()(0) << ", "
                << ee_quaternion_.coeffs()(1) << ", "
                << ee_quaternion_.coeffs()(2) << ", "
                << ee_quaternion_.coeffs()(3) << "]");


  pose_.position.x = ee_fbk_pose_(0);
  pose_.position.y = ee_fbk_pose_(1);
  pose_.position.z = ee_fbk_pose_(2);
  //ROS_INFO("End-Effector Position: x=%f, y=%f, z=%f", pose_.position.x, pose_.position.y, pose_.position.z);

  pose_.orientation.x =  ee_quaternion_.coeffs()(0);
  pose_.orientation.y = ee_quaternion_.coeffs()(1);
  pose_.orientation.z = ee_quaternion_.coeffs()(2);
  pose_.orientation.w = ee_quaternion_.coeffs()(3);

  //Compute the twist
  computeXdot();
  twist_.linear.x = x_dots_(0);
  twist_.linear.y = x_dots_(1);
  twist_.linear.z = x_dots_(2);

  twist_.angular.x = angular_vels_(0);
  twist_.angular.y = angular_vels_(1);
  twist_.angular.z = angular_vels_(2);

  ee_pose_pub_.publish(pose_);
  ee_twist_pub_.publish(twist_);
}
void KinematicController::computePseudoInverse(const MatrixXd& J) {

    // Compute the pseudo-inverse using complete orthogonal decomposition
    pIJ_linear_ = J.completeOrthogonalDecomposition().pseudoInverse();
}


void KinematicController::computeInverseKinematics() {
  computePseudoInverse(J_linear_); // compute the jacobian pseudo inverse

  if (x_dot_ref_.size() != n_joints_) {
    x_dot_ref_.resize(n_joints_); // Resize if necessary
  }

  x_dot_ref_ = k_att * (x_ref_ - ee_fbk_pose_); // compute the reference/target ee velocity
  if (x_dot_ref_.norm() > max_vel) {
    x_dot_ref_ = x_dot_ref_ * (max_vel / x_dot_ref_.norm());
  }

  q_dot_cmd_ = pIJ_linear_ * x_dot_ref_; // compute the command joint velocities
  q_cmd_ = joint_angles_ + (q_dot_cmd_ / loop_rate_); // compute the command joint positions

  /* Ensure joint angles are within limits
  for (int i = 0; i < q_cmd_.size(); ++i) {
    q_cmd_(i) = std::max(std::min(q_cmd_(i), joint_upper_limits_(i)), joint_lower_limits_(i)); // Clamp within limits
  }*/
}

void KinematicController::run() {
    ros::Rate rate(loop_rate_);  // Set loop rate

    while (ros::ok()) {
        ros::spinOnce();    // Call callbacks if any messages are received
        pinocchio::updateGlobalPlacements(model_, data_);// Update frame placements
        rate.sleep();  // Sleep for the remaining time based on the loop rate
    }
}

int main(int argc, char **argv)
{
    // Initialize ROS with node name "my_node"
    ros::init(argc, argv, "inverse_kinematic_controller");
    ros::NodeHandle nh;

    // Create an object of the MyRosNode class
    KinematicController controller(nh);

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
	controller.run();

    return 0;
}
