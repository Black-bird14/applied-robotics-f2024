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
  jacobian_ = MatrixXd::Zero(6, model_.nv);
  joint_angles_.resize(n_joints_);
  joint_velocity_.resize(n_joints_);
  joint_angles_.setZero();
  joint_velocity_.setZero();
  joint_vel_0_.resize(n_joints_);
  joint_vel_0_.setZero();
  ee_vel_ref_.resize(6);
  ee_velocity_.resize(6);
  ee_vel_ref_.setZero();
  ee_velocity_.setZero();
  //ee_ref_pose_.resize(7);//include orientation in quaternion
  ee_fbk_pose_= Eigen::Vector3d::Zero();
  ee_rotation_= Eigen::Matrix3d::Identity();
  I_ = MatrixXd::Identity(n_joints_, n_joints_);
  linear_pseudoInverse_.resize(n_joints_, 3);  // Assuming the pseudo-inverse for a 7-DOF robot
  N_.resize(n_joints_, n_joints_);
  ee_pose_pub_ = nh_.advertise<geometry_msgs::Pose>(ee_pose_topic, 2);
  ee_twist_pub_ = nh_.advertise<geometry_msgs::Twist>(ee_twist_topic, 2);
  cmdPos_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(cmd_pose_topic, 2);
  jS_subscriber_ = nh_.subscribe(jS_sub_topic, 2, &KinematicController::jointState_callback, this);
  reF_subscriber_ = nh_.subscribe(reF_sub_topic, 2, &KinematicController::poseRef_callback, this);
  jVel_subscriber_ = nh_.subscribe(joinT_vel_topic, 2, &KinematicController::jointVel_callback, this);
  ee_id_ = model_.getJointId("bracelet_link")-1;
  ROS_INFO_STREAM("Inverse Kinematic node initialised.");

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

    if (!nh_.getParam("topic_names/ref_joint_vel", joinT_vel_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_joint_vel' parameter");
        return false;
    }

    if (!nh_.getParam("publish_rate", loop_rate_)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
        return false;
    }

    if (!nh_.getParam("gen3/linear/k_att", k_att_lin)) {
        ROS_ERROR("Failed to get 'gen3/linear/k_att' parameter");
        return false;
    }

    if (!nh_.getParam("gen3/angular/k_att", k_att_ang)) {
        ROS_ERROR("Failed to get 'gen3/angular/k_att' parameter");
        return false;
    }

    if (!nh_.getParam("gen3/linear/max_velocity", lin_max_vel)) {
        ROS_ERROR("Failed to get 'gen3/linear/max_velocity' parameter");
        return false;
    }

    if (!nh_.getParam("gen3/angular/max_velocity", ang_max_vel)) {
        ROS_ERROR("Failed to get 'gen3/linear/max_velocity' parameter");
        return false;
    }

    if (!nh_.getParam("gen3/joint/max_velocity", joint_max_vel)) {
        ROS_ERROR("Failed to get 'gen3/linear/max_velocity' parameter");
        return false;
    }

    if (!nh_.getParam("controller/with_redundancy", redundancy)) {
        ROS_ERROR("Failed to get 'controller/with_redundancy' parameter");
        return false;
    }

    if (!nh_.getParam("controller/with_orientation", orientation)) {
        ROS_ERROR("Failed to get 'controller/with_orientation' parameter");
        return false;
    }

    // All parameters were successfully retrieved
    return true;
}


void KinematicController::jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states){
  for (int i = 0; i < n_joints_; ++i) {
        if (i < joint_states->position.size()) { // Check to avoid out-of-bounds access
            joint_angles_(i) = joint_states -> position[i]; // Retrieve joint angles q
            joint_velocity_(i) = joint_states -> velocity[i]; //retrieve joint velocities q dot
        }
    }

  computeForwardKinematics();
}


void KinematicController::poseRef_callback(const geometry_msgs::Pose::ConstPtr& reference_pose){
    //read reference/target position
    //ROS_DEBUG_STREAM("Received reference positions x: " << reference_pose -> position.x << " y: " << reference_pose -> position.y << " z: " << reference_pose -> position.z);
    ee_ref_pose_.translation().x() = reference_pose->position.x;
    ee_ref_pose_.translation().y() = reference_pose->position.y;
    ee_ref_pose_.translation().z() = reference_pose->position.z;
    Eigen::Quaterniond orientation;
    orientation.x() = reference_pose->orientation.x;
    orientation.y() = reference_pose->orientation.y;
    orientation.z() = reference_pose->orientation.z;
    orientation.w() = reference_pose->orientation.w;
    orientation.normalize();
    ee_ref_pose_.rotation() = orientation.toRotationMatrix();
    //ROS_DEBUG_STREAM("Received reference orientation x: " << orientation.x() << " y: " << orientation.y() << " z: " << orientation.z() << " w: " << orientation.w());
    computeInverseKinematics(); //compute the command joint angles using IK
}


void KinematicController::jointVel_callback(const std_msgs::Float64MultiArray::ConstPtr& ref_vel){
    for (size_t i = 0; i < ref_vel->data.size() && i < joint_vel_0_.size(); ++i) {
        joint_vel_0_(i) = ref_vel->data[i];
    }
    //ROS_INFO_STREAM("Received Joint velocities: "<< joint_vel_0_);
}


void KinematicController::computeXdot(){
  computeJointJacobians(model_, data_);
  getJointJacobian(model_, data_, ee_id_, ReferenceFrame::LOCAL_WORLD_ALIGNED, jacobian_);
  linear_jacobian_= jacobian_.topRows(3);// Top 3 rows for linear velocity
  ee_velocity_ = jacobian_ * joint_velocity_;//x dot
}


void KinematicController::computeForwardKinematics(){
  forwardKinematics(model_, data_, joint_angles_, joint_velocity_);
  ee_pose_ = data_.oMi[ee_id_];
  ee_fbk_pose_ = ee_pose_.translation();
  ee_rotation_ = ee_pose_.rotation();

  pinocchio::quaternion::assignQuaternion(ee_quaternion_ , ee_rotation_);
  ee_quaternion_.normalize();
  pose_.position.x = ee_fbk_pose_.x();
  pose_.position.y = ee_fbk_pose_.y();
  pose_.position.z = ee_fbk_pose_.z();

  pose_.orientation.x =  ee_quaternion_.coeffs()(0);
  pose_.orientation.y = ee_quaternion_.coeffs()(1);
  pose_.orientation.z = ee_quaternion_.coeffs()(2);
  pose_.orientation.w = ee_quaternion_.coeffs()(3);


  //Compute the twist
  computeXdot();
  twist_.linear.x = ee_velocity_(0);
  twist_.linear.y = ee_velocity_(1);
  twist_.linear.z = ee_velocity_(2);

  twist_.angular.x = ee_velocity_(3);//angular_vels_(0);
  twist_.angular.y = ee_velocity_(4);//angular_vels_(1);
  twist_.angular.z = ee_velocity_(5);//angular_vels_(2);

  ee_pose_pub_.publish(pose_);
  ee_twist_pub_.publish(twist_);

  /*ROS_DEBUG_STREAM("Publishing Pose: ["
                    << pose_.position.x << ", "
                    << pose_.position.y << ", "
                    << pose_.position.z << "]");
    ROS_DEBUG_STREAM("Publishing Twist: ["
                      << twist_.linear.x << ", "
                      << twist_.linear.y << ", "
                      << twist_.linear.z << ", "
                      << twist_.angular.x << ", "
                      << twist_.angular.y << ", "
                      << twist_.angular.z << "]");*/
}


void KinematicController::computePseudoInverse() {
    linear_pseudoInverse_= linear_jacobian_.transpose() *(linear_jacobian_ * linear_jacobian_.transpose()).inverse();
    pseudoInverse_= jacobian_.transpose() *(jacobian_ * jacobian_.transpose()).inverse();
    //ROS_DEBUG_STREAM("Computed PseudoInverse");
}


void KinematicController::computeInverseKinematics() {
  //TODO: GOTTA CHECK IF ROTATION COUNTS AND ACT ACCORDINGLY
  computePseudoInverse(); // compute the jacobian pseudo inverse
  VectorXd error_twist_lin = ee_ref_pose_.translation() - ee_fbk_pose_;
  //ROS_DEBUG_STREAM("Computed lin twist error");
  Eigen::Matrix3d rot_err_ = ee_ref_pose_.rotation() * ee_rotation_.transpose() ;
  Eigen::AngleAxisd angleAxis(rot_err_);
  double angle = angleAxis.angle();                 // Rotation angle in radians
  Eigen::Vector3d axis = angleAxis.axis();          // Rotation axis (unit vector)
  VectorXd error_twist_ang = angle * angleAxis.axis().transpose();
  //ROS_DEBUG_STREAM("Computed ang twist error");
  // compute the reference/target ee velocity
  ee_vel_ref_.head<3>() = k_att_lin * error_twist_lin;
  //ROS_DEBUG_STREAM("Computed linear velocity");
  ee_vel_ref_.tail<3>() = k_att_ang * error_twist_ang;
  //ROS_DEBUG_STREAM("Computed angular velocity");
  double norml = error_twist_lin.norm();
  
  if (norml > lin_max_vel) {
    error_twist_lin = error_twist_lin * ( lin_max_vel/ norml);
    ee_vel_ref_.head<3>() =  error_twist_lin;
  }

  double norma = error_twist_ang.norm();
  if (norma > ang_max_vel) {
    error_twist_ang = error_twist_ang * ( ang_max_vel/ norma);
    ee_vel_ref_.tail<3>() =  error_twist_ang;
  }


  //ROS_DEBUG_STREAM("Computed ee ref velocity");
  if(!redundancy){

    if(!orientation){
        joint_vel_cmd_ = linear_pseudoInverse_ * ee_vel_ref_.head<3>(); // compute the command joint velocities
        }

    else{

        joint_vel_cmd_ = pseudoInverse_ * ee_vel_ref_;
    }
    //ROS_DEBUG_STREAM("Computed cmd joint velocity");
    }
  else{
    if(!orientation){
        N_ = I_ - (linear_pseudoInverse_*linear_jacobian_);
        //ROS_INFO_STREAM("Computed N");
        joint_vel_cmd_ = (linear_pseudoInverse_ * ee_vel_ref_.head<3>()) + (N_* joint_vel_0_); //add redundancy resolution term
        //ROS_INFO_STREAM("Computed q_dot_cmd");
    }
    else{
		//ROS_DEBUG_STREAM("Computed N");
        N_ = I_ - (pseudoInverse_ * jacobian_);
        //ROS_INFO_STREAM("Computed N");
        joint_vel_cmd_ = (pseudoInverse_ * ee_vel_ref_) + (N_* joint_vel_0_); //add redundancy resolution term
        //ROS_DEBUG_STREAM("Computed q_dot_cmd");
    }
    for (int i = 0; i < joint_vel_cmd_.size(); ++i) {
     if (joint_vel_cmd_(i) > joint_max_vel) {
       joint_vel_cmd_(i) = joint_max_vel;
        }
     else if (joint_vel_cmd_(i) < -joint_max_vel) {
          joint_vel_cmd_(i) = -joint_max_vel;
        }
    }
  }
  joint_pos_cmd_ = joint_angles_ + (joint_vel_cmd_ *(1.0/ loop_rate_)); // compute the command joint positions
  //ROS_INFO_STREAM("Final joint command positions: " << joint_pos_cmd_.transpose());

  cmd_positions_.data.resize(joint_pos_cmd_.size()); // Resize to fit the command positions
  for (size_t i = 0; i < joint_pos_cmd_.size(); ++i) {
        cmd_positions_.data[i] = joint_pos_cmd_[i]; // Fill the array with command positions
    }
  //ROS_INFO_STREAM("Publishing command positions: ");
  //ROS_DEBUG_STREAM("Computed command positions[ "<<cmd_positions_.data[0]<< ", "<<cmd_positions_.data[1]<<", "<<cmd_positions_.data[2]<<" ," <<cmd_positions_.data[3]<<", "<<cmd_positions_.data[4]<<" ,"<<cmd_positions_.data[5]<<" ," <<cmd_positions_.data[6]<<" ]");
  cmdPos_pub_.publish(cmd_positions_);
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
