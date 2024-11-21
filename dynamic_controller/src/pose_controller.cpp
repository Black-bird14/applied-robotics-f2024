#include "dynamic_controller/pose_controller.hpp"


PoseController::PoseController(ros::NodeHandle& nh) : nh_(nh)
{
   if (!readParameters()) {
     ROS_ERROR("Failed to read parameters. Shutting down node.");
     ros::shutdown();  // Optionally shut down the node if parameter loading fails
     return;
    }
  pinocchio::urdf::buildModel(urdf_path, model_, false);
  data_ = Data(model_);
  //model_.gravity.linear() = Vector3d(0, 0, -9.81);
  //model_.gravity.angular().setZero();
  //Number of joints
  n_joints_ = model_.nq;
  jacobian_ = MatrixXd::Zero(6, model_.nv);
  jacobian_deriv_ = MatrixXd::Zero(6, model_.nv);
  linear_pseudo_inverse_.resize(n_joints_, 3);
  Tlinear_pseudo_inverse_.resize(3, n_joints_);
  joint_fbk_pos_.resize(n_joints_);
  joint_ref_pos_.resize(n_joints_);
  joint_fbk_vel_.resize(n_joints_);
  joint_ref_vel_.resize(n_joints_);
  joint_cmd_acc_.resize(n_joints_);
  joint_ref_acc_.resize(n_joints_);
  joint_ref_acc_.setZero();
  ee_fbk_pos_.resize(6);
  ee_ref_pos_.resize(6);
  ee_fbk_vel_.resize(6);
  ee_ref_vel_.resize(6);
  ee_cmd_acc_.resize(6);
  ee_ref_acc_.resize(6);
  ee_ref_acc_.setZero();
  h_.resize(n_joints_);
  eta_.resize(n_joints_);
  ee_wrench_.resize(n_joints_);
  tau_.resize(n_joints_);
  tau_joint_.resize(n_joints_);
  tau_null_.resize(n_joints_);
  tau_task_.resize(n_joints_);
  M_.resize(n_joints_, n_joints_);
  I_ = Eigen::MatrixXd::Identity(n_joints_, n_joints_);
  torques_.data.resize(n_joints_);
  ee_id_ = model_.getJointId("bracelet_link")-1;

  joint_torque_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(jTorque_pub_topic, 2);
  ee_pose_pub_ = nh_.advertise<geometry_msgs::Pose>(ee_pose_topic, 2);
  ee_twist_pub_ = nh_.advertise<geometry_msgs::Twist>(ee_twist_topic, 2);
  Jservice_ = nh_.advertiseService("pose_controller/set_joint_pd", &PoseController::setPD_callback, this);
  Eservice_ = nh_.advertiseService("pose_controller/set_linear_pd", &PoseController::set_LinPD_callback, this);
  jS_subscriber_ = nh_.subscribe(jS_sub_topic, 2, &PoseController::jointState_callback, this);
  refP_subscriber_ = nh_.subscribe(pref_sub_topic, 2, &PoseController::poseRef_callback, this);
  eeP_subscriber_ = nh_.subscribe(xref_sub_topic, 2, &PoseController::ee_poseRef_callback, this);
  eeT_subscriber_ = nh_.subscribe(xdot_ref_sub_topic, 2, &PoseController::ee_twistRef_callback, this);
  refV_subscriber_ = nh_.subscribe(vref_sub_topic, 2, &PoseController::jointVel_callback, this);
  ROS_INFO_STREAM("Pose Controller node initialised.");

}


bool PoseController::readParameters() {
    ROS_INFO_STREAM("Reading parameters from PoseController.");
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

    if (!nh_.getParam("topic_names/cmd_joint_tau", jTorque_pub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/cmd_joint_tau' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/ref_hand_twist", xdot_ref_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_hand_twist' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/ref_hand_pose", xref_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_hand_pose' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/ref_joint_vel", vref_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_joint_vel' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/ref_joint_pos", pref_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_joint_pos' parameter");
        return false;
    }

    if (!nh_.getParam("publish_rate", loop_rate_)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
        return false;
    }

    if (!nh_.getParam("joints/K", k_joint)) {
        ROS_ERROR("Failed to get 'joints/K' parameter");
        return false;
    }

    if (!nh_.getParam("joints/D", d_joint)) {
        ROS_ERROR("Failed to get 'joints/D' parameter");
        return false;
    }

    if (!nh_.getParam("task/K", k_task)) {
        ROS_ERROR("Failed to get 'task/K' parameter");
        return false;
    }

    if (!nh_.getParam("task/D", d_task)) {
        ROS_ERROR("Failed to get 'task/D' parameter");
        return false;
    }


    if (!nh_.getParam("gen3/linear/max_velocity", max_vel)) {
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

    return true;
}


void PoseController::jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states){
  for (int i = 0; i < n_joints_; ++i) {
        if (i < joint_states->position.size()) { // Check to avoid out-of-bounds access
            joint_fbk_pos_(i) = joint_states->position[i]; // Retrieve joint angles q
            joint_fbk_vel_(i) = joint_states -> velocity[i]; //retrieve joint velocities q dot
        }
    }
    received_joint_states_ = true;
    computeAllTerms(model_, data_, joint_fbk_pos_, joint_fbk_vel_);
    M_ = data_.M;
    h_ = data_.nle;
    computeForwardKinematics();
}


void PoseController::poseRef_callback(const std_msgs::Float64MultiArray::ConstPtr& reference_pose){
    for (int i = 0; i < n_joints_; ++i) {
        if (i < reference_pose->data.size()) {
          joint_ref_pos_(i) = reference_pose->data[i];
        }
    }
    received_ref_pose_= true;
}


void PoseController::jointVel_callback(const std_msgs::Float64MultiArray::ConstPtr& ref_vel){
    for (size_t i = 0; i < ref_vel->data.size() && i < joint_ref_vel_.size(); ++i) {
        joint_ref_vel_(i) = ref_vel->data[i];
    }
    received_ref_vel_= true;
}


void PoseController::ee_poseRef_callback(const geometry_msgs::Pose::ConstPtr& reference_pose) {
  ee_ref_pos_(0) = reference_pose->position.x;
  ee_ref_pos_(1) = reference_pose->position.y;
  ee_ref_pos_(2) = reference_pose->position.z;

  tf2::fromMsg(reference_pose->orientation, ee_ref_quat_);
  ee_ref_quat_.normalize();
  tf2::Matrix3x3 ref_rot(ee_ref_quat_);//convert quaternion to 3x3 rotation matrix
  ref_rot.getRPY(r, p, y);//convert from rotation matrix to euler angles and store in r,p&y
  ee_ref_pos_(3) = r;
  ee_ref_pos_(4) = p;
  ee_ref_pos_(5) = y;
}


void PoseController::ee_twistRef_callback(const geometry_msgs::Twist::ConstPtr& reference_twist) {
    ee_ref_vel_(0) = reference_twist->linear.x;
    ee_ref_vel_(1) = reference_twist->linear.y;
    ee_ref_vel_(2) = reference_twist->linear.z;
    ee_ref_vel_(3) = reference_twist->angular.x;
    ee_ref_vel_(4) = reference_twist->angular.y;
    ee_ref_vel_(5) = reference_twist->angular.z;
}


bool PoseController::setPD_callback(highlevel_msgs::SetKD::Request  &req, highlevel_msgs::SetKD::Response &res){
  if (req.k < 0 || req.d < 0) {
    return false;
  }
  else{//TODO: MAY HAVE TO TUNE K AND D
    k_joint = req.k;
    d_joint = req.d;
    return true;
  }
}


bool PoseController::set_LinPD_callback(highlevel_msgs::SetKD::Request  &req, highlevel_msgs::SetKD::Response &res){
   if (req.k < 0 || req.d < 0) {
        return false;
    }
    else{//TODO: MAY HAVE TO TUNE K AND D
      k_task = req.k;
      d_task = req.d;
      return true;
}
}


void PoseController::computePseudoInverse() {
  //full jacobian pseudo inverse
    pseudo_inverse_ = jacobian_.transpose() *(jacobian_ * jacobian_.transpose()).inverse();
    // Transpose the full Jacobian
    jacobian_transpose_ = jacobian_.transpose();
    Tpseudo_inverse_ = pseudo_inverse_.transpose();

    // Compute pseudo-inverse for the linear portion J
    linear_pseudo_inverse_ = linear_jacobian_.transpose() * (linear_jacobian_ * linear_jacobian_.transpose()).inverse();
    // Extract the linear portion of the transposed Jacobian (top 3 rows of J^T)
    Tlinear_jacobian_ = linear_jacobian_.transpose();

    // Compute the pseudo-inverse for the transposed linear portion of J
    Tlinear_pseudo_inverse_ = linear_pseudo_inverse_.transpose();

    ROS_INFO_STREAM("Computed Pseudo-Inverses");
}


void PoseController::computeXdot(){
  //computeJointJacobians(model_, data_);
  getJointJacobian(model_, data_, ee_id_, ReferenceFrame::LOCAL_WORLD_ALIGNED, jacobian_);
  linear_jacobian_ = jacobian_.topRows(3);// Top 3 rows for linear velocity
  ee_fbk_vel_ = jacobian_ * joint_fbk_vel_;    // Top 3 rows for linear velocity
}


void PoseController::computeForwardKinematics(){
  forwardKinematics(model_, data_, joint_fbk_pos_, joint_fbk_vel_);
  ee_fbk_pos_.head<3>() = data_.oMi[ee_id_].translation();
  ee_rotation_ = data_.oMi[ee_id_].rotation();
  tf2::Matrix3x3 rotation_matrix;
  rotation_matrix.setValue(
      ee_rotation_(0, 0), ee_rotation_(0, 1), ee_rotation_(0, 2),
      ee_rotation_(1, 0), ee_rotation_(1, 1), ee_rotation_(1, 2),
      ee_rotation_(2, 0), ee_rotation_(2, 1), ee_rotation_(2, 2)
  );
  rotation_matrix.getRPY(r, p, y);
  ee_fbk_pos_.tail<3>() << r, p, y;
  Quaterniond quat_(ee_rotation_);
  quat_.normalize();
  ee_fbk_quat_.setValue(quat_.x(), quat_.y(), quat_.z(), quat_.w());

  ee_fbk_quat_.normalize();
  pose_.position.x = ee_fbk_pos_(0);
  pose_.position.y = ee_fbk_pos_(1);
  pose_.position.z = ee_fbk_pos_(2);

  pose_.orientation = tf2::toMsg(ee_fbk_quat_);

  //Compute the twist
  computeXdot();
  twist_.linear.x = ee_fbk_vel_(0);
  twist_.linear.y = ee_fbk_vel_(1);
  twist_.linear.z = ee_fbk_vel_(2);

  twist_.angular.x = ee_fbk_vel_(3);//0.0
  twist_.angular.y = ee_fbk_vel_(4);//0.0
  twist_.angular.z = ee_fbk_vel_(5);//0.0

  ee_pose_pub_.publish(pose_);
  ee_twist_pub_.publish(twist_);
  computeWrench();
}


void PoseController::computeX_acc_cmd(){
    ROS_DEBUG("x_acc_ref_ size: %ld", ee_ref_acc_.size());
    ROS_DEBUG("x_dot_ref_ size: %ld", ee_ref_vel_.size());
    ROS_DEBUG("x_dot_fbk_ size: %ld", ee_fbk_vel_.size());
    ROS_DEBUG("x_ref_ size: %ld", ee_ref_pos_.size());
    ROS_DEBUG("x_fbk_ size: %ld", ee_fbk_pos_.size());
	ee_cmd_acc_ = ee_ref_acc_ + d_task * (ee_ref_vel_ - ee_fbk_vel_) + k_task * (ee_ref_pos_ - ee_fbk_pos_);
    ROS_DEBUG("Computed x dot dot cmd");
}


void PoseController::computeWrench(){
  getJointJacobianTimeVariation(model_, data_, ee_id_, ReferenceFrame::LOCAL_WORLD_ALIGNED, jacobian_deriv_);
  computePseudoInverse();
  computeX_acc_cmd();
  //ROS_DEBUG("Tlinear_pseudo_inverse_ size: %ld x %ld", Tlinear_pseudo_inverse_.rows(), Tlinear_pseudo_inverse_.cols());
  //ROS_DEBUG("M_ size: %ld x %ld", M_.rows(), M_.cols());
  //ROS_DEBUG("linear_pseudo_inverse_ size: %ld x %ld", linear_pseudo_inverse_.rows(), linear_pseudo_inverse_.cols());
  if(orientation){
      lambda_ = Tpseudo_inverse_ * M_ * pseudo_inverse_;
      ROS_DEBUG("Computed lambda");
      eta_ = Tpseudo_inverse_ * h_ - (lambda_*jacobian_deriv_ * joint_fbk_vel_);
      ROS_DEBUG("Computed eta");
      ROS_DEBUG("lambda_ size: %ld x %ld", lambda_.rows(), lambda_.cols());
      ROS_DEBUG("x_acc_cmd_ size: %ld x %ld", ee_cmd_acc_.rows(), ee_cmd_acc_.cols());
      ROS_DEBUG("eta_ size: %ld x %ld", eta_.rows(), eta_.cols());

      ee_wrench_ = (lambda_ * ee_cmd_acc_) + eta_;
      ROS_DEBUG("Computed wrench");
  }
  else{
      lambda_ = Tlinear_pseudo_inverse_ * M_ * linear_pseudo_inverse_;
      ROS_DEBUG("Computed lambda");
      eta_ = Tlinear_pseudo_inverse_ * h_ - (lambda_*jacobian_deriv_.topRows(3) * joint_fbk_vel_);
      ROS_DEBUG("Computed eta");
      ROS_DEBUG("lambda_ size: %ld x %ld", lambda_.rows(), lambda_.cols());
      ROS_DEBUG("x_acc_cmd_ size: %ld x %ld", ee_cmd_acc_.rows(), ee_cmd_acc_.cols());
      ROS_DEBUG("eta_ size: %ld x %ld", eta_.rows(), eta_.cols());

      ee_wrench_ = (lambda_ * ee_cmd_acc_) + eta_;
      ROS_DEBUG("Computed wrench");
  }

  computeTorques();
}


void PoseController::computeTorques(){
  if (received_joint_states_ && received_ref_pose_ && received_ref_vel_) {
    if(!redundancy){ //without
      if(!orientation){
        tau_ = Tlinear_jacobian_ * ee_wrench_;
      }
      else{
        tau_ = Tpseudo_inverse_ * ee_wrench_;
      }
    }
    else{//with
      joint_cmd_acc_ = joint_ref_acc_ + d_joint * (joint_ref_vel_ - joint_fbk_vel_) + k_joint * (joint_ref_pos_ - joint_fbk_pos_);
      //ROS_DEBUG("Computed joint_cmd_acc");
      tau_joint_ = (M_*joint_cmd_acc_) + h_;
      //ROS_DEBUG("Computed tau_joint_");
      //ROS_DEBUG("joint_cmd_acc_ size: %d", joint_cmd_acc_.size()); // Ensure this is 7
      //ROS_DEBUG("tau_joint_ size: %d", tau_joint_.size()); // Should be 7
      //ROS_DEBUG("Inverse size: %d x %d", (linear_jacobian_ * M_.inverse() * Tlinear_jacobian_).inverse().rows(), (linear_jacobian_ * M_.inverse() * Tlinear_jacobian_).inverse().cols());
      if(!orientation){//without
        P_ = I_ - Tlinear_jacobian_ * (linear_jacobian_* M_.inverse()* Tlinear_jacobian_).inverse() * linear_jacobian_ * M_.inverse();
        //ROS_DEBUG("Computed P_");
        //ROS_DEBUG("P_ size: %d x %d", P_.rows(), P_.cols()); // Should be 7 x 7
        tau_task_ = Tlinear_jacobian_ * ee_wrench_;
      }
      else{
        P_ = I_ - jacobian_transpose_ * (jacobian_* M_.inverse()* jacobian_transpose_).inverse() * jacobian_ * M_.inverse();
        //ROS_DEBUG("Computed P_");
        //ROS_DEBUG("P_ size: %d x %d", P_.rows(), P_.cols()); // Should be 7 x 7
        tau_task_ = jacobian_transpose_ * ee_wrench_;
      }
      //ROS_DEBUG("Computed tau_task_");
      tau_null_ = P_ * tau_joint_;
      //ROS_DEBUG("Computed tau_null_");
      tau_ = tau_task_ + tau_null_;
      //ROS_DEBUG("Computed tau_");
    }
    for (int i = 0; i < n_joints_; ++i) {
    torques_.data[i] = tau_(i);
      }
    joint_torque_pub_.publish(torques_);
    //ROS_INFO_STREAM("Computed and published torques");
    received_joint_states_ = received_ref_pose_ = received_ref_vel_ = false;
  }
  else{
    ROS_WARN("Did not received all necessary data yet.");
    //ROS_INFO_STREAM("received joint states is: "<<received_joint_states_<<", received ref pose is: "<<received_ref_pose_<<", received ref vel is: "<<received_ref_vel_);
  }
}


void PoseController::run() {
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
    ros::init(argc, argv, "pose_controller");
    ros::NodeHandle nh;

    // Create an object of the MyRosNode class
    PoseController controller(nh);

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Info)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
	controller.run();

    return 0;
}

