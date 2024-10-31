#include "dynamic_controller/pose_controller.hpp"


//TODO: ADAPT THIS CONSTRUCTOR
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
  J_ = MatrixXd::Zero(6, model_.nv);
  J_dot_ = MatrixXd::Zero(6, model_.nv);
  pIJ_linear_.resize(n_joints_, 3);
  pIJT_linear_.resize(3, n_joints_);
  q_fbk_.resize(n_joints_);
  q_ref_.resize(n_joints_);
  q_dot_fbk_.resize(n_joints_);
  q_dot_ref_.resize(n_joints_);
  q_acc_cmd_.resize(n_joints_);
  q_acc_ref_.resize(n_joints_);
  q_acc_ref_.setZero();
  x_fbk_.resize(3);
  x_ref_.resize(3);
  x_dot_fbk_.resize(3);
  x_dot_ref_.resize(3);
  x_acc_cmd_.resize(3);
  x_acc_ref_.resize(3);
  x_acc_ref_.setZero();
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
  ee_id_ = model_.getJointId("end_effector_link")-1;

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
        return false;//TODO: CHECK HOW USED IT IN KIN CONTROLLER
    }

    if (!nh_.getParam("controller/with_redundancy", redundancy)) {
        ROS_ERROR("Failed to get 'controller/with_redundancy' parameter");
        return false;
    }

    return true;
}


void PoseController::jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states){
  for (int i = 0; i < n_joints_; ++i) {
        if (i < joint_states->position.size()) { // Check to avoid out-of-bounds access
            q_fbk_(i) = joint_states->position[i]; // Retrieve joint angles q
            q_dot_fbk_(i) = joint_states -> velocity[i]; //retrieve joint velocities q dot
        }
    }
    received_joint_states_ = true;
    computeAllTerms(model_, data_, q_fbk_, q_dot_fbk_);
    M_ = data_.M;
    h_ = data_.nle;
    computeForwardKinematics();
}


void PoseController::poseRef_callback(const std_msgs::Float64MultiArray::ConstPtr& reference_pose){
    for (int i = 0; i < n_joints_; ++i) {
        if (i < reference_pose->data.size()) {
          q_ref_(i) = reference_pose->data[i];
        }
    }
    received_ref_pose_= true;
}


void PoseController::jointVel_callback(const std_msgs::Float64MultiArray::ConstPtr& ref_vel){
    for (size_t i = 0; i < ref_vel->data.size() && i < q_dot_ref_.size(); ++i) {
        q_dot_ref_(i) = ref_vel->data[i];
    }
    received_ref_vel_= true;
}


void PoseController::ee_poseRef_callback(const geometry_msgs::Pose::ConstPtr& reference_pose) {
  x_ref_(0) = reference_pose->position.x;
  x_ref_(1) = reference_pose->position.y;
  x_ref_(2) = reference_pose->position.z;
  //x_ref_(3) = reference_pose->orientation.x;
  //x_ref_(4) = reference_pose->orientation.y;
  //x_ref_(5) = reference_pose->orientation.z;
  //x_ref_(6) = reference_pose->orientation.w;
}


void PoseController::ee_twistRef_callback(const geometry_msgs::Twist::ConstPtr& reference_twist) {
    x_dot_ref_(0) = reference_twist->linear.x;
    x_dot_ref_(1) = reference_twist->linear.y;
    x_dot_ref_(2) = reference_twist->linear.z;
    //x_dot_ref_(3) = reference_twist->angular.x;
    //x_dot_ref_(4) = reference_twist->angular.y;
    //x_dot_ref_(5) = reference_twist->angular.z;
}


bool PoseController::setPD_callback(highlevel_msgs::SetKD::Request  &req, highlevel_msgs::SetKD::Response &res){
  if (req.k < 0 || req.d < 0) {
    return false;
  }
  else{
    k_joint = req.k;
    d_joint = req.d;
    return true;
  }
}


bool PoseController::set_LinPD_callback(highlevel_msgs::SetKD::Request  &req, highlevel_msgs::SetKD::Response &res){
   if (req.k < 0 || req.d < 0) {
        return false;
    }
    else{
      k_task = req.k;
      d_task = req.d;
      return true;
}
}


void PoseController::computePseudoInverse() {
    // Compute pseudo-inverse for the linear portion J
    pIJ_linear_ = J_linear_.transpose() * (J_linear_ * J_linear_.transpose()).inverse();
    // Transpose the full Jacobian
    MatrixXd JT = J_.transpose();

    // Extract the linear portion of the transposed Jacobian (top 3 rows of J^T)
    JT_linear_ = JT.leftCols(3);

    // Compute the pseudo-inverse for the transposed linear portion of J
    //pIJT_linear_ = J_linear_ * (JT_linear_ * J_linear_).inverse();
    pIJT_linear_ = pIJ_linear_.transpose();
    ROS_INFO_STREAM("Computed Pseudo-Inverses");
}


void PoseController::computeXdot(){
  //computeJointJacobians(model_, data_);
  getJointJacobian(model_, data_, ee_id_, ReferenceFrame::LOCAL_WORLD_ALIGNED, J_);
  J_linear_ = J_.topRows(3);// Top 3 rows for linear velocity
  x_dot_fbk_ = J_linear_ * q_dot_fbk_;    // Top 3 rows for linear velocity
}


void PoseController::computeForwardKinematics(){
  forwardKinematics(model_, data_, q_fbk_, q_dot_fbk_);
  x_fbk_ = data_.oMi[ee_id_].translation();
  ee_rotation_ = data_.oMi[ee_id_].rotation();
  ee_quaternion_.coeffs() = Eigen::Quaterniond(ee_rotation_).coeffs();
  ee_quaternion_.normalize();
  pose_.position.x = x_fbk_(0);
  pose_.position.y = x_fbk_(1);
  pose_.position.z = x_fbk_(2);

  pose_.orientation.x =  ee_quaternion_.coeffs()(0);
  pose_.orientation.y = ee_quaternion_.coeffs()(1);
  pose_.orientation.z = ee_quaternion_.coeffs()(2);
  pose_.orientation.w = ee_quaternion_.coeffs()(3);

  //Compute the twist
  computeXdot();
  twist_.linear.x = x_dot_fbk_(0);
  twist_.linear.y = x_dot_fbk_(1);
  twist_.linear.z = x_dot_fbk_(2);

  twist_.angular.x = 0.0;//x_dot_fbk_(3);
  twist_.angular.y = 0.0;//x_dot_fbk_(4);
  twist_.angular.z = 0.0;//x_dot_fbk_(5);

  ee_pose_pub_.publish(pose_);
  ee_twist_pub_.publish(twist_);
  computeWrench();
}


void PoseController::computeX_acc_cmd(){
    ROS_DEBUG("x_acc_ref_ size: %ld", x_acc_ref_.size());
    ROS_DEBUG("x_dot_ref_ size: %ld", x_dot_ref_.size());
    ROS_DEBUG("x_dot_fbk_ size: %ld", x_dot_fbk_.size());
    ROS_DEBUG("x_ref_ size: %ld", x_ref_.size());
    ROS_DEBUG("x_fbk_ size: %ld", x_fbk_.size());
	x_acc_cmd_ = x_acc_ref_ + d_task * (x_dot_ref_ - x_dot_fbk_) + k_task * (x_ref_ - x_fbk_);
    ROS_DEBUG("Computed x dot dot cmd");
}


void PoseController::computeWrench(){
  getJointJacobianTimeVariation(model_, data_, ee_id_, ReferenceFrame::LOCAL_WORLD_ALIGNED, J_dot_);
  computePseudoInverse();
  computeX_acc_cmd();
    ROS_DEBUG("pIJT_linear_ size: %ld x %ld", pIJT_linear_.rows(), pIJT_linear_.cols());
    ROS_DEBUG("M_ size: %ld x %ld", M_.rows(), M_.cols());
    ROS_DEBUG("pIJ_linear_ size: %ld x %ld", pIJ_linear_.rows(), pIJ_linear_.cols());

  lambda_ = pIJT_linear_ * M_ * pIJ_linear_;
  ROS_DEBUG("Computed lambda");
  eta_ = pIJT_linear_ * h_ - (lambda_*J_dot_.topRows(3) * q_dot_fbk_);
  ROS_DEBUG("Computed eta");
    ROS_DEBUG("lambda_ size: %ld x %ld", lambda_.rows(), lambda_.cols());
    ROS_DEBUG("x_acc_cmd_ size: %ld x %ld", x_acc_cmd_.rows(), x_acc_cmd_.cols());
    ROS_DEBUG("eta_ size: %ld x %ld", eta_.rows(), eta_.cols());

  ee_wrench_ = lambda_ * x_acc_cmd_.head<3>() + eta_;
  ROS_DEBUG("Computed wrench");
  computeTorques();
}

//TODO: THEORETICALLY ALL THIS SHOULD WORK
void PoseController::computeTorques(){
  if (received_joint_states_ && received_ref_pose_ && received_ref_vel_) {
    if(!redundancy){ //without
      ROS_DEBUG("Received everything");
      tau_ = JT_linear_ * ee_wrench_;
    }
    else{//with
      q_acc_cmd_ = q_acc_ref_ + d_joint * (q_dot_ref_ - q_dot_fbk_) + k_joint * (q_ref_ - q_fbk_);
        ROS_DEBUG("Computed q_acc_cmd");
      tau_joint_ = (M_*q_acc_cmd_)+h_;
        ROS_DEBUG("Computed tau_joint_");
        ROS_DEBUG("q_acc_cmd_ size: %d", q_acc_cmd_.size()); // Ensure this is 7
        ROS_DEBUG("tau_joint_ size: %d", tau_joint_.size()); // Should be 7
        ROS_DEBUG("Inverse size: %d x %d", (J_linear_ * M_.inverse() * JT_linear_).inverse().rows(), (J_linear_ * M_.inverse() * JT_linear_).inverse().cols());
      P_ = I_ - (JT_linear_ * (J_linear_* M_.inverse()* JT_linear_).inverse())* J_linear_*M_.inverse();
      ROS_DEBUG("Computed P_");
        ROS_DEBUG("P_ size: %d x %d", P_.rows(), P_.cols()); // Should be 7 x 7
      tau_task_ = JT_linear_ * ee_wrench_;
      ROS_DEBUG("Computed tau_task_");
      tau_null_ = P_ * tau_joint_;
      ROS_DEBUG("Computed tau_null_");
      tau_ = tau_task_ + tau_null_;
      ROS_DEBUG("Computed tau_");
    }
    for (int i = 0; i < n_joints_; ++i) {
    torques_.data[i] = tau_(i);
      }
    joint_torque_pub_.publish(torques_);
    received_joint_states_ = received_ref_pose_ = received_ref_vel_ = false;
  }
  else{
    ROS_WARN("Did not received all necessary data yet.");
    ROS_INFO_STREAM("received joint states is: "<<received_joint_states_<<", received ref pose is: "<<received_ref_pose_<<", received ref vel is: "<<received_ref_vel_);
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

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
	controller.run();

    return 0;
}

