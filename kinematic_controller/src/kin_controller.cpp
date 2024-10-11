#include "kinematic_controller/kin_controller.hpp"

KinematicController::KinematicController(ros::NodeHandle& nh) : nh_(nh){
   if (!readParameters()) {
     ROS_ERROR("Failed to read parameters. Shutting down node.");
     ros::shutdown();  // Optionally shut down the node if parameter loading fails
     return;
    }
  pinocchio::urdf::buildModel(urdf_path, model_, false);
  data_ = pinocchio::Data(model_);  // Create the data object for the model
  //Number of joints
  n_joints_ = model_.nq;
  // 6x7 jacobian matrix
  J_ = Eigen::MatrixXd::Zero(6, model_.nv);
  joint_angles_.resize(n_joints_);
  q_dots_.resize(n_joints_);
  ee_pose_= Eigen::Vector3d::Zero();
  ee_rotation_= Eigen::Matrix3d::Identity();

  ee_pose_pub_ = nh_.advertise<geometry_msgs::Pose>(ee_pose_topic, 2);
  ee_twist_pub_ = nh_.advertise<geometry_msgs::Twist>(ee_twist_topic, 2);
  subscriber_ = nh_.subscribe(pose_sub_topic, 2, &KinematicController::jointState_callback, this);
  ee_id_ = model_.getJointId("end_effector_link")-1;
  ROS_INFO_STREAM("Inverse Kinematic node initialised.");

  //ROS_INFO_STREAM("Subscribing to joint state topic: " , pose_sub_topic);
}
bool KinematicController::readParameters() {
    ROS_INFO_STREAM("Reading parameters from KinematicController.");
    if (!nh_.getParam("gen3/urdf_file_name", urdf_path)) {
        ROS_ERROR("Failed to get 'model_name' parameter");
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

    if (!nh_.getParam("topic_names/fbk_joint_state", pose_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_joint_state' parameter");
        return false;
    }

    if (!nh_.getParam("publish_rate", loop_rate_)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
        return false;
    }
    if (!nh_.getParam("gen3/linear/k_att", k_att)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
        return false;
    }
    if (!nh_.getParam("gen3/linear/max_velocity", max_vel)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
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
  pinocchio::forwardKinematics(model_, data_, joint_angles_);
  computeForwardKinematics();
}
void KinematicController::computeXdot(){
  pinocchio::getJointJacobian(model_, data_, ee_id_, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J_);
  J_linear_= J_.block<3, 7>(0,0);// Top 3 rows for linear velocity

  x_dots_ = J_linear_* q_dots_;
}
void KinematicController::computeForwardKinematics(){
  ee_pose_ = data_.oMi[ee_id_].translation();
  ee_rotation_ = data_.oMi[ee_id_].rotation();
  ee_quaternion_.coeffs() = Eigen::Quaterniond(ee_rotation_).coeffs();
  computeXdot();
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
void KinematicController::computePseudoInverse(const MatrixXd& J){
    // Perform Singular Value Decomposition (SVD)
    JacobiSVD<MatrixXd> svd(J, ComputeThinU | ComputeThinV);

    // Get the singular values
    VectorXd singular_values = svd.singularValues();

    // Create a diagonal matrix for the singular values
    MatrixXd S_inv = MatrixXd::Zero(J.cols(), J.rows());

    // Set the inverted singular values in the diagonal matrix
    for (int i = 0; i < singular_values.size(); ++i) {
        if (singular_values(i) > 1e-6) { // Avoid division by zero
            S_inv(i, i) = 1.0 / singular_values(i);
        }
    }

    // Compute the pseudo-inverse
    pIJ_linear_ = svd.matrixV() * S_inv * svd.matrixU().transpose();
}

void KinematicController::computeInverseKinematics(){
  computePseudoInverse(J_);
  new_q_dots_ = pIJ_linear_* x_dots_;
}
void KinematicController::run() {
    ros::Rate rate(loop_rate_);  // Set loop rate

    while (ros::ok()) {
      	//model_.update() ;
        ros::spinOnce();    // Call callbacks if any messages are received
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
