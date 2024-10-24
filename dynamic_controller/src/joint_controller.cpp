#include "dynamic_controller/joint_controller.hpp"

//TODO: UPDATE CONSTRUCTOR
JointController::JointController(ros::NodeHandle& nh) : nh_(nh){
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
  J_ = MatrixXd::Zero(6, model_.nv);
  joint_angles_.resize(n_joints_);
  q_dots_.resize(n_joints_);
  q_dot_0_.resize(n_joints_);
  x_dot_ref_.resize(n_joints_);
  x_ref_.resize(3);
  ee_fbk_pose_= Eigen::Vector3d::Zero();
  ee_rotation_= Eigen::Matrix3d::Identity();
  joint_lower_limits_.resize(n_joints_);
  joint_upper_limits_.resize(n_joints_);
  I_ = Eigen::MatrixXd::Identity(n_joints_, n_joints_);
  pIJ_linear_.resize(n_joints_, 3);  // Assuming the pseudo-inverse for a 7-DOF robot
  N_.resize(n_joints_, n_joints_);

  joint_torque_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(cmd_pose_topic, 2);
  jS_subscriber_ = nh_.subscribe(jS_sub_topic, 2, &JointController::jointState_callback, this);
  refP_subscriber_ = nh_.subscribe(pref_sub_topic, 2, &JointController::poseRef_callback, this);
  refV_subscriber_ = nh_.subscribe(vref_sub_topic, 2, &JointController::jointVel_callback, this);
  ROS_INFO_STREAM("Joint Controller node initialised.");

}

bool JointController::readParameters() {
    ROS_INFO_STREAM("Reading parameters from JointController.");
    if (!nh_.getParam("gen3/urdf_file_name", urdf_path)) {
        ROS_ERROR("Failed to get 'gen3/urdf_file_name' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/fbk_joint_state", jS_sub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/fbk_joint_state' parameter");
        return false;
    }

    if (!nh_.getParam("topic_names/cmd_joint_tau", jTorque_pub_topic)) {
        ROS_ERROR("Failed to get 'topic_names/ref_hand_pose' parameter");
        return false;
    }

    if (!nh_.getParam("ref_vel", vref_sub_topic)) {
        ROS_ERROR("Failed to get 'ref_vel' parameter");
        return false;
    }

    if (!nh_.getParam("ref_pos", pref_sub_topic)) {
        ROS_ERROR("Failed to get 'ref_pos' parameter");
        return false;
    }

    if (!nh_.getParam("publish_rate", loop_rate_)) {
        ROS_ERROR("Failed to get 'publish_rate' parameter");
        return false;
    }
/*
    if (!nh_.getParam("gen3/linear/k_att", k_att)) {
        ROS_ERROR("Failed to get 'gen3/linear/k_att' parameter");
        return false;
    }

    if (!nh_.getParam("gen3/linear/max_velocity", max_vel)) {
        ROS_ERROR("Failed to get 'gen3/linear/max_velocity' parameter");
        return false;
    }

    if (!nh_.getParam("controller/with_redundancy", redundancy)) {
        ROS_ERROR("Failed to get 'controller/with_redundancy' parameter");
        return false;
    }*/

    return true;
}

//TODO: UPDATE CALLBACK
void JointController::jointState_callback(const sensor_msgs::JointState::ConstPtr& joint_states){
  for (int i = 0; i < n_joints_; ++i) {
        if (i < joint_states->position.size()) { // Check to avoid out-of-bounds access
            joint_angles_(i) = joint_states->position[i]; // Retrieve joint angles q
            q_dots_(i) = joint_states -> velocity[i]; //retrieve joint velocities q dot
        }
    }
  //TODO: THERE MIGHT BE A FUNCTION CALL TO ADD HERE
}

//TODO: UPDATE CALLBACK
void JointController::poseRef_callback(const geometry_msgs::Pose::ConstPtr& reference_pose){
    x_ref_(0) = reference_pose->position.x; //read reference/target position
    x_ref_(1) = reference_pose->position.y;
    x_ref_(2) = reference_pose->position.z;
    computeInverseKinematics(); //compute the command joint angles using IK
}
void JointController::jointVel_callback(const std_msgs::Float64MultiArray::ConstPtr& ref_vel){
    for (size_t i = 0; i < ref_vel->data.size() && i < q_dot_0_.size(); ++i) {
        q_dot_0_(i) = ref_vel->data[i];
    }
}


void JointController::run() {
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
    ros::init(argc, argv, "joint_controller");
    ros::NodeHandle nh;

    // Create an object of the MyRosNode class
    JointController controller(nh);

    if(ros::console:: set_logger_level(ROSCONSOLE_DEFAULT_NAME,ros::console::levels::Debug)){
      ros::console::notifyLoggerLevelsChanged() ;}
    // Main loop for the node
	controller.run();

    return 0;
}

