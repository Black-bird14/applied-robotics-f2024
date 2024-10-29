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
  q_fbk_.resize(n_joints_);
  q_ref_.resize(n_joints_);
  q_dot_fbk_.resize(n_joints_);
  q_dot_ref_.resize(n_joints_);
  q_acc_cmd_.resize(n_joints_);
  q_acc_ref_.resize(n_joints_);
  q_acc_ref_.setZero();
  h_.resize(n_joints_);
  tau_.resize(n_joints_);
  M_.resize(n_joints_, n_joints_);
  torques_.data.resize(n_joints_);

  joint_torque_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(jTorque_pub_topic, 2);
  service_ = nh_.advertiseService("joint_controller/set_joint_pd", &PoseController::setPD_callback, this);
  jS_subscriber_ = nh_.subscribe(jS_sub_topic, 2, &PoseController::jointState_callback, this);
  refP_subscriber_ = nh_.subscribe(pref_sub_topic, 2, &PoseController::poseRef_callback, this);
  refV_subscriber_ = nh_.subscribe(vref_sub_topic, 2, &PoseController::jointVel_callback, this);
  ROS_INFO_STREAM("Joint Controller node initialised.");

}


bool PoseController::readParameters() {
    ROS_INFO_STREAM("Reading parameters from PoseController.");
    if (!nh_.getParam("gen3/urdf_file_name", urdf_path)) {
        ROS_ERROR("Failed to get 'gen3/urdf_file_name' parameter");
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
            tau_joint_(i) = joint_states -> effort[i]; // retrieve joint torques
        }
    }
    received_joint_states_ = true;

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
  //TODO: populate
}


void PoseController::ee_twistRef_callback(const geometry_msgs::Twist::ConstPtr& reference_twist) {
    //TODO: populate too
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

bool PoseController::setLin_PD_callback(highlevel_msgs::SetKD::Request  &req, highlevel_msgs::SetKD::Response &res){
   if (req.k < 0 || req.d < 0) {
        return false;
    }
    else{
      k_task = req.k;
      d_task = req.d;
      return true;
}

//TODO: "IMPORT" FORWARD KINEMATICS HELPERS FROM KIN CONTROLLER (THEY ALR IN HPP ;) )
//TODO: THIS IS GONNA HAVE TO CHANGE SOMEWHAT DRASTICALLY
void PoseController::computeTorques(){
  q_acc_cmd_ = q_acc_ref_ + d * (q_dot_ref_ - q_dot_fbk_) + k * (q_ref_ - q_fbk_);
  tau_ = (M_*q_acc_cmd_)+h_;

  for (int i = 0; i < n_joints_; ++i) {
    torques_.data[i] = tau_(i);
  }
  joint_torque_pub_.publish(torques_);
}


void PoseController::run() {
    ros::Rate rate(loop_rate_);  // Set loop rate

    while (ros::ok()) {
        ros::spinOnce();    // Call callbacks if any messages are received
        // Check if all necessary data has been received
        if (received_joint_states_ && received_ref_pose_ && received_ref_vel_) {
            pinocchio::computeAllTerms(model_, data_, q_fbk_, q_dot_fbk_);
            M_ = data_.M;
            h_ = data_.nle;
            ROS_INFO_STREAM("nle is: "<<h_);
            computeTorques();//TODO: COMEBACK HERE AND DETERMINE WHICH FN CALL SHOULD BE HERE
            // Reset flags after publishing
            received_joint_states_ = received_ref_pose_ = received_ref_vel_ = false;
        }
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

