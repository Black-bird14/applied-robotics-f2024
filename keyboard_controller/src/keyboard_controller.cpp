#include <ros/ros.h>
#include <std_msgs/String.h>
#include <geometry_msgs/Twist.h>

using namespace std;

//Global twist variable
geometry_msgs::Twist twist;

// Global publisher variable
ros::Publisher publisher;

void call_back_(const std_msgs::String& command){
	ROS_INFO("Keyboard input: %s", command.data.c_str());
	char control = command.data[0];
	
	switch(control){
		case 'u':
			ROS_INFO_STREAM("Turning left...");
			twist.linear.x = 0.5;
			twist.angular.z = 0.5;
			publisher.publish(twist);
			break;
		
		case 'i':
			ROS_INFO_STREAM("Going straight...");
                        twist.linear.x = 0.5;
                        twist.angular.z = 0.0;
                        publisher.publish(twist);
                        break;

		case 'o':
			ROS_INFO_STREAM("Turning right...");
                        twist.linear.x = 0.5;
                        twist.angular.z = -0.5;
                        publisher.publish(twist);
                        break;

		default:
			ROS_INFO_STREAM("Waiting for control input...");
                        twist.linear.x = 0.0;
                        twist.angular.z = 0.0;
                        publisher.publish(twist);
	}

}

int main (int argc, char **argv){
	// initialize ROS
        ros::init(argc, argv, "keyboard_controller_node");
	
	// create a node handle
	ros::NodeHandle node_handle;
	
	// specify the frequency to 1000HZ
        ros::Rate loop(1000);

	// advertise the topic "husky_velocity_controller/cmd_vel" 
	publisher = node_handle.advertise<geometry_msgs::Twist>("/husky_velocity_controller/cmd_vel", 2);

	// listening to topic "teleop/cmd" 
        ros::Subscriber subscriber = node_handle.subscribe("/keyboard_reader/cmd", 2, call_back_);

	//ros::ok() returns false when the program is finished (e.g., when you do Ctrl-C)
        while ( ros::ok() ) {

                // call all the callbacks waiting to be called 
                ros::spinOnce();

                // sleep for any time remaining to the publish rate
                loop.sleep();
	}
	return 0;
}
