# applied-robotics-f2024

***
## Pick and Place using ROS Action
For my final project, I implemented a Pick and Place Task using ROS Actions.  
This implementation makes use of the [roboticsgroup_upatras_gazebo_plugins](https://github.com/roboticsgroup/roboticsgroup_upatras_gazebo_plugins), which provides the action server for gripper control; as well as the action server from A6 which handles end-effector pose control.  
The action client node creates two action clients to request the appropriate server depending on the action type (i.e. pose_action vs gripper_action).  
The pick and place task here is to pick a wooden cube up from a table, and drop it inside a glass cup.  

To view the results [watch the video on YouTube](https://youtu.be/klr_lbR7lCM).  
You will find below, an explanation of the process, i.e. the <b>main</b> targets the robot had to reach in order to carry out this task in a fluid motion.

---
### Initial End-effector and Gripper Positions 
At the start the robot gets in an initial position:
```
## End Effector target position ##
[x, y, z] = [ 0.2, 0.0, 0.5 ]

[roll, pitch, yaw] = [ 0.0, 0.0, 0.0 ]
```
Next, the robot takes its pre-grasp position with respect to the object, i.e. it hovers over the object with the gripper open:
```
## End Effector target position ## 
[x, y, z] = [ 0.345, 0.0, 0.5 ]

[roll, pitch, yaw] = [ 0.0, 0.0, 0.0 ]

## Gripper target (completely open) ##
position: 0.0
effort: 1
```
---
### Intermediate End-effector and Gripper positions
The robot then goes down to the object's level (downward motion on the z-axis):
```
## End Effector target position ## 
[x, y, z] = [ 0.36, 0.0, 0.445 ]

[roll, pitch, yaw] = [ 0.0, 0.0, 0.0 ]
```
It grasps the object then rises up:
```
## Gripper target (somewhat closed) ##
position: 0.6
effort: 1

## End Effector target position ## 
[x, y, z] = [ 0.36, 0.0, 0.7 ]

[roll, pitch, yaw] = [ 0.0, 0.0, 0.0 ]
```
---
### Final End-effector and Gripper Position
It then moves towards the cup (target) and hovers right above it:
```
## End Effector target positions ##  
[x, y, z] = [ 0.453, 0.1, 0.7 ]

[roll, pitch, yaw] = [ 0.0, 0.0, 0.0 ]

### FOLLOWED BY ###
[x, y, z] = [ 0.453, 0.1, 0.6 ]

[roll, pitch, yaw] = [ 0.0, 0.0, 0.0 ]
```
Finally, the robot drops the cube into the cup:
```
## Gripper target (open) ##
position: 0.1
effort: 1 
```
The robot, is able to successfully carry out the Pick and Place task which can be seen by viewing the video above.