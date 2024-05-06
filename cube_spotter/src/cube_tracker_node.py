#!/usr/bin/env python
from __future__ import print_function
from re import X

import roslib
roslib.load_manifest('cube_spotter')
import sys # parses command line arguments
import rospy # ROS Python API
import numpy as np
from std_msgs.msg import String
from sensor_msgs.msg import JointState

from cube_spotter.msg import cubeData
from cube_spotter.msg import cubeArray

from open_manipulator_msgs.msg import OpenManipulatorState
from open_manipulator_msgs.msg import JointPosition
from open_manipulator_msgs.srv import SetJointPosition
from open_manipulator_msgs.srv import GetJointPosition


class cubeTracker:

  def __init__(self, firstCube='r', secondCube='y', thirdCube='b'):

    # Where the block is in the image (start at the centre)
    self.targetX=0.5
    self.targetY=0.5

    # Whether the robot is ready to move (assume it isn't)
    self.readyToMove=False

    # Home postion for the robot to move to
    self.jointPose=[0.0,-1.05,0.357,0.703]

    # Create the subscribers
    self.image_sub = rospy.Subscriber('states',OpenManipulatorState,self.getStates)
    self.joint_state_sub = rospy.Subscriber('joint_states',JointState,self.getJoints)
    self.moving_sub = rospy.Subscriber('cubes',cubeArray,self.getTarget)

    # Create the service caller to move the robot
    self.setPose = rospy.ServiceProxy('goal_joint_space_path', SetJointPosition) # this is used to set a new joint angle request (in xyz)
    self.setGripper = rospy.ServiceProxy('goal_tool_control', SetJointPosition)

    # Defined variables:
    self.targetArea=0 # set target area to 0
    self.joint1 = -0.3 

    # conditionals: 
    self.checkIfInWorkspace = False # if this is True, test to see if blocks are in reachable workspace
    self.beginDetection = False # if this is True, start detecting blocks by colour
    self.approachCubebool = False # if this is True, start approaching the cube
    self.pickBlock = False # when this is True trigger pick procedure
    self.placeBlock = False # when this is True trigger place procedure
    self.scanningBool = False # if this is True, trigger the scanning procedure

    # stop searching for colour if true:
    self.ignoreRed = False
    self.ignoreYellow = False
    self.ignoreBlue = False

    # Stacking order #TODO: Impplement order of block stacking!
    self.firstCube = firstCube
    self.secondCube = secondCube
    self.thirdCube = thirdCube


    ## EXAMPLE POSES - Start by moving the robot to some example positions, and use the gripper

    # Send the robot to "zero"
    self.jointRequest=JointPosition()
    self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
    self.jointRequest.position=[0.0,0.0,0.0,0.0]
    self.setPose(str(),self.jointRequest,1.0)

    rospy.sleep(1) # Wait for the arm to stand up

    # Open the gripper
    self.gripperRequest=JointPosition()
    self.gripperRequest.joint_name=["gripper"]  
    self.gripperRequest.position=[0.01]# 0.01 represents open
    self.setGripper(str(),self.gripperRequest,1.0)

    rospy.sleep(1) # Wait for the gripper to open

    # Close the gripper
    self.gripperRequest=JointPosition()
    self.gripperRequest.joint_name=["gripper"]  
    self.gripperRequest.position=[-0.01]# -0.01 represents closed
    self.setGripper(str(),self.gripperRequest,1.0)

    rospy.sleep(1) # Wait for the gripper to close

    # Send the robot "home"
    self.jointRequest=JointPosition()
    self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
    self.jointRequest.position=[0.0,-1.05,0.357,0.703]
    self.setPose(str(),self.jointRequest,1.0) # this sets the joint angle request in a given time, in seconds

    rospy.sleep(1) # Wait for the arm to stand up

    # As the last movement called was the arm, we dont update the request again below, but it would be necessary if switching between the arm and the gripper.


  # Get the robot's joint positions
  def getJoints(self,data):
    self.jointPose=data.position


  # Get data on if the robot is currently moving
  def getStates(self,data):
    if (data.open_manipulator_moving_state=='"STOPPED"'):
      self.readyToMove=True
    else:
      self.readyToMove=False

  
  def scanForCubes(self):
    print("Scanning for cubes...")
    #TODO: Implement scanning procedure



  def approachCube(self):
    print("Approaching cube...")
    if self.readyToMove == True: # If the robot state is not moving
        if self.checkIfInWorkspace == True and abs(self.targetArea) < 10000:
            if self.targetColour == 'red':
                self.ignoreRed = True
                print("Red cube is out of reach")
            elif self.targetColour == 'yellow':
                self.ignoreYellow = True
                print("Yellow cube is out of reach")
            elif self.targetColour == 'blue':
                self.ignoreBlue = True
                print("Blue cube is out of reach")
            self.approachCubebool, self.checkIfInWorkspace = False, False
            self.beginDetection, self.scanningBool = True, True
          
        if self.approachCubebool == True:
          if abs(self.targetArea)<130000 and abs(self.targetArea)>10000:  
            if self.jointPose[3] > 1.90: 

              self.jointRequest.position[1]=(self.jointPose[1]-(0.1)) 
              self.jointRequest.position[2]=(self.jointPose[2]+(0.1)) 
              self.jointRequest.position[3]=self.jointPose[3]+(0.1)  
            try:  
              self.jointRequest.position[1]=(self.jointPose[1]+(0.2))
              self.jointRequest.position[2]=(self.jointPose[2]-(0.1))
              self.jointRequest.position[3]=self.jointPose[3]-(0.05) 
            except:   
              self.jointRequest.position[1]=(self.jointPose[1]+(0.15)) 

        # if the target area is greater than 130000, initiate pick procedure and perform IK
        if abs(self.targetArea)>130000: 
          self.pickBlock = True 


  def pickupBlock(self):
    print("Picking up block...")
    self.beginDetection = False
    
    #TODO: THIS IS WHERE THE PICKUP PROCEDURE WILL BE IMPLEMENTED
    # Perform IK to pick up the block

  
  def placeBlock(self): 
    print("Placing block...")
    # TODO: Implement place procedure
      

#TODO:
  # Using the data from all the subscribers, call the robot's services to move the end effector
  def aimCamera(self):
    if self.readyToMove==True: # If the robot state is not moving
      if self.jointPose[3] > 1.90:    # Check if value of joint 4's jointPose is greater than 1.9
            self.jointRequest.position[1]=(self.jointPose[1]+(0.15)) 
            self.jointRequest.position[2]=(self.jointPose[2]+(0.1))
            self.jointRequest.position[3]=self.jointPose[3]-(0.15)

      # Extremely simple - aim towards the target using joints [0] and [3]
      if (abs(self.targetY-0.5)>0.025):
        self.jointRequest.position[3]=self.jointPose[3]+(self.targetY-0.5)

      if (abs(self.targetX-0.5)>0.1):
        self.jointRequest.position[0]=self.jointPose[0]-(self.targetX-0.5)

      # check if the target size is over a certain threshold, if so do IK procedure #TODO
      if self.targetArea>30000:
        print(f'{self.targetArea} -> GREATER THAN 30000: NOW PERFORM IK PROCEDURE')
      else:
        print(self.targetArea)

      # This command sends the message to the robot
      self.setPose(str(),self.jointRequest,1.0)
      rospy.sleep(1) # Sleep after sending the service request as you can crash the robot firmware if you poll too fast



  # Find the normalised XY co-ordinate of a cube
  def getTarget(self,data):

    # track largest object
    area=[]
    coX=[]
    coY=[]
    cube_colour=[]

    # Get the red cubes
    for c in range(len(data.cubes)):
      # if (data.cubes[c].cube_colour=='red'):
      area.append(data.cubes[c].area)
      coX.append(data.cubes[c].normalisedCoordinateX)
      coY.append(data.cubes[c].normalisedCoordinateY)
      cube_colour.append(data.cubes[c].cube_colour)
      
    
    # Find the biggest cube
    if (len(area))>0:
      index_max = max(range(len(area)), key=area.__getitem__) # find largest value in the list
      self.targetX=coX[index_max]
      self.targetY=coY[index_max]
      self.targetColour=cube_colour[index_max]
      self.targetArea=area[index_max]
    else: # If you dont find a target, report the centre of the image to keep the camera still
      self.targetX=0.5
      self.targetY=0.5

# Main 
def main(args):
  # firstCube = input("Stacking Order: (Enter 'r', 'y', or 'b')\nFirst Cube: ")
  # secondCube = input("Second Cube: ")
  # thirdCube = input("Third Cube: ")

  Tracker = cubeTracker() # create cubeTracker object
  rospy.init_node('cube_tracker', anonymous=True) # this initialises the ros node
  try:
    #rospy.spin()
    while not rospy.is_shutdown():
      if Tracker.ignoreRed == True and Tracker.ignoreYellow == True and Tracker.ignoreBlue == True:
        print("All cubes have been found")
        break

      if Tracker.scanningBool == True:
        Tracker.scanForCubes(Tracker.joint1)
        if Tracker.joint1 >= 0.25:
          Tracker.joint1 = -0.3

      Tracker.aimCamera() # This is the actual code which controls the robot
  except KeyboardInterrupt:
    print("Shutting down")

if __name__ == '__main__':
    main(sys.argv)