#!/usr/bin/env python
from __future__ import print_function
from re import X

import roslib
roslib.load_manifest('cube_spotter')
import sys # parses command line arguments
import rospy # ROS Python API
import numpy as np
import math
from std_msgs.msg import String
from sensor_msgs.msg import JointState

from cube_spotter.msg import cubeData
from cube_spotter.msg import cubeArray

from open_manipulator_msgs.msg import KinematicsPose
from open_manipulator_msgs.msg import OpenManipulatorState
from open_manipulator_msgs.msg import JointPosition

from open_manipulator_msgs.srv import SetJointPosition
from open_manipulator_msgs.srv import GetJointPosition
from open_manipulator_msgs.srv import GetKinematicsPose
from open_manipulator_msgs.srv import SetKinematicsPose




class cubeTracker:

  def __init__(self, firstCube='red', secondCube='yellow', thirdCube='blue'):

    # Where the block is in the image (start at the centre)
    self.targetX=0.5
    self.targetY=0.5

    # Maximum area before IK occurs
    self.MAX_AREA=10000
    # Maximum distance before IK occurs
    self.DIST_MAX = 0.38

    # Whether the robot is ready to move (assume it isn't)
    self.readyToMove=False

    # Home postion for the robot to move to
    self.jointPose=[0.0,-1.05,0.357,0.703]

    # Create the subscribers
    self.image_sub = rospy.Subscriber('states',OpenManipulatorState,self.getStates)
    self.joint_state_sub = rospy.Subscriber('joint_states',JointState,self.getJoints)
    self.moving_sub = rospy.Subscriber('cubes',cubeArray,self.getTarget)
    self.kinematics_sub = rospy.Subscriber('gripper/kinematics_pose', KinematicsPose, self.getKinematics)
    # self.kinematics_sub = rospy.ServiceProxy('goal_task_space_path_position_only', KinematicsPose, self.getKinematics)

    # Create the service caller to move the robot
    self.setPose = rospy.ServiceProxy('goal_joint_space_path', SetJointPosition) # this is used to set a new joint angle request (in xyz)
    self.setGripper = rospy.ServiceProxy('goal_tool_control', SetJointPosition)
    self.get_kinematics_pose = rospy.ServiceProxy('get_kinematics_pose', GetKinematicsPose)
    self.set_kinematics_pose = rospy.ServiceProxy('goal_task_space_path_position_only', SetKinematicsPose) # for IK

    # Defined variables:
    self.targetArea=0 # set target area to 0
    self.joint1 = -0.6 # set joint 1 to -0.6

    # conditionals: 
    self.checkIfInWorkspace = False # if this is True, test to see if blocks are in reachable workspace
    self.beginDetection = False # if this is True, start detecting blocks by colour
    self.approachCubeBool = False # if this is True, start approaching the cube
    self.pickBlockBool = False # when this is True trigger pick procedure
    self.placeBlockBool = False # when this is True trigger place procedure
    self.scanningBool = True # if this is True, trigger the scanning procedure
    self.unstuckMe = False # if this is True, trigger the unstuck procedure

    self.stuckCount = 0

    # stop searching for colour if true:
    self.ignoreColourDict = {firstCube: False, secondCube: False, thirdCube: False}

    self.firstCube, self.secondCube, self.thirdCube = firstCube, secondCube, thirdCube

    # dicts with bool vals to determine which block is being placed
    self.firstCubeDict = {firstCube: True}
    self.secondCubeDict = {secondCube: False}
    self.thirdCubeDict = {thirdCube: False}
    self.numOfBlocks = 0 # counter for number of blocks placed


    ## INIT POSES - show that the program has started

    # Send the robot to "zero"
    # self.jointRequest=JointPosition()
    # self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
    # self.jointRequest.position=[0.0,0.0,0.0,0.0]
    # self.setPose(str(),self.jointRequest,1.0)

    # toggle these poses
    if 1:
      # Send the robot "home"
      self.jointRequest=JointPosition()
      self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
      self.jointRequest.position=[0.0,-1.05,0.357,0.703]
      self.setPose(str(),self.jointRequest,1.0) # this sets the joint angle request in a given time, in seconds

      rospy.sleep(1) # Wait for the arm to stand up

      # Close the gripper
      self.gripperRequest=JointPosition()
      self.gripperRequest.joint_name=["gripper"]  
      self.gripperRequest.position=[-0.01]# -0.01 represents closed
      self.setGripper(str(),self.gripperRequest,1.0)

      rospy.sleep(1) # Wait for the gripper to close

      # Open the gripper
      self.gripperRequest=JointPosition()
      self.gripperRequest.joint_name=["gripper"]  
      self.gripperRequest.position=[0.01]# 0.01 represents open
      self.setGripper(str(),self.gripperRequest,1.0)

      rospy.sleep(1) # Wait for the gripper to open

    # NOTE: As the last movement called was the arm, we don't update the request again below, but it would be necessary if switching between the arm and the gripper.



  # Get the robot's joint positions
  def getJoints(self,data):
    self.jointPose=data.position


  # Get data on if the robot is currently moving
  def getStates(self,data):
    if (data.open_manipulator_moving_state=='"STOPPED"'):
      self.readyToMove=True
    else:
      self.readyToMove=False

  def getKinematics(self, data):
    self.current_kinematics = data.pose
    # print(self.current_kinematics)
    

  
  def scanForCubes(self, joint1):
    print("Scanning for cubes...")
    self.targetArea = 0 # reset target area
    if joint1 < 0.4:    
      # self.jointRequest.position=[joint1,-1.407,0.307,1.870] 
      # self.jointRequest.position=[joint1,-1.109,0.265,1.758]
      # self.jointRequest.position=[joint1,-1.244,0.195,1.885]
      self.jointRequest.position=[joint1,-1.500,0.673,1.572]
      self.setPose(str(), self.jointRequest,1)    
      rospy.sleep(1) 
      self.beginDetection = True
    else:
      self.jointRequest.position[0] = -0.6
      self.setPose(str(), self.jointRequest,1)
      rospy.sleep(1)

    if self.targetArea > 500:
      self.checkIfInWorkspace = True
      self.scanningBool = False
      
      if self.numOfBlocks == 0:
        self.firstCubeDict[self.firstCube] = True # set the first cube to True
      elif self.numOfBlocks == 1:
        self.firstCubeDict[self.firstCube] = False # set the first cube to False
        self.secondCubeDict[self.secondCube] = True # set the second cube to True
      elif self.numOfBlocks == 2:
        self.secondCubeDict[self.secondCube] = False # set the second cube to False
        self.thirdCubeDict[self.thirdCube] = True # set the third cube to True



  def approachCube(self):
    self.approachCubeBool = True
    

    if self.readyToMove == True: # If the robot state is not moving
          
        if self.approachCubeBool == True: # and keep_moving == True:
          print("Approaching cube...")
          if (abs(self.targetArea) < self.MAX_AREA or self.unstuckMe == True) and abs(self.targetArea) > 5300:  
            self.unstuckMe = False
            if self.jointPose[3] > 1.90: 

              self.jointRequest.position[1]=self.jointPose[1]-(0.1) 
              self.jointRequest.position[2]=self.jointPose[2]+(0.1) 
              self.jointRequest.position[3]=self.jointPose[3]+(0.1)  

            try:  
              self.jointRequest.position[1]=self.jointPose[1]+(0.2)
              self.jointRequest.position[2]=self.jointPose[2]-(0.05)
              self.jointRequest.position[3]=self.jointPose[3]-(0.1) 

            except:   
              self.jointRequest.position[1]=(self.jointPose[1]+(0.16)) 

        # # check if the target size is over a certain threshold, if so perform IK procedure
        # if self.targetArea>self.MAX_AREA and abs(self.targetX-0.5)<0.1 and abs(self.targetY-0.5)<0.1 and self.distance < self.DIST_MAX: #check if target area is above MAX_AREA and that the target is centred
        #   print(f'{self.targetArea} -> GREATER THAN MAX_AREA: NOW PERFORM IK PROCEDURE')
        #   self.jointRequest.position[0]=self.jointPose[0]-(self.targetX-0.5)
        #   self.pickBlockBool = True # initiate pick procedure
        # else:
        #   print("Detected Area: ",self.targetArea)

        # Poser = self.setPose(str(),self.jointRequest,1.0)
        # rospy.sleep(1) # Sleep after sending the service request as you can crash the robot firmware if you poll too fast
        
        # # check joint limits are not exceeded - if it is then reset the pose
        # if Poser.is_planned == False:
        #   print("Joint limits exceeded, attempting to fix...")
        #   if self.jointPose[3] > 1.90:    # Check if value of joint 4's jointPose is greater than 1.9
        #       self.jointRequest.position[1]=(self.jointPose[1]+(0.15)) 
        #       self.jointRequest.position[2]=(self.jointPose[2]+(0.1))
        #       self.jointRequest.position[3]=(self.jointPose[3]-(0.15))
        #   else:
        #     self.jointRequest.position=[self.jointPose[0],-1.407,0.307,1.870] 
        #   Poser = self.setPose(str(),self.jointRequest,2.0)
        #   rospy.sleep(2) 

        #   if Poser.is_planned == False:
        #     "Resetting to home position..."
        #     self.jointRequest=JointPosition()
        #     self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
        #     self.jointRequest.position=[0.0,-1.05,0.357,0.703]
        #     self.setPose(str(),self.jointRequest,2.0)
        #     rospy.sleep(2) # Wait for the arm to stand up




        # if the target area is greater than MAX_AREA, initiate pick procedure and perform IK
        # if abs(self.targetArea) > MAX_AREA: #MAX_AREA: 
        #   self.pickBlockBool = True 
        


  def pickupBlock(self): # IK procedure
    print("Picking up block...")
    self.beginDetection = False

    self.targetArea = 0 # wipe target area variable
    
    # Gripper Coords in Task Space:
    self.get_kinematics_pose
    current_pose = self.current_kinematics
    self.x = current_pose.position.x
    self.y = current_pose.position.y
    self.z = current_pose.position.z
    print(f'Current Pose: X:{self.x}, Y:{self.y}, Z:{self.z}')

    z_diff = 0.08 # camera height above gripper
    height_of_cam = self.z + z_diff # height of camera
    # print("Height of camera: ",height_of_cam)
    # print("Distance Cam to Block ",self.distance)
    height_of_block = 0.055

    Dist_camToBlock = (((self.distance)**2) - ((height_of_cam - height_of_block)**2))**(1/2)
    # print("X Distance from camera to block: ",Dist_camToBlock)
    # x_diff = 0.05 # distance from camera to gripper 

    # horizontal distance from base to block
    self.Dist_baseToBlock = abs(Dist_camToBlock + self.x)  # abs to account for imag nums
    print("X Dist base to block: ",self.Dist_baseToBlock)

    print("\nAttempting to pick block via IK...")
    # new_X = self.Dist_baseToBlock*math.cos(self.jointPose[0]) + self.x
    new_Y = self.Dist_baseToBlock*math.sin(self.jointPose[0]) + self.y

    print("Goal Pose: X:",self.Dist_baseToBlock," Y:",new_Y," Z:",0.035)
    
    # IK procedure
    self.new_pose = KinematicsPose()
    # self.new_pose.pose.position.x = self.Dist_baseToBlock
    # self.new_pose.pose.position.y = self.y
    self.new_pose.pose.position.x = self.Dist_baseToBlock
    self.new_pose.pose.position.y = new_Y
    self.new_pose.pose.position.z = 0.035 # block height
    self.new_pose.pose.orientation.z = self.jointPose[0]

    # Now we have the new pose, we can move to a better position to pick up the block:
    self.jointRequest.position=[self.jointPose[0], 0.492, 1.262, -1.508] # or 0.3, -0.82, 1.45, 0.29
    self.setPose(str(),self.jointRequest,2.0)
    rospy.sleep(2)

    kinePose = self.set_kinematics_pose(str(), "gripper", self.new_pose, 1.5)
    rospy.sleep(1.5)

    if kinePose.is_planned:
      print("\nYIPPEE, I'm gonna get ya!\nIK procedure successful! :D\n")
      self.pickBlockBool = False
      self.placeBlockBool = True
    else:
      print("\nIK procedure failed :(\n")
      self.pickBlockBool = False
      # self.jointRequest.position[1]=(self.jointPose[1]+(0.1))
      # self.setPose(str(),self.jointRequest,1.0)
      # rospy.sleep(1)
      # self.DIST_MAX = self.distance - 0.05
      # self.MAX_AREA += 1000
      # self.unstuckMe = True
      # print("Attempting to unstuck...")
      self.stuckCount += 1

      if self.stuckCount > 1:
        print("changing approach...") # TODO: change approach
        # self.jointRequest.position=[self.jointPose[0], -1.407, 0.307, 1.870] # reset to scan position

        # reattempt IK procedure
        kinePose = self.set_kinematics_pose(str(), "gripper", self.new_pose, 1.5)
        rospy.sleep(1.5)

        if kinePose.is_planned:
          print("\nYIPPEE!, I'm gonna get ya!\nIK procedure successful! :D\n")
          self.pickBlockBool = False
          self.placeBlockBool = True
        else:
          print("\nIK procedure failed :(\n")
          self.pickBlockBool = False
          #adjust - move gripper forward
          self.jointRequest=JointPosition()
          self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
          self.jointRequest.position=(self.jointPose[0], self.jointPose[1]+(0.15), self.jointPose[2]-(0.35), self.jointPose[3]-(0.1))
          self.setPose(str(),self.jointRequest,1.0)
          rospy.sleep(1)

          # close gripper
          self.gripperRequest=JointPosition()
          self.gripperRequest.joint_name=["gripper"]
          self.gripperRequest.position=[-0.01]
          self.setGripper(str(),self.gripperRequest,2.0)
          rospy.sleep(2)

          # open gripper
          self.gripperRequest.position=[0.01]
          self.setGripper(str(),self.gripperRequest,1.0)
          rospy.sleep(1)

          # move back to scan position
          self.jointRequest=JointPosition()
          self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
          self.jointRequest.position=[self.jointPose[0], 0.492, 1.262, -1.508]

        self.stuckCount = 0
      

    # Place block in known orientation for correct stacking procedure: #TODO
    # place block at known location
    # self.jointRequest=JointPosition()
    # self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
    # self.jointRequest.position=[self.jointPose[0], self.jointPose[1] - 0.85, self.jointPose[2] + 0.6, self.jointPose[3] + 0.333] # or 0.3, -0.82, 1.45, 0.29
    # self.setPose(str(),self.jointRequest,1.0)
    # rospy.sleep(2)

    # # Open the gripper
    # self.gripperRequest=JointPosition()
    # self.gripperRequest.joint_name=["gripper"]  
    # self.gripperRequest.position=[0.01]# 0.01 represents open
    # self.setGripper(str(),self.gripperRequest,1.0)
    # rospy.sleep(2)

  def unstackProcedure(self):
    print("Unstacking procedure...")

    # Clearing procedure 1:
    self.jointRequest.position=[self.jointPose[0], -0.550, 0.2, 0.15]
    self.setPose(str(), self.jointRequest, 2.0)
    rospy.sleep(2)

    

  
  def placeBlock(self):  # for stacking blocks
    print("Placing procedure...")

    rospy.sleep(1.2)

    # Close the gripper on the cube
    self.gripperRequest=JointPosition()
    self.gripperRequest.joint_name=["gripper"]  
    self.gripperRequest.position=[-0.01]# -0.01 represents closed
    self.setGripper(str(),self.gripperRequest,1.0)

    rospy.sleep(1) # Wait for the gripper to close

    '''
    JOINTS NEED RECONFIGURATION
    -1.550, -0.550, 0.2, 0.15 #clearing space
    -1.600, 0.280, 0.100, 1.150 # stack first block
    -1.600, 0.100, -0.220, 1.570 # stack second block
    -1.600, 0.255, -0.220, 1.570 # compress second block
    -1.600, -0.650, 0.750, -0.150 # stack third block
    -1.600, 0.255, 0.750, -0.150 # compress third block

    

    where to stack the first block:
    -1.29, 0.28, 0.10, 1.15
    then make joint 4 = 0 before finding next block

    where to stop with 2nd block:
    -1.3, 0.1, -0.22, 1.57

    slowly increase joint 2 to 0.255 to stack 2nd block
    then make joint 4 = 0 before finding next block

    safe space for 3rd stack:
    -1.3, 0.035, -1.416, 1.794
    slowly increase joint 2 to 0.255 to stack 2nd block
    then make joint 4 = 0 before finding next block


    ''' 

    # XXX if joint 4 above certain value then stack it above else stack from side
    
    # save IK joint angles:
    self.jointRequest=JointPosition()
    self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]
    self.IK_joint_angles = self.jointRequest.position=[self.jointPose[0], self.jointPose[1], self.jointPose[2], self.jointPose[3]] # save current joint angles

    # save clearing joint angles:
    self.clearing_angles = self.jointRequest.position=[self.jointPose[0], -0.550, 0.2, 0.15] # save clearing joint angles


    # Clearing procedure 1:
    # self.jointRequest.position=[self.jointPose[0], -0.550, 0.2, 0.15] # Clearing space
    self.jointRequest.position=[self.jointPose[0], self.clearing_angles[1], self.clearing_angles[2], self.jointPose[3]] # Clearing space
    self.setPose(str(), self.jointRequest, 2.0)
    rospy.sleep(2)      

    # # Place block in Known location for correct stacking procedure:
    # self.jointRequest.position=[-1.140, self.IK_joint_angles[1], self.IK_joint_angles[2], self.IK_joint_angles[3]]
    # self.setPose(str(), self.jointRequest, 2.0)
    # rospy.sleep(2)

    # # Open the gripper
    # self.gripperRequest=JointPosition()
    # self.gripperRequest.joint_name=["gripper"]
    # self.gripperRequest.position=[0.01]# 0.01 represents open
    # self.setGripper(str(),self.gripperRequest,1.0)
    # rospy.sleep(1)

    # Clearing procedure 2:
    self.jointRequest=JointPosition()
    self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]
    self.jointRequest.position=[-1.6, self.clearing_angles[1], self.clearing_angles[2], self.clearing_angles[3]] # Clearing space
    self.setPose(str(), self.jointRequest, 2.0)
    rospy.sleep(2)      
    
    self.beginDetection = True # begin accepting new cube values



    if self.firstCubeDict[self.firstCube] == True: 
      print("Placing first block...")

      self.ignoreColourDict[self.firstCube], self.scanningBool = True, True
          
      # self.jointRequest.position=[-1.25, 0.55, 0.75, -1.05] # HOVER POSITION 
      # self.jointRequest.position=[-1.600, 0.280, 0.100, 1.150] # stack first block
      # self.jointRequest.position=[-1.600, 0.46, 1.09, -1.25] # stack first block # INITIAL
      self.jointRequest.position=[-1.600, 0.503, 1.177, -1.365] # stack first block # INITIAL
      self.setPose(str(), self.jointRequest, 2.0)
      rospy.sleep(2) 

      # self.jointRequest.position=[-1.25, 0.65, 0.69, -1.15]  # PLACE DOWN 
      # self.setPose(str(), self.jointRequest, 2.0)
      # rospy.sleep(2)


    if self.secondCubeDict[self.secondCube] == True:
      print("Placing second block...")

      self.ignoreColourDict[self.secondCube], self.scanningBool = True, True

      # self.jointRequest.position=[-1.600, 0.100, -0.220, 1.570] # stack second block
      self.jointRequest.position=[-1.600, -0.371, 0.988, -0.285] # stack second block INITIAL SAFETY
      self.setPose(str(), self.jointRequest, 2.0)
      rospy.sleep(2) 

      # self.jointRequest.position=[-1.600, 0.255, -0.220, 1.570] # compress second block
      self.jointRequest.position=[-1.600, -0.078, 1.127, -0.703] # COMPRESS INITIAL
      self.setPose(str(), self.jointRequest, 3.0)
      rospy.sleep(3)

      
    if self.thirdCubeDict[self.thirdCube] == True:
      print("Placing third block...")

      for i in self.ignoreColourDict:
        self.ignoreColourDict[i] = True

      # self.jointRequest.position=[-1.600, -0.650, 0.750, -0.150] # stack third block
      self.jointRequest.position=[-1.600, -0.491, 0.792, -0.020] # INIT SAFETY
      self.setPose(str(), self.jointRequest, 2.0)
      rospy.sleep(2)

      # self.jointRequest.position=[-1.600, 0.255, 0.750, -0.150] # compress third block
      self.jointRequest.position=[-1.600, -0.407, 0.951, -0.281]
      self.setPose(str(), self.jointRequest, 2.0)
      rospy.sleep(2)

      self.numOfBlocks = 3


    # General procedure for releasing block and clearing the stack to prevent knocking over of blocks
    self.gripperRequest=JointPosition()
    self.gripperRequest.joint_name=["gripper"]  
    self.gripperRequest.position=[0.01]# 0.01 represents open
    self.setGripper(str(),self.gripperRequest,1.0)
    rospy.sleep(2)

    self.jointRequest=JointPosition()
    self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]
    self.jointRequest.position=[self.jointPose[0], self.clearing_angles[1], self.clearing_angles[2], self.clearing_angles[3]] # Clearing space 
    self.setPose(str(), self.jointRequest, 2.0)
    rospy.sleep(2)

    if self.numOfBlocks == 3:

      # Hammer Time
      self.jointRequest.position=[-1.600, 0.012, 0.630, -0.836]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)

      # clear the stack
      self.jointRequest.position=[self.jointPose[0], self.clearing_angles[1], self.clearing_angles[2], self.clearing_angles[3]] # Clearing space 
      self.setPose(str(), self.jointRequest, 2.0)
      rospy.sleep(2)
      
      # do a boogie
      print("Commencing boogie...")
      self.jointRequest.position=[0.012, -1.247, 0.407, 0.699]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)
      self.jointRequest.position=[0.279, -1.043, 0.302, 0.094]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)
      self.jointRequest.position=[0.012, -1.247, 0.407, 0.699]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)
      self.jointRequest.position=[-0.471, -1.043, 0.302, 0.094]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)
      self.jointRequest.position=[0.012, -1.247, 0.407, 0.699]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)
      self.jointRequest.position=[-0.040, -0.868, -0.213, 1.164]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)
      self.jointRequest.position=[0.012, -1.247, 0.407, 0.699]
      self.setPose(str(), self.jointRequest, 1.0)
      rospy.sleep(1)
      
    self.scanningBool = True 


  # Using the data from all the subscribers, call the robot's services to move the end effector
  def aimCamera(self):
    
    if self.readyToMove==True: # If the robot state is not moving
      if self.jointPose[3] > 1.90:    # Check if value of joint 4's jointPose is greater than 1.9
            self.jointRequest.position[1]=(self.jointPose[1]+(0.15)) 
            self.jointRequest.position[2]=(self.jointPose[2]+(0.1))
            self.jointRequest.position[3]=(self.jointPose[3]-(0.15))

      # Extremely simple - aim towards the target using joints [0] and [3]
      if (abs(self.targetY-0.5)>0.05):
        self.jointRequest.position[3]=self.jointPose[3]+((self.targetY-0.5)/2) 

      if (abs(self.targetX-0.5)>0.05):
        self.jointRequest.position[0]=self.jointPose[0]-(self.targetX-0.5)

      # check if the target size is over a certain threshold, if so perform IK procedure
      if self.targetArea>self.MAX_AREA and abs(self.targetX-0.5)<0.1 and abs(self.targetY-0.5)<0.1:  #and self.distance < self.DIST_MAX:  #check if target area is above MAX_AREA and that the target is centred
        print(f'{self.targetArea} -> GREATER THAN MAX_AREA: NOW PERFORM IK PROCEDURE')
        self.jointRequest.position[0]=self.jointPose[0]-(self.targetX-0.5)
        self.pickBlockBool = True # initiate pick procedure
      else:
        print("Detected Area: ",self.targetArea)
        if self.targetArea < 5200:
          self.scanningBool = True
        elif self.checkIfInWorkspace == True and (self.distance > 0.38 or abs(self.targetArea) < 7600): # this checks if the block is in the workspace, if not it is ignored and the block order is adjusted
          if len(self.targetColour) == 0:
              self.beginDetection, self.scanningBool = True, True
              pass
          self.ignoreColourDict[self.targetColour] = True 
          print(f'\n{self.targetColour} cube is out of reach!\n{self.targetColour} cube is being ignored\n')
          if self.firstCube == self.targetColour:
            self.firstCubeDict[self.firstCube] = False # set the first cube to False
            self.firstCube = self.secondCube # set the first cube to the second cube
            self.firstCubeDict[self.firstCube] = True # set the new first cube to True
            self.secondCubeDict[self.secondCube] = False # set the second cube to False
            self.secondCube = self.thirdCube # set the second cube to the third cube
            self.secondCubeDict[self.secondCube] = False # set the new second cube to True
          elif self.secondCube == self.targetColour:
            self.secondCubeDict[self.secondCube] = False # set the second cube to False
            self.secondCube = self.thirdCube # set the second cube to the third cube
            self.secondCubeDict[self.secondCube] = True # set the new second cube to True

          # if self.numOfBlocks == 0:
          #   self.firstCubeDict[self.firstCube] = False
          # elif self.numOfBlocks == 1:
          #   self.secondCubeDict[self.secondCube] = False
          # elif self.numOfBlocks == 2:
          #   self.thirdCubeDict[self.thirdCube] = False

          self.targetArea = 0 # wipe target area variable
          self.approachCubeBool, self.checkIfInWorkspace, self.pickBlockBool = False, False, False
          self.beginDetection, self.scanningBool = True, True



      # self.setPose(str(),self.jointRequest,1.0)
      poser = self.setPose(str(),self.jointRequest,1.0)
      rospy.sleep(1) # Sleep after sending the service request as you can crash the robot firmware if you poll too fast
      
      # check joint limits are not exceeded - if it is then reset the pose
      if poser.is_planned == False:
        print("Joint limits exceeded, attempting to fix...")
        if self.jointPose[3] > 1.90:    # Check if value of joint 4's jointPose is greater than 1.9
            self.jointRequest.position[1]=(self.jointPose[1]+(0.15)) 
            self.jointRequest.position[2]=(self.jointPose[2]+(0.1))
            self.jointRequest.position[3]=(self.jointPose[3]-(0.15))
        else:
          self.jointRequest.position=[self.jointPose[0],-1.407,0.307,1.870] 
        Poser = self.setPose(str(),self.jointRequest,2.0)
        rospy.sleep(2) 

        if Poser.is_planned == False:
          "Resetting to home position..."
          self.jointRequest=JointPosition()
          self.jointRequest.joint_name=["joint1","joint2","joint3","joint4"]  
          self.jointRequest.position=[0.0,-1.05,0.357,0.703]
          self.setPose(str(),self.jointRequest,2.0)
          rospy.sleep(2) # Wait for the arm to stand up




  # Find the normalised XY co-ordinate of a cube
  def getTarget(self,data):
    # print("Getting target data...")

    # track largest object
    cube_colour=[]
    coX=[]
    coY=[]
    area=[]
    distance=[]

    # Get the cubes
    if self.beginDetection == True:
      for c in range(len(data.cubes)):
        if data.cubes[c].cube_colour in [self.firstCube, self.secondCube, self.thirdCube]:
          if self.ignoreColourDict[data.cubes[c].cube_colour] == True:
            continue
          else:
            if self.firstCubeDict[self.firstCube] == True and data.cubes[c].cube_colour == str(self.firstCube):
              cube_colour.append(data.cubes[c].cube_colour)
              coX.append(data.cubes[c].normalisedCoordinateX)
              coY.append(data.cubes[c].normalisedCoordinateY)
              area.append(data.cubes[c].area)
              distance.append(data.cubes[c].distance)

            elif self.secondCubeDict[self.secondCube] == True and data.cubes[c].cube_colour == self.secondCube:
              cube_colour.append(data.cubes[c].cube_colour)
              coX.append(data.cubes[c].normalisedCoordinateX)
              coY.append(data.cubes[c].normalisedCoordinateY)
              area.append(data.cubes[c].area)
              distance.append(data.cubes[c].distance)

            elif self.thirdCubeDict[self.thirdCube] == True and data.cubes[c].cube_colour == self.thirdCube:
              cube_colour.append(data.cubes[c].cube_colour)
              coX.append(data.cubes[c].normalisedCoordinateX)
              coY.append(data.cubes[c].normalisedCoordinateY)
              area.append(data.cubes[c].area)
              distance.append(data.cubes[c].distance)
    
    # Find the biggest cube
    if (len(area))>0:
      index_max = max(range(len(area)), key=area.__getitem__) # find largest value in the list
      index_min = min(range(len(distance)), key=distance.__getitem__) # find the smallest value in the list
      self.targetX=coX[index_max]
      self.targetY=coY[index_max]
      self.targetColour=cube_colour[index_max]
      self.targetArea=area[index_max]
      self.distance = distance[index_min] # find smallest distance
    else: # If you dont find a target, report the centre of the image to keep the camera still
      self.targetX=0.5
      self.targetY=0.5
    
    
# Main 
def main(args):
  firstCube = input("Stacking Order: (Enter 'red', 'yellow', 'blue', 'purple', 'orange' or 'green')\nFirst Cube: ")
  secondCube = input("Second Cube: ")
  thirdCube = input("Third Cube: ")

  Tracker = cubeTracker(firstCube, secondCube, thirdCube) # create cubeTracker object
  rospy.init_node('cube_tracker', anonymous=True) # this initialises the ros node
  try:
    # rospy.spin()
    while not rospy.is_shutdown():
      if Tracker.ignoreColourDict[Tracker.firstCube] == True and Tracker.ignoreColourDict[Tracker.secondCube] == True and Tracker.ignoreColourDict[Tracker.thirdCube] == True:
        print("Yaaaaay!\nAll cubes have been found")
        Tracker.numOfBlocks = 3
        Tracker.scanningBool, Tracker.placeBlockBool = False, False
        exit()

      if Tracker.scanningBool == True:
        Tracker.scanForCubes(Tracker.joint1)
        Tracker.joint1 += 0.14
        if Tracker.joint1 >= 0.25:
          Tracker.joint1 = -0.6
      
      elif Tracker.pickBlockBool == False or Tracker.unstuckMe == True:
        Tracker.aimCamera() 
        rospy.sleep(1)
        Tracker.approachCube()  
      if Tracker.pickBlockBool == True and Tracker.placeBlockBool == False:
        Tracker.pickupBlock()

      if Tracker.placeBlockBool == True:
        Tracker.placeBlock()
        Tracker.pickBlockBool, Tracker.placeBlockBool = False, False
        Tracker.firstCubeDict[Tracker.firstCube] = False # set the first cube to False
        Tracker.secondCubeDict[Tracker.secondCube] = True # set the second cube to True
        Tracker.thirdCubeDict[Tracker.thirdCube] = False # set the third cube to False
        Tracker.numOfBlocks += 1

        if Tracker.numOfBlocks == 2:
          Tracker.firstCubeDict[Tracker.firstCube] = False # set the first cube to False
          Tracker.secondCubeDict[Tracker.secondCube] = False # set the second cube to False
          Tracker.thirdCubeDict[Tracker.thirdCube] = True # set the third cube to True
          Tracker.placeBlockBool, Tracker.pickBlockBool = False, False

        if Tracker.numOfBlocks == 3:
          print("Yaaaaaaay, All blocks have been placed!")
          break
        


  except KeyboardInterrupt:
    print("Shutting down")

if __name__ == '__main__':
    main(sys.argv)
    

    # Initiating Test object for testing purposes:
    # Test = cubeTracker()

    # pose = Test.pose.position
    # Test.getKinematics(str(), "gripper", pose, 4)

    # Test.placeBlock()
    # Test.secondCubeDict[Test.secondCube] == True
    # Test.placeBlock()
    # Test.thirdCubeDict[Test.thirdCube] == True
    # Test.placeBlock()

    # Test.pickupBlock()