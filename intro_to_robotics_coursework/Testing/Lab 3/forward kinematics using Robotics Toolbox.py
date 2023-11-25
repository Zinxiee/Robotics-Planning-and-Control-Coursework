# This section illustrates the computation of the forward kinematics (FK) of a 2 DOF Planar Robot using the robotics toolbox library which can also be used to perform a variety of robotics operations
'''
Write a Python Code which computes the forward transformation matrix from the Base to
the End-Effector ^Base (T)vEffector using the D-H Table with the roboticstoolbox library, if the
links lengths are L1=L2=0.5m and the corresponding Joints angles are θ1 =30° and θ2 =50
'''

import numpy as np
import roboticstoolbox as rtb

# Define the DH Table parameters
theta1 = np.radians(0) # Joint angle theta1
theta2 = np.radians(0) # Joint angle theta2
L0 = 0 # Base Link length (not used)
L1 = 0.5 # Link 1 length in meters
L2 = 0.5 # Link 2 length in meters

# Define the custom 3-row DH table (theta1 and theta2 are the only non-zero parameters)
# Please note the Robotics toolbox DH Table header content is organised as follows 'd, a==Ln, alpha, offset'
# While our table so far is organised as 'Ln, alpha,d,offset' so we have to rearrange the table first before we can use it with the serial link robot function
DH_Table = [
[0, 0, 0, theta1],
[L1, 0, 0, theta2],
[L2, 0, 0, 0], # Setting alpha to zero for the third joint
]
##### So rearranging the DH Table to conform with the Robotics toolbox's expectation
## Also note that since both links can align do not define theta at this point unless there is a fixed offset angle with respect to the L1 and L2 frames

#The joint angles will later be used as inputs also note that the end effector is fixed to the end of Link 2 and so its joint angle will be a dummy variable of zero to satisfy the robotics toolbox function.
DH_Table = [
[0, L0, 0, theta1],
[0, L1, 0, theta2],
[0, L2, 0, 0], # Setting alpha to zero for the third joint
]

# Create a custom 2-link planar robot using the SerialLink class
robot = rtb.SerialLink(
[
rtb.RevoluteDH(d=DH_Table[0][0], a=DH_Table[0][1], alpha=DH_Table[0][2],
offset=DH_Table[0][3]),
rtb.RevoluteDH(d=DH_Table[1][0], a=DH_Table[1][1], alpha=DH_Table[1][2],
offset=DH_Table[1][3]),
rtb.RevoluteDH(d=DH_Table[2][0], a=DH_Table[2][1], alpha=DH_Table[2][2],
offset=DH_Table[2][3]),
],
name='Planar2'
)
print(robot)
# Define the joint angles for which you want to compute the forward kinematics
J1 = np.radians(30) # Joint angle 1 in radians
J2 = np.radians(50) # Joint angle 2 in radians
# Compute the forward kinematics for the given joint angles
print('The forward Kinematics Transformation Matrix Solution from the base to the End Effector T0_3:')
Transformation_Matrix = robot.fkine([J1, J2,0])
print(Transformation_Matrix)