import roboticstoolbox as rtb
import spatialmath as SE3
import sympy as sp
import numpy as np

# DH Table parameters:
# link twists (alpha.i-1):
twist3 = np.radians(90)
twist5 = np.radians(90)

# link lengths (a.i-1):
L2 = 0.3

# link offset (d.i):
L0 = 0.1
D2 = 0.5
D3 = 0
L1 = 0.2
L3 = 0.3
L4 = 0.1
L5 = 0.05

# joint angles (theta.i):
theta1 = np.radians(0)
theta4 = np.radians(0)
theta5 = np.radians(0)
theta6 = np.radians(0)

#Please note the Robotics toolbox DH Table header content is organised as follows 'd, a==Ln, alpha, offset
# Note: robotics toolbox has DH table headers in order: d, a==Ln, alpha, offset.
# our provided table is in order: alpha, a==Ln, d, offset (so we must rearrange)
# Create the DH table following rtb standard
DH_Table = [
[L0, 0,  0,      0     ],
[0,  0,  0,      theta1],
[D2, 0,  0,      0     ],   # prismatic joint
[D3, 0,  twist3, 0     ],   # prismatic joint
[L1, 0,  0,      theta4],
[L5, L2, twist5, theta5],
[L3, 0,  0,      theta6],
[L4, 0,  0,      0     ]
]
# DH_Table = [ # original DH table
# [0,      0,  L0, 0     ],
# [0,      0,  0,  theta1],
# [0,      0,  D2, 0     ],   # prismatic joint
# [twist3, 0,  D3, 0     ],   # prismatic joint
# [0,      0,  L1, theta4],
# [twist5, L2, L5, theta5],
# [0,      0,  L3, theta6],
# [0,      0,  L4, 0     ]
# ]

# Create a custom 6-link planar robot using the SerialLink class
robot = rtb.SerialLink(
[
    rtb.RevoluteDH(d=DH_Table[0][0], a=DH_Table[0][1], alpha=DH_Table[0][2], offset=DH_Table[0][3]),
    rtb.RevoluteDH(d=DH_Table[1][0], a=DH_Table[1][1], alpha=DH_Table[1][2], offset=DH_Table[1][3], qlim=[-np.pi,np.pi]),
    rtb.PrismaticDH(theta=DH_Table[2][0], a=DH_Table[2][1], alpha=DH_Table[2][2], offset=DH_Table[2][3], qlim=[0,0.5]),
    rtb.PrismaticDH(theta=DH_Table[3][0], a=DH_Table[3][1], alpha=DH_Table[3][2], offset=DH_Table[3][3], qlim=[-0.1,0.1]),
    rtb.RevoluteDH(d=DH_Table[4][0], a=DH_Table[4][1], alpha=DH_Table[4][2], offset=DH_Table[4][3], qlim=[-np.pi/2,np.pi/2]),
    rtb.RevoluteDH(d=DH_Table[5][0], a=DH_Table[5][1], alpha=DH_Table[5][2], offset=DH_Table[5][3], qlim=[-np.pi,np.pi]),
    rtb.RevoluteDH(d=DH_Table[6][0], a=DH_Table[6][1], alpha=DH_Table[6][2], offset=DH_Table[6][3], qlim=[-np.pi/2,np.pi/2]),
    rtb.RevoluteDH(d=DH_Table[7][0], a=DH_Table[7][1], alpha=DH_Table[7][2], offset=DH_Table[7][3]),
    # Base = SPM.SE3[0, 0, 0.1]
    # Tool = SPM.SE3[0, 0, 0.1]
],
name='BRPPRRRT Manipulator')

print(robot)

#Joint angles:
J1 = np.radians(0)
J2 = np.radians(0)
J4 = np.radians(0)
J5 = np.radians(0)
J6 = np.radians(0)

# for x in range(2,90,45):
# # # We define a varying position such that the Joint angle 1 moves 30 degrees from it's previous position while J2 is fixed at 30 degrees
#     # x=np.radians(x)
#     Joint_Angles = [0, J1, J2, x, J4, J5, J6, 0] #Joint Angle vector [theta 1, theta 2, theta 3] where theta 3 is set to 0 since it is a dummy joint angle for the end effector
#     # Plot the robot
#     robot.plot(Joint_Angles,block=True)

Joint_Angles = [0, J1, J2, 0, J4, J5, J6, 0] #Joint Angle vector [theta 1, theta 2, theta 3] where theta 3 is set to 0 since it is a dummy joint angle for the end effector
robot.plot(Joint_Angles,block=True)

# Compute the forward kinematics for the given joint angles
print('The forward Kinematics Transformation Matrix Solution from the base to the End Effector T0_3:')
Transformation_Matrix = robot.fkine([0, J1, J2, 0, J4, J5, J6, 0])
print(Transformation_Matrix)
