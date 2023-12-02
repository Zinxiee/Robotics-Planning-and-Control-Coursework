import roboticstoolbox as rtb
from spatialmath import SE3
import sympy as sy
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
    rtb.PrismaticDH(theta=DH_Table[2][0], a=DH_Table[2][1], alpha=DH_Table[2][2], offset=DH_Table[2][3], qlim=[0.0, 0.5]),
    rtb.PrismaticDH(theta=DH_Table[3][0], a=DH_Table[3][1], alpha=DH_Table[3][2], offset=DH_Table[3][3], qlim=[-0.1, 0.1]),
    rtb.RevoluteDH(d=DH_Table[4][0], a=DH_Table[4][1], alpha=DH_Table[4][2], offset=DH_Table[4][3], qlim=[-np.pi/2,np.pi/2]),
    rtb.RevoluteDH(d=DH_Table[5][0], a=DH_Table[5][1], alpha=DH_Table[5][2], offset=DH_Table[5][3], qlim=[-np.pi,np.pi]),
    rtb.RevoluteDH(d=DH_Table[6][0], a=DH_Table[6][1], alpha=DH_Table[6][2], offset=DH_Table[6][3], qlim=[-np.pi/2,np.pi/2]),
    rtb.RevoluteDH(d=DH_Table[7][0], a=DH_Table[7][1], alpha=DH_Table[7][2], offset=DH_Table[7][3]),
    # Base = spm.SE3[DH_Table[0][0], DH_Table[0][1], DH_Table[0][2], DH_Table[0][3]]
    # Tool = spm.SE3[DH_Table[7][0], DH_Table[7][1], DH_Table[7][2], DH_Table[7][3]]
],
name='BRPPRRRT Manipulator')


print(robot)

#Joint angles:
J1 = np.radians(0)
J2 = np.radians(0)
J4 = np.radians(0)
J5 = np.radians(0)
J6 = np.radians(0)


Joint_Angles = [0, J1, J2, 0, J4, J5, J6, 0] #Joint Angle vector [theta 1, theta 2, theta 3] where theta 3 is set to 0 since it is a dummy joint angle for the end effector
# robot.plot(Joint_Angles,block=True)

# Compute the forward kinematics for the given joint angles
print('The forward Kinematics Transformation Matrix Solution from the base to the End Effector T_Base^Tool :')
Transformation_Matrix = robot.fkine([0, J1, J2, 0, J4, J5, J6, 0])
print(Transformation_Matrix)



# Define BT Translation matrices:
T1 = np.array([
    [1,  0,  0, -0.3 ],
    [0, -1,  0, -0.25],
    [0,  0, -1,  0.2 ],
    [0,  0,  0,  1   ]
])

T2 = np.array([
    [-0.8419, 0,  0.5396, 0.7684],
    [0,      -1,  0,     -0.25  ],
    [0.5396,  0, -0.8419, 1.925 ],
    [0,       0,  0,      1     ]
])

T3 = np.array([
    [-0.0023, -1, 0.1, -0.257],
    [-0.002,   1, 0.2, -0.299],
    [-1,       0, -1,   3.34 ],
    [0,        0, 0,    1    ]
])

# compute inverse kinematics for forward transformation matrix:
Joint_Angles_T1 = robot.ikine_LM(T3) # calculates joint angles with inverse kinematics
Joint_Angles_T2 = robot.ikine_LM(T2)
Joint_Angles_T3 = robot.ikine_LM(T3)
print("The Inverse Kinematics Solution of T1 is: ", Joint_Angles_T1)
print("IK Solution in Degrees: q=", np.round(np.degrees(Joint_Angles_T1.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees

print("The Inverse Kinematics Solution of T2 is: ", Joint_Angles_T2)
print("IK Solution in Degrees: q=", np.round(np.degrees(Joint_Angles_T2.q[:])), "\n")

print("The Inverse Kinematics Solution of T3 is: ", Joint_Angles_T3)
print("IK Solution in Degrees: q=", np.round(np.degrees(Joint_Angles_T3.q[:])), "\n")

# evaluation of error between desired position and actual position of end effector.
# print("Error between desired and actual position of end effector: ", np.linalg.norm(Transformation_Matrix - robot.fkine(pose)))




####### STEP 3 ########
pose_vector = np.array([[np.radians(-60)], 
                       [0.4            ], 
                       [0.1            ], 
                       [np.radians(90) ], 
                       [np.radians(180)], 
                       [np.radians(90) ]])

joint_velocity_vector = np.array([
                    [np.radians(15) ], 
                    [0              ], 
                    [0.1            ], 
                    [np.radians(-30)], 
                    [np.radians(15) ], 
                    [np.radians(10) ]])