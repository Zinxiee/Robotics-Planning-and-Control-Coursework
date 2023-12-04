##### F229645 #####
import roboticstoolbox as rtb
from spatialmath import SE3
import sympy as sp
import numpy as np
# FOR SYMBOL MANIPULATION USE sy.pi instead of np.pi

##### FUNCTIONS: ######

def is_feasible(robot, joint_angles):
    """
    This is to Check if the joint angles are within the robot's accessible workspace.

    Parameters:
    - robot: Robot model from robotics toolbox
    - joint_angles: List of joint angles

    Returns:
    - True if joint angles are within limits of the workspace, False otherwise
    """
    joint_limits = robot.qlim  # ensure each joint limit of robot has qlim attributes
    # print("angles:", joint_angles) # testing
    # print("limits:", joint_limits) # testing
    # print("ZIP", list(zip(joint_angles, np.transpose(joint_limits)))) # testing
    for angle, limit in zip(joint_angles, np.transpose(joint_limits)): # transposed to align angles and limits correctly
        if angle < limit[0] or angle > limit[1]:
            print("Target point is outside of Robot's reach:\nangle", angle, "is outside limits", limit[0], "and", limit[1])
            return False  # Joint angle is outside limits, return False

    return True  # All joint angles are within limits, return True

####################### end of functions


# DH Table parameters:
# link twists (alpha.i-1):
twist3 = np.radians(90)
twist5 = np.radians(90)

# Joint Lengths:
L0 = 0.1
L1 = 0.2
L2 = 0.3
L3 = 0.3
L4 = 0.1
L5 = 0.05

# Initial Joint variables:
theta1 = np.radians(0) #R
D2 = 0.5               #P
D3 = 0                 #P
theta4 = np.radians(0) #R
theta5 = np.radians(0) #R
theta6 = np.radians(0) #R

#Please note the Robotics toolbox DH Table header content is organised as follows 'd, a==Ln, alpha, offset
# NOTE: robotics toolbox has DH table headers in order: d, a==Ln, alpha, offset.
# NOTE: our provided table is in order: alpha, a==Ln, d, offset (so we must rearrange)

# robotics toolbox is defined
# Create the DH table following rtb standard
DH_Table = [
[L0, 0,  0,       0     ],
[0,  0,  0,       theta1],
[D2, 0,  0,       0     ],   # prismatic joint
[D3, 0,  twist3,  0     ],   # prismatic joint
[L1, 0,  0,       theta4],
[L5, L2, twist5,  theta5],
[L3, 0,  0,       theta6],
[L4, 0,  0,       0     ]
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
    # No offsets are defined - they are default zero
    rtb.RevoluteDH(d=DH_Table[1][0], a=DH_Table[1][1], alpha=DH_Table[1][2], qlim=[-np.pi,np.pi]),
    rtb.PrismaticDH(a=DH_Table[2][1], alpha=DH_Table[2][2], theta=DH_Table[2][3], qlim=[0.0, 0.5]),
    rtb.PrismaticDH(a=DH_Table[3][1], alpha=DH_Table[3][2], theta=DH_Table[3][3], qlim=[-0.1, 0.1]),
    rtb.RevoluteDH(d=DH_Table[4][0], a=DH_Table[4][1], alpha=DH_Table[4][2], qlim=[-np.pi/2,np.pi/2]),
    rtb.RevoluteDH(d=DH_Table[5][0], a=DH_Table[5][1], alpha=DH_Table[5][2], qlim=[-np.pi,np.pi]),
    rtb.RevoluteDH(d=DH_Table[6][0], a=DH_Table[6][1], alpha=DH_Table[6][2], qlim=[-np.pi/2,np.pi/2]),
],
base = SE3(0, 0, 0.1),
tool = SE3(0, 0, 0.1),
name='RPPRRR Manipulator')

print(robot)

#Joint angles: ///// TODO: isnt this the same as variables above?
J1 = 0
J2 = D2
J3 = D3
J4 = 0
J5 = 0
J6 = 0


init_joint_angles = [J1, J2, J3, J4, J5, J6] #Joint Angle vector [theta 1, theta 2, theta 3] where theta 3 is set to 0 since it is a dummy joint angle for the end effector
# robot.plot(Joint_Angles,block=True)

# Compute the forward kinematics for the given joint angles
print('The forward Kinematics Transformation Matrix Solution from the base to the End Effector T_Base^Tool :')
Transformation_Matrix = robot.fkine(init_joint_angles)
print(Transformation_Matrix)

####### STEP 2 #######

# Define Base-Tool Translation matrices for target points to be reached:
desired_pose_T1 = np.array([
    [1,  0,  0, -0.3 ],
    [0, -1,  0, -0.25],
    [0,  0, -1,  0.2 ],
    [0,  0,  0,  1   ]
])

desired_pose_T2 = np.array([
    [-0.8419, 0,  0.5396, 0.7684],
    [0,      -1,  0,     -0.25  ],
    [0.5396,  0, -0.8419, 1.925 ],
    [0,       0,  0,      1     ]
])

desired_pose_T3 = np.array([
    [-0.0023, -1, 0.1, -0.257],
    [-0.002,   1, 0.2, -0.299],
    [-1,       0, -1,   3.34 ],
    [0,        0, 0,    1    ]
])

# compute inverse kinematics for forward transformation matrix:
joint_angles_T1 = robot.ikine_LM(desired_pose_T1, joint_limits=True) # calculates joint angles with inverse kinematics
joint_angles_T2 = robot.ikine_LM(desired_pose_T2, joint_limits=True)
joint_angles_T3 = robot.ikine_LM(desired_pose_T3, joint_limits=True)

# T1
# Check feasibility of T1
print("The Inverse Kinematics Solution of T1 is: ", joint_angles_T1) # is successful
print("IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T1.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees
if is_feasible(robot, joint_angles_T1.q) == True:
    print("Solution is correct")
else:
    print("find alt solution@@\n")

# T2
# Check feasibility of 
print("The Inverse Kinematics Solution of T2 is: ", joint_angles_T2) # isn't successful - outside workspace?
print("IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T2.q[:])), "\n")
if is_feasible(robot, joint_angles_T2.q) == True:
    print("Solution is correct")
else:
    print("find alt solution@@\n")

# T3
# Check feasibility of T3
print("The Inverse Kinematics Solution of T3 is: ", joint_angles_T3) # isn't successful - outside workspace?
print("IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T3.q[:])), "\n")
if is_feasible(robot, joint_angles_T3.q) == True:
    print("Solution is correct")
else:
    print("find alt solution@@\n")

# evaluation of error between desired position and actual position of end effector.
# print("Error between desired and actual position of end effector: ", np.linalg.norm(Transformation_Matrix - robot.fkine(pose)))


## Symbolic representation for analytical solution:
def symbolic_transformation(DH):
    # Define symbolic variables
    alpha, a, d, theta = DH
    s = sp.sin
    c = sp.cos




####### STEP 3 ########
# Velocity propogation method is to be used to find joint space velocities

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

# Calculate the Jacobian matrix
jacobian = robot.jacob0(pose_vector) # NOTE: did have init_joint_angles in here. check if correct?
print("Jacobian Matrix:\n", jacobian)

# Compute the Cartesian velocities
cartesian_velocities = jacobian @ joint_velocity_vector # (or: np.dot(jacobian, joint_velocity_vector))
print("Velocities:\n", cartesian_velocities)
# The above velocities matrix contains both linear and angular velocities, so let's split them up:
print("End Effector Linear Velocity [X, Y, Z]:", cartesian_velocities[:3])
print("End Effector Angular Velocities [Wx, Wy, Wz]:", cartesian_velocities[3:])

# Determine Static Force and Torque
# Use the equation τ=J^T⋅F to determine the static force and torque at each joint due to the payload at end effector.
# τ = vector of joint torques, J^T = transpose of the Jacobian matrix, F = force vector in Cartesian space.

# Define the gravity vector
g = 9.81  # m/s^2
gravity_vector = np.array([0, 0, -0.2 * g]) # representing force due to gravity

# Calculate the static torques
# static_torques = np.dot(np.transpose(jacobian), gravity_vector)
# print("Static Torques:\n", static_torques)
