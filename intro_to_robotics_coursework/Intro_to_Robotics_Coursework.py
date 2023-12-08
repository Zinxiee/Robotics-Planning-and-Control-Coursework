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

# Link Lengths:
L0 = 0.1
L1 = 0.2
L2 = 0.3
L3 = 0.3
L4 = 0.1
L5 = 0.05

# initial joint angles:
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
[L0, 0,  0,       0           ],   # base
[0,  0,  0,       theta1, 'q1'],   # revolute joint
[D2, 0,  0,       0,      'q2'],   # prismatic joint
[D3, 0,  twist3,  0,      'q3'],   # prismatic joint
[L1, 0,  0,       theta4, 'q4'],   # revolute joint
[L5, L2, 0,       theta5, 'q5'],   # revolute joint
[L3, 0,  twist5,  theta6, 'q6'],   # revolute joint
[L4, 0,  0,       0           ]    # tool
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

# define inertia tensors: (kg.m^2)
B_inertia = np.diag([0.0244, 0.0244, 0.0077]) # creates diagonal matrix (base not used)
D1_inertia = np.diag([1.088, 1.0882, 0.004])
D2_inertia = np.array([[1.1932, 0.0009, -0.1254],
                       [0.0009, 1.2268, 0.0003], 
                       [-0.1254, 0.0003, 0.0357]])
L1_inertia = np.array([[1.1932, 0.0009, -0.1254],
                       [0.0009, 1.2268, 0.0003], 
                       [-0.1254, 0.0003, 0.0357]])
L2_inertia = np.array([[0.9429, -0.1055, -0.3949], 
                       [-0.1055, 1.0380, -0.2229], 
                       [-0.3949, -0.2229, 0.2714]])
L3_inertia = np.array([[0.3116, -0.1217, -0.1116], 
                       [-0.1217, 0.2520, -0.1440], 
                       [-0.1116, -0.1440, 0.2509]])
L4_inertia = np.array([[0.0110, -0.0087, -0.0019], 
                       [-0.0087, 0.0077, -0.0023], 
                       [-0.0019, -0.0023, 0.00177]])

# Create a custom 6-link planar robot using the SerialLink class #SerialLink is deprecated, use DHRobot instead
robot = rtb.DHRobot( 
[
    # No offsets are defined - they are default zero
    # rtb.RevoluteMDH(d=DH_Table[0][0], a=DH_Table[0][1], alpha=DH_Table[0][2], r=np.transpose([0, 0, 0.05]), m=6.16, I=B_inertia), # Not needed here, defined below
    rtb.RevoluteMDH(d=DH_Table[1][0], a=DH_Table[1][1], alpha=DH_Table[1][2], qlim=[-np.pi,np.pi], r=np.transpose([0, 0, 0.3]), m=9.81, I=L1_inertia), # r represents the COM of the link wrt the joint origin, m is the mass (kg), I is the inertia tensor of the link
    rtb.PrismaticMDH(a=DH_Table[2][1], alpha=DH_Table[2][2], theta=DH_Table[2][3], qlim=[0.0, 0.5], r=np.transpose([0.0526, -1.526e-04, 0.4998]), m=4.767, I=D1_inertia),
    rtb.PrismaticMDH(a=DH_Table[3][1], alpha=DH_Table[3][2], theta=DH_Table[3][3], qlim=[-0.1, 0.1], r=np.transpose([0.0526, -1.526e-04, 0.4998]), m=4.767, I=D2_inertia),
    rtb.RevoluteMDH(d=DH_Table[4][0], a=DH_Table[4][1], alpha=DH_Table[4][2], qlim=[-np.pi/2,np.pi/2], r=np.transpose([0.2203, 0.1271, 0.4761]), m=3.7632, I=L2_inertia),
    rtb.RevoluteMDH(d=DH_Table[5][0], a=DH_Table[5][1], alpha=DH_Table[5][2], qlim=[-np.pi,np.pi], r=np.transpose([0.2208, 0.2812, 0.2578]), m=1.960, I=L3_inertia),
    rtb.RevoluteMDH(d=DH_Table[6][0], a=DH_Table[6][1], alpha=DH_Table[6][2], qlim=[-np.pi/2,np.pi/2], r=np.transpose([0.2207, 0.2671, 0.0583]), m=0.147, I=L4_inertia),
],
base = SE3(0, 0, 0.1),
tool = SE3(0, 0, 0.1),
name='RPPRRR Manipulator')

# TODO: May not work!
(robot.base).r = np.array(np.transpose([0, 0, 0.05])) # COM wrt joint angle
(robot.base).m = np.array(6.16) # Mass in kg
(robot.base).I = np.array(B_inertia) # inertia tensor

print(robot)

#Joint angles: ///// TODO: isnt this the same as variables above?
J1 = 0
J2 = D2
J3 = D3
J4 = 0
J5 = 0
J6 = 0


init_joint_angles = [J1, J2, J3, J4, J5, J6]
robot.plot(init_joint_angles,block=True)

# Compute the forward kinematics for the given joint angles
print('The forward Kinematics Transformation Matrix Solution from the base to the End Effector T_Base^Tool :')
Transformation_Matrix = robot.fkine(init_joint_angles)
print(Transformation_Matrix)

####### STEP 2 ####### 
# to access just the solution for IK, use .q (e.g. joint_angles.q)

# Define Base-Tool Translation matrices for target points to be reached:
desired_pose_T1 = np.array([
    [1,  0,  0, -0.3 ],
    [0, -1,  0, -0.25],
    [0,  0, -1,  0.2 ],
    [0,  0,  0,  1   ]
])

desired_pose_T2 = np.array([
    [0.8419, 0,  0.5396, 0.7684],
    [0,      -1,  0,     -0.25  ],
    [0.5396,  0, -0.8419, 1.925 ],
    [0,       0,  0,      1     ]
])

desired_pose_T3 = np.array([
    [0,     -1,  0,     -0.25  ],
    [0.9,    0, -0.2588, 0.1863],
    [0.2588, 0, 0.9659,  1.064 ],
    [0,      0, 0,       1     ]
])

# compute inverse kinematics for forward transformation matrix:
joint_angles_T1 = robot.ikine_LM(desired_pose_T1, joint_limits=True) # calculates joint angles with inverse kinematics
joint_angles_T2 = robot.ikine_LM(desired_pose_T2, joint_limits=True)
joint_angles_T3 = robot.ikine_LM(desired_pose_T3, joint_limits=True)

# T1
# Check feasibility of T1
print("The Inverse Kinematics Solution of T1 is: ", joint_angles_T1) # is successful
print("IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T1.q[:]))) # print our robotics joint angles (found by inverse kinematics) in degrees
if is_feasible(robot, joint_angles_T1.q) == True:
    print("Solution is correct\n")
else:
    print("find alt solution@@\n") # TODO!!!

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
# TODO Velocity propogation method is to be used to find joint space velocities??

pose_vector = np.array([
                    [np.radians(-60)], 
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

# Tool relative to Base Tf
BtoT_Tf = np.array([
    [0.6791, -0.6403,  0.359,  -0.4475],
    [-0.6403, 0.2775, -0.7162, -0.335 ],
    [0.359,   0.7162,  0.5985,  0.599 ],
    [0,       0,       0,       1     ]])

# Calculate the Jacobian matrix
W_jacobian = np.float16(robot.jacob0(pose_vector)) #manipulator jacobian in world frame
EE_jacobian = np.float16(robot.jacobe(pose_vector)) #manipulator jacobian in end-effector frame
print("\nJacobian Matrix (in world frame):\n", W_jacobian)
print("\nEE JACOBIAN:\n", EE_jacobian)

# Compute the Cartesian velocities
cartesian_velocities = W_jacobian @ joint_velocity_vector # (or: np.dot(jacobian, joint_velocity_vector))
print("Cartesian Velocities:\n", cartesian_velocities)
# The above velocities matrix contains both linear and angular velocities, so let's split them up:
print("End Effector Linear Velocity [X, Y, Z]:", cartesian_velocities[:3])
print("End Effector Angular Velocities [Wx, Wy, Wz]:", cartesian_velocities[3:])

# Determine Static Force and Torque
# Use the equation τ=J^T⋅F to determine the static force and torque at each joint due to the payload at end effector.
# τ = vector of joint torques, J^T = transpose of the Jacobian matrix, F = force vector in Cartesian space.

new_desired_pose = robot.ikine_LM(BtoT_Tf, joint_limits=True) # IK of Tool to base Tf
new_jacobian = np.float16(robot.jacobe(new_desired_pose.q)) # Jacobian in EE because wrench is in EE


# BtoT_R = np.array([
#     [BtoT_Tf[0][0], BtoT_Tf[0][1], BtoT_Tf[0][2]],
#     [BtoT_Tf[1][0], BtoT_Tf[1][1], BtoT_Tf[1][2]],
#     [BtoT_Tf[2][0], BtoT_Tf[2][1], BtoT_Tf[2][2]]])
# rotate_jacobian = np.eye(6)

# rotate_jacobian[:3, :3] = BtoT_R
# rotate_jacobian[3:7, 3:7] = BtoT_R
# print("\n Jacobian matrix: End Effector Frame expressed in Base Frame\n",rotate_jacobian)
# # We will now use this new Jacobian to transform the jacobian in the world frame to the base frame. Then we will find velocity
# base_frame_jacobian = rotate_jacobian @ W_jacobian
# print("\nJacobian in Base Frame:\n", base_frame_jacobian)
# BtoT_velocities = base_frame_jacobian @ joint_velocity_vector
# print("\nVelocities at Tool expressed in Base Frame\n", BtoT_velocities)

# find payload torque
g = 9.81  # gravity in m/s^2
mass = 0.2 # mass load in Kg
wrench_EE = np.array([0, 0, -mass*g, 0, 0, 0]).T # wrench vector applied at EE
force_torque = robot.pay(wrench_EE, new_desired_pose, new_jacobian, frame=1) 
print("\nForce/Torque:\n", force_torque) # First 3 force, last 3 torque
# Calculate the static torques
# static_torques = np.dot(np.transpose(jacobian), gravity_vector)
# print("Static Torques:\n", static_torques)





####### STEP 4 ########

current_pose_vector = np.array([
                        [np.radians(45)], 
                        [0.5           ], 
                        [0.09          ], 
                        [np.radians(90)], 
                        [np.radians(45)], 
                        [np.radians(90)]])

joint_velocity_vector_d = np.array([
                        [np.radians(-35)], 
                        [0.1            ], 
                        [-0.01          ], 
                        [np.radians(-60)], 
                        [np.radians(50) ], 
                        [np.radians(40)]])

#accel takess in new torque! - the max negative torgue. accel goes into rne
# gravity - might be wrench_EE or 

# robot.rne(current_pose_vector, joint_velocity_vector_d, ) see liams msg


####### STEP 5 ########

rtb.tools.trajectory.Trajectory()