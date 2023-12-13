##### F229645 #####
import roboticstoolbox as rtb
from spatialmath import SE3
import sympy as sp
import numpy as np
import matplotlib.pyplot as plt

##### FUNCTIONS: ######

## checks to see if joint angles are within a robots workspace. 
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
            print("Target point is outside of Robot's reach: Angle/Distance ->", angle, "is outside limits", limit[0], "and", limit[1])
            return False  # Joint angle is outside limits, return False

    return True  # All joint angles are within limits, return True

## Prints and/or plots the trajectory functions/graphs. Takes a list of coefficients which can be either cubic or quintic which is defined by order.
def print_plot_trajectory(list_of_coeffs, tf, order='cubic', plot=True, return_type='functions'):
    '''
    order is either 'cubic' or 'quintic'. defaults to 'cubic'

    plot can be toggled true/false

    return_type can be 'functions' for all functions, or 'list_trajectories' for just the joint angle function.
    return_type defaults to 'functions'
    '''
    t = sp.symbols('t')
    index = 0
    plot1 = [None]*6
    plot2 = [None]*6
    plot3 = [None]*6
    plot4 = [None]*6
    list_polynomial_trajectories = [None]*6
    for coeff in list_of_coeffs:
        # for each polynomial function:
        if order == "cubic":
            polynomial_trajectory = coeff[0] + coeff[1]*t + coeff[2]*t**2 + coeff[3]*t**3 
        elif order == "quintic":
            polynomial_trajectory = coeff[0] + coeff[1]*t + coeff[2]*t**2 + coeff[3]*t**3 + coeff[4]*t**4 + coeff[5]*t**5
        polynomial_velocity = sp.diff(polynomial_trajectory, t)
        polynomial_acceleration = sp.diff(polynomial_velocity, t)
        polynomial_jerk = sp.diff(polynomial_acceleration, t)

        if return_type == 'functions':
            print("\n\nJoint Q" + str(index + 1) + ":")
            print("\nJoint Angle: ")
            sp.print_latex(polynomial_trajectory)
        plot1[index] = sp.plot(polynomial_trajectory, (t, 0, tf), ylabel='Theta (radians -->R)\n(metres -->P)', show=False, title='Position', line_color='fuchsia')

        if return_type == 'functions':
            print("\nJoint Velocity: ")
            sp.print_latex(polynomial_velocity)
        plot2[index] = sp.plot(polynomial_velocity, (t, 0, tf), ylabel='Theta Dot', show=False, title='Velocity', line_color='turquoise')

        if return_type == 'functions':
            print("\nJoint Acceleration: ")
            sp.print_latex(polynomial_acceleration)
        plot3[index] = sp.plot(polynomial_acceleration, (t, 0, tf), ylabel='Theta Double Dot', show=False, title='Acceleration', line_color='mediumslateblue')

        if return_type == 'functions':
            print("\nJoint Jerk: ")
            sp.print_latex(polynomial_jerk)
        plot4[index] = sp.plot(polynomial_jerk, (t, 0, tf), ylabel='Theta Triple Dot', show=False, title='Jerk', line_color='cornflowerblue')
        
        list_polynomial_trajectories[index] = polynomial_trajectory
        index += 1

    if plot == True:
        sp.plotting.PlotGrid(4, 6, plot1[0], plot1[1], plot1[2], plot1[3], plot1[4], plot1[5], plot2[0], plot2[1], plot2[2], plot2[3], plot2[4], plot2[5], plot3[0], plot3[1], plot3[2], plot3[3], plot3[4], plot3[5], plot4[0], plot4[1], plot4[2], plot4[3], plot4[4], plot4[5])
    if return_type == 'list_trajectories':
        return(list_polynomial_trajectories)


## The following function finds the 'a' coefficients for cubic functions (for each value in start_joint_positions and its corresponding value in end_joint_positions).
## A list (of lists) of coefficients is created for each trajectory function and returned
def cubic_polynomial_trajectory(start_joint_positions, end_joint_positions, tf, via_point_vel=None):
    '''include the via point velocity (via_point_vel) to manually set a1. defaults to None'''
    list_of_coeffs = []
    t = sp.symbols('t')
    for i in range(6):
        theta_0 = start_joint_positions[i]
        theta_f = end_joint_positions[i]
        a0 = theta_0
        a1 = sp.diff(theta_0, t)
        a2 = (3 / tf**2) * (theta_f - theta_0)
        a3 = (-2 / tf**3) * (theta_f - theta_0)
        if via_point_vel != None and i == 0:
            a1 = via_point_vel
        coeff = [a0, a1, a2, a3]
        # print("coefficients: ",coeff) # testing
        list_of_coeffs.append(coeff)
    # print(theta_0, theta_f) # testing
    return(np.float16(list_of_coeffs))


## The following function finds the 'a' coefficients for quintic functions (for each value in start_joint_positions and its corresponding value in end_joint_positions)
## A list (of lists) of coefficients is created for each trajectory function and returned
def quintic_polynomial_trajectory(start_joint_positions, end_joint_positions, tf):
    list_of_coeffs = []
    t = sp.symbols('t')
    for i in range(6):
        theta_0 = start_joint_positions[i]
        theta_f = end_joint_positions[i]
        a0 = theta_0
        a1 = sp.diff(theta_0, t)
        a2 = sp.diff(sp.diff(theta_0, t), t) / 2
        a3 = (1 / 2 * tf**3) * (20 * theta_f - 20 * theta_0 - (8 * sp.diff(theta_f, t) + 12 * sp.diff(theta_0, t)) * tf - (3 * sp.diff(sp.diff(theta_0, t), t) - sp.diff(sp.diff(theta_f, t), t)) * tf**2)
        a4 = (1 / 2 * tf**4) * (30 * theta_0 - 30 * theta_f + (14 * sp.diff(theta_f, t) + 16 * sp.diff(theta_0, t)) * tf + (3 * sp.diff(sp.diff(theta_0, t), t) - 2 * sp.diff(sp.diff(theta_f, t), t)) * tf**2)
        a5 = (1 / 2 * tf**5) * (12 * theta_f - 12 * theta_0 - (6 * sp.diff(theta_f, t) + 6 * sp.diff(theta_0, t)) * tf - (sp.diff(sp.diff(theta_0, t), t) - sp.diff(sp.diff(theta_f, t), t)) * tf**2)
        coeff = [a0, a1, a2, a3, a4, a5]
        # print("coefficients: ",coeff) # testing
        list_of_coeffs.append(coeff)
    # print(theta_0, theta_f) # testing
    return(np.float16(list_of_coeffs))

## Symbolic representation for analytical solution:
## The following function generates a transformation matrix for each robot joint and returns them in a list. It can be used symbolically or analytically
## The function can also be used to compute the Foward kinematics of the robot (from base to tool) by multiplying each chronological matrix in this list
def create_joint_transformations(DH, return_type='FK'):
    '''
    DH values can either be numerical or analytical.
    Ensure DH Table is in d, a, alpha, theta order.

    return_type specifies whether the function returns the forward kinematics T matrix (the Base to Tool T Matrix), or the list of the T matrices for every joint
    return_type can either be 'FK' or 'list_T_matrices'. default is 'FK'
    '''
    s = sp.sin
    c = sp.cos
    T_Matrix_List = [] # List of all T matrices in 
    for i in range(8): # including Base and Tool
        # Define symbolic variables for each row of DH table
        d = DH[i][0]
        a = DH[i][1]
        alpha = DH[i][2]
        theta = DH[i][3]
        T = sp.Matrix([[c(theta)         , -s(theta)         ,  0       ,  a         ],
                        [s(theta)*c(alpha),  c(theta)*c(alpha), -s(alpha), -s(alpha)*d],
                        [s(theta)*s(alpha),  c(theta)*s(alpha),  c(alpha),  c(alpha)*d],
                        [0                ,  0                ,  0       ,  1         ]])
        T_Matrix_List.append(T)
    FK_T_Matrix = T_Matrix_List[0] * T_Matrix_List[1] * T_Matrix_List[2] * T_Matrix_List[3] * T_Matrix_List[4] * T_Matrix_List[5] * T_Matrix_List[6] * T_Matrix_List[7]
    if return_type == 'list_T_matrices':
        return T_Matrix_List
    elif return_type == 'FK':
        return FK_T_Matrix # from base to end effector/tool

#~~~~~~~~~~~~~~ end of functions ~~~~~~~~~~~~~~#


print("\n\n#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~# STEP 1 #~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#\n")

# DH Table parameters:
# link twists (alpha.i-1):
Twist3 = np.radians(90)
Twist5 = np.radians(90)

# Link Lengths:
L0 = 0.1
L1 = 0.2
L2 = 0.3
L3 = 0.3
L4 = 0.1
L5 = 0.05

# initial joint angles:
Theta1 = np.radians(0) #R
D2 = 0.5               #P
D3 = 0                 #P
Theta4 = np.radians(0) #R
Theta5 = np.radians(0) #R
Theta6 = np.radians(0) #R

# NOTE: robotics toolbox has DH table headers in order: d, a==Ln, alpha, offset.
# NOTE: our provided table is in order: alpha, a==Ln, d, offset (so we must rearrange)

# robotics toolbox is defined (all variables in this table are capitalised)
# Create the DH table following rtb standard
DH_Table = [ # d, a, alpha, theta
[L0, 0,  0,       0           ],   # base
[0,  0,  0,       Theta1, 'q1'],   # revolute joint
[D2, 0,  0,       0,      'q2'],   # prismatic joint
[D3, 0,  Twist3,  0,      'q3'],   # prismatic joint
[L1, 0,  0,       Theta4, 'q4'],   # revolute joint
[L5, L2, 0,       Theta5, 'q5'],   # revolute joint
[L3, 0,  Twist5,  Theta6, 'q6'],   # revolute joint
[L4, 0,  0,       0           ]    # tool
]
# DH_Table = [ # original DH table
# [0,      0,  L0, 0     ],
# [0,      0,  0,  Theta1],
# [0,      0,  D2, 0     ],   # prismatic joint
# [Twist3, 0,  D3, 0     ],   # prismatic joint
# [0,      0,  L1, Theta4],
# [Twist5, L2, L5, Theta5],
# [0,      0,  L3, Theta6],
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

# Create a custom 6-link planar robot (SerialLink is deprecated, use DHRobot instead)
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
gravity = np.array([0, 0, 9.81]),
name='RPPRRR Manipulator - F229645')

# TODO: May not work!
(robot.base).r = np.array(np.transpose([0, 0, 0.05])) # COM wrt joint angle
(robot.base).m = np.array(6.16) # Mass in kg
(robot.base).I = np.array(B_inertia) # inertia tensor

print(robot)

J1 = 0
J2 = D2
J3 = D3
J4 = 0
J5 = 0
J6 = 0

init_joint_angles = [J1, J2, J3, J4, J5, J6]
# robot.plot(init_joint_angles,block=True)  # ROBOT VISUALISATION

# Compute the forward kinematics for the given joint angles
print('The forward Kinematics Transformation Matrix Solution from the base to the End Effector T_Base^Tool :')
Transformation_Matrix = robot.fkine(init_joint_angles)
print(Transformation_Matrix)



print("\n\n#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~# STEP 2 #~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#\n") 

# to access just the solution for IK, use .q (e.g. joint_angles.q)

# Define Base-Tool Translation matrices for target points to be reached:
desired_pose_T1 = np.array([ #This is the FK T Matrix, except 0.3 is now negative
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
print("Checking T1 feasibility...")
if is_feasible(robot, joint_angles_T1.q) == True:
    print("Pose is feasible!\nThe Inverse Kinematics Solution of T1 is: ", joint_angles_T1) # is successful
    print("IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T1.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees
else:
    print("Pose is not feasible!\nClosest solution is: ", joint_angles_T1) # is unsuccessful
    print("Closest IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T1.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees


# T2
# Check feasibility of T2
print("Checking T2 feasibility...")
if is_feasible(robot, joint_angles_T2.q) == True:
    print("Pose is feasible!\nThe Inverse Kinematics Solution of T1 is: ", joint_angles_T2.q) # is successful
    print("IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T2.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees
else:
    print("Pose is not feasible!\nClosest solution is: ", joint_angles_T2) # is unsuccessful
    print("Closest IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T2.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees

# T3
# Check feasibility of T3
print("Checking T3 feasibility...")
if is_feasible(robot, joint_angles_T3.q) == True:
    print("Pose is feasible!\nThe Inverse Kinematics Solution of T1 is: ", joint_angles_T3) # is successful
    print("IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T3.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees
else:
    print("Pose is not feasible!\nClosest solution is: ", joint_angles_T3) # is unsuccessful
    print("Closest IK Solution in Degrees: q=", np.round(np.degrees(joint_angles_T3.q[:])), "\n") # print our robotics joint angles (found by inverse kinematics) in degrees

# evaluation of error between desired position and actual position of end effector.
# print("Error between desired and actual position of end effector: ", np.linalg.norm(Transformation_Matrix - robot.fkine(pose)))


## Symbolic representation for analytical solution:
l0, l1, l2, l3, l4, l5 = sp.symbols('l0, l1, l2, l3, l4, l5')
theta1, d2, d3, theta4, theta5, theta6 = sp.symbols('θ1, d2, d3, θ4, θ5, θ6')

symbolic_DH_Table = [ # d, a, alpha, theta
[l0, 0,  0,       0,      'b' ],   # base
[0,  0,  0,       theta1, 'q1'],   # revolute joint
[d2, 0,  0,       0,      'q2'],   # prismatic joint
[d3, 0,  Twist3,  0,      'q3'],   # prismatic joint
[l1, 0,  0,       theta4, 'q4'],   # revolute joint
[l5, l2, 0,       theta5, 'q5'],   # revolute joint
[l3, 0,  Twist5,  theta6, 'q6'],   # revolute joint
[l4, 0,  0,       0,      't' ]    # tool
]

# check that the below function generates the correct FK Matrix by comparing it to the RTB FK Matrix
FK_T_Matrix = create_joint_transformations(DH_Table, 'FK')
print("Compare the following FK matrix with the Robotics Toolbox equivalent below to ensure FK has been computed correctly:\n",FK_T_Matrix)
print(Transformation_Matrix)

# create the symbolic FK T Matrix
symbolic_FK_T_Matrix = create_joint_transformations(symbolic_DH_Table, 'FK')
print("If the above match, the symbolic FK Transformation Matrix is therefore:\n",symbolic_FK_T_Matrix," ---> (as it is computed using the same function)\n")
# substitute link length (L) values into symbolic FK T Matrix
symbolic_FK_T_Matrix = symbolic_FK_T_Matrix.subs({l0: L0, l1: L1, l2: L2, l3: L3, l4: L4, l5: L5})
# print(symbolic_FK_T_Matrix[15]) # sp matrix is list and goes from variable 0 to 15, left to right across the T matrix


## Now find the symbolic IK T Matrix
# symbolic_IK_T_Matrix = (symbolic_FK_T_Matrix).inv() # THIS IS INCREDIBLY COMPUTATIONALLY EXPENSIVE. Alternative is to use the known inverse of a T Matrix
symbolic_FK_R_Matrix = sp.Matrix([
    [symbolic_FK_T_Matrix[0], symbolic_FK_T_Matrix[1], symbolic_FK_T_Matrix[2]],
    [symbolic_FK_T_Matrix[4], symbolic_FK_T_Matrix[5], symbolic_FK_T_Matrix[6]],
    [symbolic_FK_T_Matrix[8], symbolic_FK_T_Matrix[9], symbolic_FK_T_Matrix[10]]])

# take transpose of the rotation matrix to get IK R Matrix
symbolic_IK_R_Matrix = symbolic_FK_R_Matrix.transpose()
# multiply (the negative of) this rotation by the position vector in the symbolic FK T Matrix to get the IK position vector
symbolic_IK_P_Vector = -symbolic_IK_R_Matrix * sp.Matrix([[symbolic_FK_T_Matrix[3]], [symbolic_FK_T_Matrix[7]], [symbolic_FK_T_Matrix[11]]])
# Use these to find the symbolic IK T Matrix (which is the inverse of the symbolic FK T Matrix)
symbolic_IK_T_Matrix = sp.Matrix([
    [symbolic_IK_R_Matrix[0], symbolic_IK_R_Matrix[1], symbolic_IK_R_Matrix[2], symbolic_IK_P_Vector[0]],
    [symbolic_IK_R_Matrix[3], symbolic_IK_R_Matrix[4], symbolic_IK_R_Matrix[5], symbolic_IK_P_Vector[1]],
    [symbolic_IK_R_Matrix[6], symbolic_IK_R_Matrix[7], symbolic_IK_R_Matrix[8], symbolic_IK_P_Vector[2]],
    [0,                       0,                       0,                       1                      ]])
# And so, the symbolic inverse kinematics transformation matrix is:
print("\nThe symbolic IK Transformation Matrix:\n", symbolic_IK_T_Matrix)

# Using this symbolic IK T Matrix we can find all possible solutions for the joint angles for a desired pose

## create equations for symbolic IK
IK_eq_X = symbolic_FK_T_Matrix[0, 3] - desired_pose_T1[0, 3]
IK_eq_Y = symbolic_FK_T_Matrix[1, 3] - desired_pose_T1[1, 3]
IK_eq_Z = symbolic_FK_T_Matrix[2, 3] - desired_pose_T1[2, 3]

## solve for IK equations:
# solutions = sp.solve([[IK_eq_X], [IK_eq_Y], [IK_eq_Z]], [theta1, d2, d3, theta4, theta5, theta6]) # THIS IS INCREDIBLY COMPUTATIONALLY EXPENSIVE. Should generate the solutions for each variable which are then printed using the below code
## return all possible solutions:
# print("\nAll possible solutions:")
# for solution in solutions:
#     print("Joint Angles: ", solution)

# Unable to find workaround for expensive computation before coursework deadline.

print("\n\n#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~# STEP 3 #~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#\n")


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
# BtoT_Tf = np.array([ # THIS HAS BEEN CHANGED
#     [0.6791, -0.6403,  0.359,  -0.4475],
#     [-0.6403, 0.2775, -0.7162, -0.335 ],
#     [0.359,   0.7162,  0.5985,  0.599 ],
#     [0,       0,       0,       1     ]])
BtoT_Tf = np.array([ 
    [0.5,    -0.866, 0,  -0.1475],
    [-0.866, -0.5,   0, -0.235  ],
    [0,       0,    -1,  0.399  ],
    [0,       0,     0,  1      ]])

# Calculate the Jacobian matrix
W_jacobian = np.float16(robot.jacob0(pose_vector)) #manipulator jacobian in world frame
EE_jacobian = np.float16(robot.jacobe(pose_vector)) #manipulator jacobian in end-effector frame
print("\nJacobian Matrix (in world frame):\n", W_jacobian)
print("\nEE JACOBIAN:\n", EE_jacobian)

# Compute the Cartesian velocities
cartesian_velocities = W_jacobian @ joint_velocity_vector # (or: np.dot(jacobian, joint_velocity_vector))
print("\nCartesian Velocities:\n", cartesian_velocities.T)
# The above velocities matrix contains both linear and angular velocities, so let's split them up:
print("\nEnd Effector Linear Velocity [X, Y, Z]:\n", cartesian_velocities[:3].T)
print("\nEnd Effector Angular Velocities [Wx, Wy, Wz]:\n", cartesian_velocities[3:].T)

# Determine Static Force and Torque
# Use the equation τ=J^T⋅F to determine the static force and torque at each joint due to the payload at end effector.
# τ = vector of joint torques, J^T = transpose of the Jacobian matrix, F = force vector in Cartesian space.

new_desired_pose = robot.ikine_LM(BtoT_Tf, joint_limits=True) # IK of Tool to base Tf
new_jacobian = robot.jacobe(new_desired_pose.q) # Jacobian in EE because wrench is in EE

# find payload torque
g = 9.81  # gravity in m/s^2
mass = 0.2 # mass load in Kg
wrench_EE = np.array([0, 0, -mass*g, 0, 0, 0]).T # wrench vector applied at EE
force_torque = np.float16(robot.pay(wrench_EE, new_desired_pose, new_jacobian, frame=1)) #frame=1 for EE
print("\nForce/Torque:\n", force_torque) # First 3 force, last 3 torque
print("\nForce:\n", force_torque[:3].T)
print("\nTorque:\n", force_torque[3:].T)


print("\n\n#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~# STEP 4 #~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#\n")

# current = when emergency stop button is pressed
current_pose_vector = np.array([
                        [np.radians(45)], 
                        [0.5           ], 
                        [0.09          ], 
                        [np.radians(90)], 
                        [np.radians(45)], 
                        [np.radians(90)]])

current_joint_velocity_vector = np.array([
                        [np.radians(-35)], 
                        [0.1            ], 
                        [-0.01          ], 
                        [np.radians(-60)], 
                        [np.radians(50) ], 
                        [np.radians(40)]])

N_max_velocity = np.array([ # Currently not in use!
                        [np.radians(-90)],
                        [-0.9           ],
                        [-0.65          ],
                        [np.radians(-60)],
                        [np.radians(-60)],
                        [np.radians(-60)]])

max_torque_force = np.array([
                        [100],
                        [80 ],
                        [80 ],
                        [40 ],
                        [20 ],
                        [10 ]])

#accel takess in new torque! - the max negative torgue. accel goes into rne
# gravity - might be wrench_EE or 
acceleration = robot.accel(q=current_pose_vector.T, qd=current_joint_velocity_vector.T, torque=max_torque_force.T)
print("\nAcceleration:\n",acceleration)
# joint torque to achieve specific robot position: (using rne to calculate Inverse dynamics using recursive Newton-Euler)
tau = np.float16(robot.rne(q=current_pose_vector.T, qd=current_joint_velocity_vector.T, qdd=acceleration, fext=wrench_EE))
print("\nJoint torque/forces when applying maximum negative torque when an emergency occurs:\n", tau)


print("\n\n#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~# STEP 5 #~~~~~~~~~~~~~~~~~~#")
print(    "#~~~~~~~~~~~~~~~~~~##########~~~~~~~~~~~~~~~~~~#\n")

print("\n#~~~~~~~~~~~~ a) Cubic Polynomial: ~~~~~~~~~~~~#\n")
start_joints_cubic = [np.radians(100), 0.1, 0.05, np.radians(100), np.radians(100), np.radians(100)]
finish_joints_cubic = [np.radians(20), 0.5, 0.1, np.radians(20), np.radians(20), np.radians(20)]
list_of_cubic_coeffs = cubic_polynomial_trajectory(start_joints_cubic, finish_joints_cubic, 1)
print_plot_trajectory(list_of_cubic_coeffs, 1, 'cubic')  # Toggle


print("\n\n#~~~~~~~~~~~~ b) Quintic Polynomial: ~~~~~~~~~~~~#\n")

start_joints_quintic = [np.radians(100), 0.1, 0.05, np.radians(100), np.radians(100), np.radians(100)]
finish_joints_quintic = [np.radians(20), 0.5, 0.1, np.radians(20), np.radians(20), np.radians(20)]
list_of_quintic_coeffs = quintic_polynomial_trajectory(start_joints_quintic, finish_joints_quintic, 1)
print_plot_trajectory(list_of_quintic_coeffs, 1, 'quintic') # Toggle


print("\n\n#~~~~~~~~~~~~ c) Two cubic polynomials with via point: ~~~~~~~~~~~~#\n")

tf = 2 # t1 = t2 = 1 (relative time steps, so tf = 2)
t_via = 1
start_joints_2CubicWithVia = [np.radians(100), 0.05, 0.05, np.radians(100), np.radians(100), np.radians(100)]
via_point = [np.radians(60), 0.075, 0.075, np.radians(60), np.radians(60), np.radians(60)]
finish_joints_2CubicWithVia = [np.radians(20), 0.1, 0.1, np.radians(20), np.radians(20), np.radians(20)]

theta_dot_StoV = (np.radians(60) - np.radians(100)) / t_via # start to via
theta_dot_VtoF = (np.radians(20) - np.radians(60)) / tf - t_via # via to finish
velocity_at_via = (theta_dot_StoV + theta_dot_VtoF)/2 # gives heuristic (the average)

poly_coeff_list_StoV = cubic_polynomial_trajectory(start_joints_2CubicWithVia, via_point, 1) # 6 sets of a coefficients (a0, a1, a2, a3)
poly_coeff_list_VtoF = cubic_polynomial_trajectory(via_point, finish_joints_2CubicWithVia, 1, velocity_at_via) # 6 sets of a coefficients (a0, a1, a2, a3)
print("\nLIST OF CUBIC COEFFS",poly_coeff_list_StoV, "\n\n",poly_coeff_list_VtoF)

# create a list of a coefficients from start to via point, and from via point to finish
t = sp.symbols('t')
first_cubic_function = print_plot_trajectory(poly_coeff_list_StoV, 1, 'cubic', False, 'list_trajectories')
second_cubic_function = print_plot_trajectory(poly_coeff_list_VtoF, 1, 'cubic', False, 'list_trajectories')
# combine_functions = []
# for i in range(6):
#     combine_functions.append(sp.Piecewise((first_cubic_function[i], t <= t_via), (second_cubic_function[i], t_via < t <= 2)))

#### QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ
# match accel to accel and vel to vel at the via point
position_first_via = [poly.subs(t, t_via) for poly in first_cubic_function] # substitute symbol t with value for t_via for each t in the first cubic function
position_second_via = [poly.subs(t, 2) for poly in second_cubic_function] # substitute symbol t with value for t_via for each t in the second cubic function
  
velocity_first_via = [sp.diff(poly, t).subs(t, t_via) for poly in first_cubic_function] 
velocity_second_via = [sp.diff(poly, t).subs(t, t_via) for poly in second_cubic_function]

# Print or use the results
print("Velocity at the via point (First Segment):", velocity_first_via)
print("Velocity at the via point (Second Segment):", velocity_second_via)

acceleration_first_via = [sp.diff(poly, t, 2).subs(t, t_via) for poly in first_cubic_function]
acceleration_second_via = [sp.diff(poly, t, 2).subs(t, t_via) for poly in second_cubic_function]

# Print or use the results
print("Acceleration at the via point (First Segment):", acceleration_first_via)
print("Acceleration at the via point (Second Segment):", acceleration_second_via)
### QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ

# Calculate velocity and acceleration at the via point
velocity_first = [sp.diff(poly, t).subs(t, t_via) for poly in first_cubic_function]
acceleration_first = [sp.diff(poly, t, 2).subs(t, t_via) for poly in first_cubic_function]

velocity_second = [sp.diff(poly, t).subs(t, t_via) for poly in second_cubic_function]
acceleration_second = [sp.diff(poly, t, 2).subs(t, t_via) for poly in second_cubic_function]

# Print or use the velocity and acceleration
print("Velocity at the via point (First Segment):", velocity_first)
print("Acceleration at the via point (First Segment):", acceleration_first)

print("Velocity at the via point (Second Segment):", velocity_second)
print("Acceleration at the via point (Second Segment):", acceleration_second)

### QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ
                          
print("\n\n#~~~~~~~~~~~~ d) Linear interpolation in Cartesian Space: ~~~~~~~~~~~~#\n")

# Create the time vector:
time = 3
tb = 0.5 # blend time
total_time = time + tb * 2
time_vector = np.linspace(0, total_time, 30)  ## TODO: CHANGE THIS

T1 = np.array([ #The current pose of EE
    [-0.7071, 0, 0.7071, 0.0061],
    [ 0.7071, 0, 0.7071, 0.2596],
    [ 0,      1, 0,      0.1   ],
    [ 0,      0, 0,      1     ]])

T2 = np.array([ #The new pose of EE
    [-0.7071, 0, 0.7071, 0.1061],
    [ 0.7071, 0, 0.7071, 0.3596],
    [ 0,      1, 0,      0.2   ],
    [ 0,      0, 0,      1     ]])

# IK to get joint angles from transformation matrices
current_joint_angles = robot.ikine_LM(T1).q
desired_joint_angles = robot.ikine_LM(T2).q
# TODO: CONTINOUS, SO IK EVERY POINT - find IK function which you apply at each point SEE END OF TrAJECTORY SLIDES (PERHAPS SEE ctraj()?)
print("Current joint angles: ", current_joint_angles, "\nDesired joint angles: ", desired_joint_angles)

# Find Joint space trajectory
robot_joint_trajectory=robot.jtraj(T1, T2, time_vector)
print("Robot Joint Trajectory over N@@ seconds: \n", robot_joint_trajectory)

for q in robot_joint_trajectory.q:
    trajectory_T_matrix = robot.fkine(q) # this derives T matrix from IK of joint angle
    # print("\nJoint angles: ", q, "\nTrajectory Transformation Matrix: \n", trajectory_T_matrix, "\n")

joint_velocity = robot_joint_trajectory.qd
joint_acceleration = robot_joint_trajectory.qdd

robot_joint_trajectory.plot(block=False)
plt.suptitle('Linear Interpolation in Cartesian Space, N=30')
plt.show() # toggle


# Find Cartesian space trajectory:
# trajectory=rtb.ctraj(T1,T2, 2) 
# robot_cartesian_trajectory = rtb.ctraj(T1, T2, 20) 
# robot_cartesian_trajectory.plot(block=False)
# plt.suptitle('Trajectory Plot in Catesian Space, N=@@')
# plt.show()

tg = rtb.ctraj(robot.fkine(current_joint_angles), robot.fkine(desired_joint_angles), 20)
tg.plot(block=True)

# robot.plot(current_joint_angles,block=True)
# robot.plot(desired_joint_angles,block=True)



#~~~~~~~~~~~~~~~~~~~ REFERENCES ~~~~~~~~~~~~~~~~~~~#