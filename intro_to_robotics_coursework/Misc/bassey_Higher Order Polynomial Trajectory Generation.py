import roboticstoolbox as rtb
from spatialmath import SE3
import sympy as sp
import numpy as np
import matplotlib.pyplot as plt

T0 = np.array([ #The current pose of EE
    [-0.7071, 0, 0.7071, 0.0061],
    [ 0.7071, 0, 0.7071, 0.2596],
    [ 0,      1, 0,      0.1   ],
    [ 0,      0, 0,      1     ]])

T1 = np.array([ #The new pose of EE
    [-0.7071, 0, 0.7071, 0.1061],
    [ 0.7071, 0, 0.7071, 0.3596],
    [ 0,      1, 0,      0.2   ],
    [ 0,      0, 0,      1     ]])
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
##bassey is missing segments of his code. I have tried to plug them in but I won't waste more time on it
#VARIABLES ARE MISSING
gravity = np.array([0, 0, 9.81]),
name='RPPRRR Manipulator - F229645')

# TODO: May not work!
(robot.base).r = np.array(np.transpose([0, 0, 0.05])) # COM wrt joint angle
(robot.base).m = np.array(6.16) # Mass in kg
(robot.base).I = np.array(B_inertia) # inertia tensor

# 5th (higher) order Quintic polynomial trajectory
J1_initial=np.radians(0)
J2_initial=np.radians(0)
current_joint_angles = robot.ikine_LM(T0).q
desired_joint_angles = robot.ikine_LM(T1).q
Initial_Transform_Matrix=robot.fkine(current_joint_angles) #produce the initial transform matrix corresponding to J1,2= 0 degrees
J1_final=np.radians(30)
J2_final=np.radians(50)
Number_of_Steps=10 # a larger number indicates a a much smoother velocity
Final_Transform_Matrix = robot.fkine([desired_joint_angles]) #This should be a SE3 matrix 4x4, that matches the final Joint angles
Robot_Joint_Trajectory=robot.jtraj(Initial_Transform_Matrix,Final_Transform_Matrix,10)
print(Robot_Joint_Trajectory) # This will print N number of successive Transformation matrix over N seconds

for q in Robot_Joint_Trajectory.q: # .q =joint angles .qd = velocity .qdd = Acceleration
    Trajectory_Transformation_matrix = robot.fkine(q) #Transformation Matrix derived from the IK of the Joint angles
    print(Trajectory_Transformation_matrix) # This will print the position (and orientation) for each time step t 
Joint_Velocity=Robot_Joint_Trajectory.qd
Joint_Acceleration=Robot_Joint_Trajectory.qdd
Robot_Joint_Trajectory2=robot.jtraj(Initial_Transform_Matrix,Final_Transform_Matrix,50)
Robot_Joint_Trajectory.plot(block=False) #True will print out using the Robotics toolbox, without a title
# Rename the title of the current figure using matplotlib
plt.suptitle('Higher (5th) Order Polynomial, N=10')
Robot_Joint_Trajectory2.plot(block=False) #plots the trajectory using the RTB library
# Rename the title of the current figure using matplotlib
plt.suptitle('Higher (5th) Order Polynomial, N=50')
plt.show()

for q in Robot_Joint_Trajectory.q: # .q =joint angles .qd = velocity .qdd = Acceleration
    Trajectory_Transformation_matrix = robot.fkine(q) #Transformation Matrix derived from the IK of the Joint angles
    print(Trajectory_Transformation_matrix) # This will print the position (and orientation) for each time step t 
Joint_Velocity=Robot_Joint_Trajectory.qd
Joint_Acceleration=Robot_Joint_Trajectory.qdd
Robot_Joint_Trajectory2=robot.jtraj(Initial_Transform_Matrix,Final_Transform_Matrix,50)
Robot_Joint_Trajectory.plot(block=False) #True will print out using the Robotics toolbox, without a title
# Rename the title of the current figure using matplotlib
plt.suptitle('Higher (5th) Order Polynomial, N=10')
Robot_Joint_Trajectory2.plot(block=False) #plots the trajectory using the RTB library
# Rename the title of the current figure using matplotlib
plt.suptitle('Higher (5th) Order Polynomial, N=50')
plt.show()

############### Cartesian space Trajactory plot
tg=rtb.ctraj(T0,T1, 2) 
tg=rtb.ctraj(Initial_Transform_Matrix, Final_Transform_Matrix, 10) 
tg.plot(block=False)
plt.suptitle('Trajectory Plot in Catesian Space, N=10')
plt.show()
#####For N=50s
tg=rtb.ctraj(Initial_Transform_Matrix, Final_Transform_Matrix, 50) 
tg.plot(block=False)
plt.suptitle('Trajectory Plot in Cartesian Space, N=50')
plt.show()