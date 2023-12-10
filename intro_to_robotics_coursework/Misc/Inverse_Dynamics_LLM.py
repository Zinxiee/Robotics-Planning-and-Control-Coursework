import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3
import sympy as sp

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

mass = 0.2  # Mass of the load

puma = rtb.models.DH.Puma560()

current_pose_vector = np.array([
                        [np.radians(45)], 
                        [0.5           ], 
                        [0.09          ], 
                        [np.radians(90)], 
                        [np.radians(45)], 
                        [np.radians(90)]])
# M = robot.inertia(current_pose_vector)

current_joint_velocity_vector = np.array([
                        [np.radians(-35)], 
                        [0.1            ], 
                        [-0.01          ], 
                        [np.radians(-60)], 
                        [np.radians(50) ], 
                        [np.radians(40)]])
max_torque_force = np.array([
                        [100],
                        [80 ],
                        [80 ],
                        [40 ],
                        [20 ],
                        [10 ]])
N_max_velocity = np.array([
                        [np.radians(-90)],
                        [-0.9           ],
                        [-0.65          ],
                        [np.radians(-60)],
                        [np.radians(-60)],
                        [np.radians(-60)]])

g = np.array([0.0, 0.0, -9.81*mass, 0.0, 0.0, 0.0]) #gravity_vector

qdot = current_joint_velocity_vector  # Joint velocities from the emergency stop

tau = robot.rne(current_pose_vector, qdot, g)

for i in range(6):
    tau[i] = np.minimum(tau[i], max_torque_force[i])

# f = robot.rne_forces(current_pose_vector, qdot, g, tau)

# for i in range(6):
#     if np.abs(f[i]) > max_torque_force[i]:
#         raise Exception("Joint force limit exceeded")

print("Joint torques:", tau)
# print("Joint forces:", f)
