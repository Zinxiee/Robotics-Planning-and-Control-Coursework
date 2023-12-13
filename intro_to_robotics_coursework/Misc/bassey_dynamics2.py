'''Write a Python program using the SymPy or NumPy library to compute the required maximum 
negative torques for decelerating a 3-DoF robot's joints. This computation should consider the given 
dynamic positions and velocities, gravity as well as an end-effector point mass of 1.6641 kg. The 
robot's given torque limits for each joint are [+/-50, +/-20, +/-20] Nm, Joint positions: [60, -20,-20] deg, 
Joint velocities: [30, 40, 0] rad/s2 , Center of Mass for L1, L2 and L3 : [0.25,0,0] and Link Lengths 
L1=L2=L3=0.5 respectively. 
• The Inertia Mass Matrix for L1,L2 and L3 =
1.1649 0 0.4840
0 2.0804 0
0.4840 0 1.9102'''

import numpy as np
import sympy as sy
from sympy import Matrix
# Define the DH parameters in symbolic format
theta1 = sy.symbols('theta1') #This assigns the symbol theta1 i.e the first joint angle as a variable
theta2 = sy.symbols('theta2') #This assigns the symbol theta2(second joint angle) as a variable
theta3 = sy.symbols('theta3') 
L0=sy.symbols('L0') #Base Link which we could later set to zerosince the first joint's reference xyz plane coincides with the workspace
L1=sy.symbols('L1') #Robots first Link length
L2=sy.symbols('L2')
L3=sy.symbols('L3')
# The DH Table is as follows:
DH = sy.Matrix([[L0, 0, 0, theta1],
[L1, 0, 0, theta2],
[L2, 0, 0, theta3],
[L3, 0, 0, 0]])
# Perform the forward kinematics operation by multiplying the Transformation matrices T0_1, T1_2, T2_3
T0_1 = sy.Matrix([[sy.cos(DH[0, 3]), -sy.sin(DH[0, 3]), 0, DH[0, 0]],
[sy.sin(DH[0, 3]), sy.cos(DH[0, 3]), 0, 0],
[0, 0, 1, 0],
[0, 0, 0, 1]])
T1_2 = sy.Matrix([[sy.cos(DH[1, 3]), -sy.sin(DH[1, 3]), 0, DH[1, 0]],
[sy.sin(DH[1, 3]), sy.cos(DH[1, 3]), 0, 0],
[0, 0, 1, 0],
[0, 0, 0, 1]])
T2_3 = sy.Matrix([[sy.cos(DH[2, 3]), -sy.sin(DH[2, 3]), 0, DH[2, 0]],
[sy.sin(DH[2, 3]), sy.cos(DH[2, 3]), 0, 0],
[0, 0, 1, 0],
[0, 0, 0, 1]])
T3_4 = sy.Matrix([[sy.cos(DH[3, 3]), -sy.sin(DH[3, 3]), 0, DH[3, 0]],
[sy.sin(DH[3, 3]), sy.cos(DH[3, 3]), 0, 0],
[0, 0, 1, 0],
[0, 0, 0, 1]])

#The Transformation matrix from the Base to the End Effector of the Robot
T0_2 = T0_1*T1_2#*T2_3 
T0_4 = sy.simplify(T0_1*T1_2*T2_3*T3_4)
print(T0_4)
R2_3=T2_3[:3,:3]
R1_2=T1_2[:3,:3]
sy.pprint(T2_3)
print('\n Rotation R2_3',T2_3[:3,:3])
g = 9.81 # m/sec^2
m = 0.1 # kg
F3_3 = np.array([[0],[-m*g],[0]]) #Force
N3_3=np.array([[0],[0],[0]]) #moment
def dynamic_acc_revolute(T, omega, theta_i_dot, omega_dot, theta_i_2dot, v_dot, PC, m, I):
    R = T[:3,:3]
    P = T[:3,3]
    # velocity
    omega_new = R.transpose() @ omega + np.matrix([0,0,theta_i_dot]).reshape(3,1)
    # v_new = R.transpose() @ (v + omega.cross(P))
    # acceleration
    omega_dot_new = R.transpose() @ (omega_dot + np.transpose(np.cross(omega.transpose(),np.matrix([0,0,theta_i_dot]))) ) + np.matrix([[0],[0],[theta_i_2dot]])
    v_dot_new = R.transpose() @ (np.transpose(np.cross(omega_dot.transpose(),P.transpose())) + np.transpose(np.cross(omega.transpose(),np.cross(omega.transpose(),P.transpose())))+v_dot)
    # Adjusting for gravity
    # Gravity is added here as it affects the linear acceleration with this line but remember to set it as an input in this function
    ##gravity_vector = np.matrix([[0], [-g], [0]])
    #v_dot +=gravity_vector
    v_centre_dot_new = np.cross(omega_dot_new.transpose(), PC.transpose()) + np.cross(omega_new.transpose(),np.cross(omega_new.transpose(),PC.transpose())) + v_dot_new.transpose()
    v_centre_dot_new = v_centre_dot_new.transpose()
    # force action to the centre of mass 
    F_new = m * v_centre_dot_new

    # torque action to the centre of mass 
    N_new = I @ omega_dot_new + np.transpose(np.cross(omega_new.transpose(),np.transpose(I@omega_new))) 
    return omega_new, omega_dot_new, v_dot_new, v_centre_dot_new, F_new, N_new
# function for computing Moment, Torque Forces ...
def dynamic_force(N, F, T, n, f, PC):
    R = T[:3,:3]
    P = T[:3,3]
    # link torque
    n = N + R@n + np.transpose(np.cross(PC.transpose(),F.transpose()) + np.cross(P.transpose(),np.transpose(R@f)))
    # link force
    f = R @ f + F
    tau = n.transpose() * np.matrix([[0],[0],[1]])
    return f, n, tau
deg=np.pi/180
# constant speed
theta1_dot = 30*deg # rads/sec
theta2_dot = 20*deg # rads/sec
theta3_dot = 20*deg # rads/sec
# emergency stop
theta1_dot = 20*deg # rad/s
theta2_dot = 20*deg # rad/s
theta2_dot = 20*deg # rad/s
m1 = 5.4508 # kg
m2 = 1.6641 # kg
m3 = 1.6641 # kg
PC1_1 = np.array([ [0.25], [0], [0]]) #Center of Mass Link 1
PC2_2 = np.array([ [0.25], [0], [0]]) #Center of Mass Link 2
PC3_3 = np.array([ [0.25], [0], [0]]) #Center of Mass Link 2
I_C1_1 =I_C2_2=I_C3_3= np.matrix([[ 1.1649, 0, 0.4840],
[ 0, 2.0804, 0],
[ 0.4840, 0, 1.9102]]) #Inertia Mass for Link 1 and 2

# maximum force/torque
t1_max, t2_max, t3_max = 50, 20, 20
# acceleration
theta1_2dot = -t1_max/I_C1_1[2,2] # m/sec^2
theta2_2dot = -t2_max/I_C2_2[2,2] # m/sec^2
theta3_2dot = -t3_max/I_C2_2[2,2] # m/sec^2
#initialised Abgular Acceleration at Base 
omega_0_0 = np.matrix([[0],[0],[0]])
omega_dot_0_0 = np.matrix([[0],[0],[0]])
#initialised Linear Acceleration at the Base considering Force of gravity effect.
v_dot_0_0 = np.matrix([[0],[g],[0]])
#Computing 
T0_1_=T0_1 #extracts only the Transformation matrix T0_1 from the SE3 so we can perform maths operations independent of SE3
T1_2_=T1_2
T2_3_=T2_3
T3_4_=T3_4
omega_1_1, omega_dot_1_1, v_dot_1_1, v_centre_dot_1_1, F_1_1, N_1_1 = dynamic_acc_revolute(T0_1_, omega_0_0, 
theta1_dot, omega_dot_0_0, theta1_2dot, v_dot_0_0, PC1_1, m1, I_C1_1)
omega_2_2, omega_dot_2_2, v_dot_2_2, v_centre_dot_2_2, F_2_2, N_2_2 = dynamic_acc_revolute(T1_2_, omega_1_1, 
theta2_dot, omega_dot_1_1, theta2_2dot, v_dot_1_1, PC2_2, m2, I_C2_2)
omega_3_3, omega_dot_3_3, v_dot_3_3, v_centre_dot_3_3, F_3_3, N_3_3 = dynamic_acc_revolute(T2_3_, omega_2_2, 
theta3_dot, omega_dot_2_2, theta3_2dot, v_dot_2_2, PC3_3, m2, I_C3_3)
#Print out Dynamics for Joint Frame 1
print('\n Angular velocity in Joint Frame 1', omega_1_1)
print('\n Angular Acceleration in Joint Frame 1',omega_dot_1_1) 
print('\n Linear Velocity in Joint Frame 1',v_dot_1_1)
print ('\n Linear Acceleration at Center of Mass in Frame 1', v_centre_dot_1_1)
print('\n Forces at center of Mass in Frame 1',F_1_1)
print('\n Moment at the center of Mass in Frame 1',N_1_1)
#Print out the dynamics for Joint Frame 2
print('\n Angular velocity in Joint Frame 2', omega_2_2)
print('\n Angular Acceleration in Joint Frame 2',omega_dot_2_2) 
print('\n Linear Velocity in Joint Frame 2',v_dot_2_2)
print ('\n Linear Acceleration at Center of Mass in Frame 2', v_centre_dot_2_2)
print('\n Forces at center of Mass in Frame 2',F_2_2)
print('\n Moment at the center of Mass in Frame 2',N_2_2)


#Now perform iteration from End Effector to Joint 2 and the Joint 1
# Initialize the initial force and moment for the end effector
N4_4 = np.array([[0], [0], [0]]) # No initial moment
F4_4 = np.array([[0], [-m2*g], [0]]) # Gravitational force acting on the end effector
F3_3_total, N_3_3_total, Torque_Joint3 = dynamic_force(N_3_3, F_3_3, T3_4_, N4_4, F4_4, PC3_3)
# Compute the total force, moment, and torque for Joint 2
T2_3_=T2_3
F2_2_total, N_2_2_total, Torque_Joint2 = dynamic_force(N_2_2, F_2_2, T2_3_, N_3_3_total, F3_3_total, PC2_2)
# Output the results
print("\n Total Force on Joint 2:", F2_2_total)
print("\n Total Moment on Joint 2:", N_2_2_total)
# Compute the total force, moment, and torque for Joint 1
F1_1_total, N_1_1_total, Torque_Joint_1 = dynamic_force(N_1_1, F_1_1, T1_2_, N_2_2_total, F2_2_total, PC1_1)
# Output the results
print("\n Total Force on Joint 1:", F1_1_total)
print("\n Total Moment on Joint 1:", N_1_1_total)
#Require Joint Torques
print("\n Total Torque on Joint 2:", Torque_Joint2)
print("\n Total Torque on Joint 1:", Torque_Joint_1)
#substituting parameters to extract numeric value of the Joint Torques
Torque_Joint3=Torque_Joint3.subs({L0:0,L1:0.5,L2:0.5,theta1:60,theta2:-20,theta3:-20})
Torque_Joint2=Torque_Joint2.subs({L0:0,L1:0.5,L2:0.5,theta1:60,theta2:-20,theta3:-20})
Torque_Joint_1=Torque_Joint_1.subs({L0:0,L1:0.5,L2:0.5,theta1:60,theta2:-20,theta3:-20})
#Require Joint Torques
print("\n Total Torque on Joint 3:", Torque_Joint3.evalf())
print("\n Total Torque on Joint 2:", Torque_Joint2.evalf())
print("\n Total Torque on Joint 1:", Torque_Joint_1.evalf())