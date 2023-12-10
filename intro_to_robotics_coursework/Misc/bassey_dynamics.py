import spatialmath as sp
import numpy as np
# Define the DH Table parameters
theta1 = np.radians(60) # Joint angle theta1
theta2 = np.radians(-40) # Joint angle theta2
L0 = 0 # Base Link length (not used)
L1 = 0.5 # Link 1 length in meters
L2 = 0.5 # Link 2 length in meters
T0_0=sp.SE3()
T0_1=sp.SE3(L0,0,0)@sp.SE3.Rz(60,'deg')
T1_2=sp.SE3(L1,0,0)@sp.SE3.Rz(-40,'deg')
T2_3=sp.SE3(L2,0,0)@sp.SE3.Rz(0)
T0_3=T0_1@T1_2@T2_3
R0_3=T0_3.R
print('\n Transformation Matrix ',T0_3)
print('\n Rotation Matrix ',R0_3)
#Rotation Matrices
R0_0=np.array(T0_0.R)
print('\n R0_0',T0_0)
R0_1=np.array(T0_1.R)
R1_2=np.array(T1_2.R)
R2_3=np.array(T2_3.R)
R0_3=T0_3.R
#Inverse Rotation
R0_1_inv=R0_1.T
R1_2_inv=R1_2.T
R2_3_inv=R2_3.T
print('\n Rotation R0_1',R0_1)
print('\n Inverse Rotation R2_3',R2_3_inv)

#Define dynamic parameters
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
    v_dot_new = R.transpose() @ (np.transpose(np.cross(omega_dot.transpose(),P.transpose())) + np.transpose(np.cross(omega.transpose(),np.cross(omega.transpose(),P.transpose())))+ v_dot)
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
theta2_dot = 40*deg # rads/sec
#Defining Dynamic Parameters
m1 = 5.4508 # kg
m2 = 1.6641 # kg
PC1_1 = np.array([ [0.25], [0], [0]]) #Center of Mass Link 1
PC2_2 = np.array([ [0.25], [0], [0]]) #Center of Mass Link 2

I_C1_1 =I_C2_2= np.matrix([[ 1.1649, 0, 0.4840],
[ 0, 2.0804, 0],
[ 0.4840, 0, 1.9102]]) #Inertia Mass for Link 1 and 2
# maximum force/torque
t1_max, t2_max = 50, 20
# acceleration
theta1_2dot = t1_max/I_C1_1[2,2] # m/sec^2
theta2_2dot = t2_max/I_C2_2[2,2] # m/sec^2
#initialised Abgular Acceleration at Base 
omega_0_0 = np.matrix([[0],[0],[0]])
omega_dot_0_0 = np.matrix([[0],[0],[0]])
#initialised Linear Acceleration at the Base considering Force of gravity effect.
v_dot_0_0 = np.matrix([[0],[g],[0]])
#Computing 
T0_1_=T0_1.A #extracts only the Transformation matrix T0_1 from the SE3 so we can perform maths operations independent of SE3
T1_2_=T1_2.A
omega_1_1, omega_dot_1_1, v_dot_1_1, v_centre_dot_1_1, F_1_1, N_1_1 = dynamic_acc_revolute(T0_1_, omega_0_0, theta1_dot, omega_dot_0_0, theta1_2dot, 
v_dot_0_0, PC1_1, m1, I_C1_1)
omega_2_2, omega_dot_2_2, v_dot_2_2, v_centre_dot_2_2, F_2_2, N_2_2 = dynamic_acc_revolute(T1_2_, omega_1_1, theta2_dot, omega_dot_1_1, theta2_2dot, 
v_dot_1_1, PC2_2, m2, I_C2_2)
#Print out Dynamics for Joint Frame 1
print('\n Angular velocity in Joint Frame 1', omega_1_1)
print('\n Angular Acceleration in Joint Frame 1',omega_dot_1_1) 
print('\n Linear Velocity in Joint Frame 1',v_dot_1_1)

print ('\n Linear Acceleration at Center of Mass in Frame 1', v_centre_dot_1_1)
print('\n Forces at center of Mass in Frame 1',F_1_1)
print('\n Moment at the center of Mass in Frame 1',N_1_1)
#Print out the dynamics for Joint Frame 2
print('\n Angular velocity in Joint Frame 1', omega_1_1)
print('\n Angular Acceleration in Joint Frame 1',omega_dot_1_1) 
print('\n Linear Velocity in Joint Frame 1',v_dot_1_1)
print ('\n Linear Acceleration at Center of Mass in Frame 1', v_centre_dot_1_1)
print('\n Forces at center of Mass in Frame 1',F_1_1)
print('\n Moment at the center of Mass in Frame 1',N_1_1)
#Now perform iteration from End Effector to Joint 2 and the Joint 1
# Initialize the initial force and moment for the end effector
N3_3 = np.array([[0], [0], [0]]) # No initial moment
F3_3 = np.array([[0], [-m2*g], [0]]) # Gravitational force acting on the end effector
# Compute the total force, moment, and torque for Joint 2
T2_3_=T2_3.A #Extract the Transformation matrix T2_3 
F2_2_total, N_2_2_total, Torque_Joint2 = dynamic_force(N_2_2, F_2_2, T2_3_, N3_3, 
F3_3, PC2_2)
# Output the results
print("\n Total Force on Joint 2:", F2_2_total)
print("\n Total Moment on Joint 2:", N_2_2_total)
# Compute the total force, moment, and torque for Joint 1
F1_1_total, N_1_1_total, Torque_Joint_1 = dynamic_force(N_1_1, F_1_1, T1_2_, 
N_2_2_total, F2_2_total, PC1_1)

# Output the results
print("\n Total Force on Joint 1:", F1_1_total)
print("\n Total Moment on Joint 1:", N_1_1_total)
#Require Joint Torques
print("\n Total Torque on Joint 2:", Torque_Joint2)
print("\n Total Torque on Joint 1:", Torque_Joint_1)