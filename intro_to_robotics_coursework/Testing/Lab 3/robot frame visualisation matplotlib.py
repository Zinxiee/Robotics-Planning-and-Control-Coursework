import matplotlib.pyplot as plt #Main support Library for plotting Figures
import numpy as np # used along with previous forward kinematics code to demonstrate example
from mpl_toolkits.mplot3d import Axes3D # Necessary for 3D plot support


## The following is the forward kinematics example already seen (numpy):
#~~~~
# Define the DH parameters
theta1 = np.radians(40) 
theta2 = np.radians(0)
L0 = 0
L1 = L2 = 0.5
# The D-H Table is as follows:
DH = np.array([
[L0, 0, 0, theta1],
[L1, 0, 0, theta2],
[L2, 0, 0, 0]])


# Perform the forward kinematics operation by multiplying the 
# Transformation matrices T0_1, T1_2, T2_3
T0_1 = np.array([[np.cos(DH[0, 3]), -np.sin(DH[0, 3]), 0, DH[0, 0]],
[np.sin(DH[0, 3]), np.cos(DH[0, 3]), 0, 0],
[0, 0, 1, 0],
[0, 0, 0, 1]])
T1_2 = np.array([[np.cos(DH[1, 3]), -np.sin(DH[1, 3]), 0, DH[1, 0]],
[np.sin(DH[1, 3]), np.cos(DH[1, 3]), 0, 0],
[0, 0, 1, 0],
[0, 0, 0, 1]])
T2_3 = np.array([[np.cos(DH[2, 3]), -np.sin(DH[2, 3]), 0, DH[2, 0]],
[np.sin(DH[2, 3]), np.cos(DH[2, 3]), 0, 0],
[0, 0, 1, 0],
[0, 0, 0, 1]])

#The Transformation matrix from the Base to the End Effector of the Robot
T0_3 = T0_1.dot(T1_2).dot(T2_3) # dot performs element wise multiplication on the Matrices 
# Print out the Base to EE Transformation Matrix 
# print('\n', 'Base to End-Effector Homogeneous Transformation Matrix (T0_3):')
# print(T0_3)
#~~~~~~~




# Create Figure Plot for Transformation matrix frame T0_1, T1_2, T2_3
fig = plt.figure() # Creat Figure object
ax = fig.add_subplot(111, projection='3d') #Projects the Plot as 3-Dimentional Figure
ax.set_xlim([-1, 1]) #Set the x-axis limits
ax.set_ylim([-1, 1]) #Set y-axis limits
ax.set_zlim([-1, 1])
ax.set_xlabel('X') #Label the X-axis
ax.set_ylabel('Y')
ax.set_zlabel('Z')



# Plotting Transformation Matrix T0_1
origin = np.zeros((4, 4)) #Create 4x4 Matrix of Zeros which signify the point of origin for the Reference Frame
origin_R=origin[:3,:3] #Sets the Rotation of the Reference Frame
translation_01 = T0_1[:3, 3] #Sets the Translation of the Reference Frame
rotation_01 = T0_1[:3, :3].astype(float)

#Origin of Fixed axis reference Frame x,y,z = [0,0,0] and this frame has no rotational component, so we also assign zeros
ax.quiver(origin[:3,0], origin[:3,1], origin[:3,2], origin_R[0],origin_R[1],origin_R[2],color='k')
ax.quiver(translation_01[0], translation_01[1], translation_01[2], rotation_01[0, 0], rotation_01[1, 0], rotation_01[2,
0],color='r')
ax.quiver(translation_01[0], translation_01[1], translation_01[2], rotation_01[0, 1], rotation_01[1, 1], rotation_01[2,
1],color='g')
ax.quiver(translation_01[0], translation_01[1], translation_01[2], rotation_01[0, 2], rotation_01[1, 2], rotation_01[2, 2],
color='b')

# Add frame name {T0_1}
frame_name = ' {T0_1}'
ax.text(translation_01[0], translation_01[1], translation_01[2], frame_name, color='k', fontsize=7)


# Visualisation of Robot Frame T0_2
T0_2=T0_1.dot(T1_2)
translation_12 = T0_2[:3, 3]
rotation_12 = T0_2[:3, :3].astype(float)
ax.quiver(translation_12[0], translation_12[1], translation_12[2], rotation_12[0, 0], rotation_12[1, 0],
rotation_12[2, 0], color='r')
ax.quiver(translation_12[0], translation_12[1], translation_12[2], rotation_12[0, 1], rotation_12[1, 1],
rotation_12[2, 1], color='g')
ax.quiver(translation_12[0], translation_12[1], translation_12[2], rotation_12[0, 2], rotation_12[1, 2],
rotation_12[2, 2], color='b')
# Add frame name {T1_2}
frame_name = ' {T1_2}'
ax.text(translation_12[0], translation_12[1], translation_12[2], frame_name, color='k', fontsize=7)
        

# Visualisation of Robot Frame T0_3
T0_3 = T0_2.dot(T2_3)
translation_23 = T0_3[:3, 3]
rotation_23 = T0_3[:3, :3].astype(float)
ax.quiver(translation_23[0], translation_23[1], translation_23[2], rotation_23[0, 0], rotation_23[1, 0],
rotation_23[2, 0], color='r')
ax.quiver(translation_23[0], translation_23[1], translation_23[2], rotation_23[0, 1], rotation_23[1, 1],
rotation_23[2, 1], color='g')
ax.quiver(translation_23[0], translation_23[1], translation_23[2], rotation_23[0, 2], rotation_23[1, 2],
rotation_23[2, 2], color='b')
# Add frame name {T2_3}
frame_name = ' {T2_3} or EE' # EE is the end effector Frame
ax.text(translation_23[0], translation_23[1], translation_23[2], frame_name, color='k', fontsize=7)
#Show Figure plot
plt.show() #This displays the 3-D Figure plot