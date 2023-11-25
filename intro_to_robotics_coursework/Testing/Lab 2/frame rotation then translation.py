# Create a visual representation for a Frame {B} which is rotated 45 degrees about the Z axis and 
# expressed relative to Frame {A} and then translated 0.5, 0.6, 0.5 units in the Xa, Ya and Za directions.

import numpy as np
import matplotlib.pyplot as plt
import spatialmath as sp #import SE3 as SE3
# Define a frame i.e three orthogonal vectors 1,2,3 as colums in an Identity 3x 3 Matrix 
Frame_A= np.eye(3)
print('Frame A',Frame_A)
# Extract the first column of the frame matrix as a vector XA
XA=Frame_A[:,0]
YA=Frame_A[:,1]
ZA=Frame_A[:,2]


Frame_B=sp.SE3.Rz(np.pi/4).R@Frame_A#sp.SE3.Rx(np.pi/4).R@sp.SE3.Ry(np.pi/4).R@sp.SE3.Rz(np.pi/4).R@Frame_A
XB=Frame_B[:,0]
YB=Frame_B[:,1]
ZB=Frame_B[:,2]
print('\n')
print('Frame B', Frame_B) 
# Lets make a 3D plot of the Vector frame
figure1 = plt.figure()
Xa = figure1.add_subplot(111, projection='3d') # This creates an instance of the 3D plot
Xa.quiver(0, 0, 0, XA[0], XA[1], XA[2], color='b') # Plots the vector XA with origin 0 in 3D space
Xa.text(XA[0], XA[1], XA[2], 'XA', color='b', fontsize=7) # Adds the frame name to the vector XA
Xa.quiver(0, 0, 0, YA[0], YA[1], YA[2], color='b')
Xa.text(YA[0], YA[1], YA[2], 'YA', color='b', fontsize=7)
Xa.quiver(0, 0, 0, ZA[0], ZA[1], ZA[2], color='b')
Xa.text(ZA[0], ZA[1], ZA[2], 'ZA', color='b', fontsize=7)


#Define the origin of Frame B with respect to Frame A
AP=([0.5, 0.6, 0.5]) # Origin of Frame B with respect to Frame A
Xa.quiver(AP[0], AP[1], AP[2], XB[0], XB[1], XB[2], color='r') # Plots the vector XA with origin 0 in 3D space
Xa.text(XB[0]+AP[0], XB[1]+AP[1], XB[2]+AP[2], 'XB', color='r', fontsize=7) # Adds the frame name to the vector XA
Xa.quiver(AP[0], AP[1], AP[2], YB[0], YB[1], YB[2], color='r')
Xa.text(YB[0]+AP[0], YB[1]+AP[1], YB[2]+AP[2], 'YB', color='r', fontsize=7)
Xa.quiver(AP[0], AP[1], AP[2], ZB[0], ZB[1], ZB[2], color='r')
Xa.text(ZB[0]+AP[0],ZB[1]+ AP[1],ZB[2]+ AP[2], 'ZB', color='r', fontsize=7)
#Let's add a Vector Using Origin of Frame A and the Origin of Frame B
Xa.quiver(0,0,0,AP[0], AP[1], AP[2], color='g')
Offset=0.04 # This is to offset the text from the vector tip
Xa.text(AP[0]+Offset, AP[1]+Offset, AP[2]+Offset, 'AP', color='r', fontsize=7)
#Set the limits for the 3D plot 
Xa.set_xlim([-0.5,1.5])
Xa.set_ylim([-0.5,1.5])
Xa.set_zlim([-0.5,1.5])

#set the axis labels
Xa.set_xlabel('X')
Xa.set_ylabel('Y')
Xa.set_zlabel('Z')
Xa.set_title('Frame A and Frame B')
plt.show()




# We can write a Python script which will compute the Cross Product of the Vector XA and XB and then 
# confirm that the angle is 45 degree

#Let's Write a Script to Compute the Cross Product of the Vector XA and XB we should get an angle of 45 degrees
def Cross_Product(Frame_A,Frame_B):
 Magnitude=np.cross(Frame_A,Frame_B)
 Angle=np.arccos(np.dot(Frame_A,Frame_B/(np.linalg.norm(Frame_A)*np.linalg.norm(Frame_B))))
 Angle_in_Degrees=np.degrees(Angle)
 return Magnitude, Angle_in_Degrees
Result_Cross_Product=[] 
Result_dot_Product=[]
for i in range(3):
 Magnitude, Angle=Cross_Product(Frame_A[:,i],Frame_B[:,i])
 Result_Cross_Product.append((Magnitude,Angle))
 Result_dot_Product.append(np.dot(Frame_A[:,i],Frame_B[:,i]))
print('Magnitude and Angle Obtained From Cross_Product is',Result_Cross_Product)
print('\n')
print('Magnitude Obtained from Dot Product',Result_dot_Product)
