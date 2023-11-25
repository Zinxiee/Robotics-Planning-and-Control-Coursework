import numpy as np
import matplotlib.pyplot as plt
import spatialmath as sp #import SE3 as SE3
# Define a frame i.e three orthogonal vectors 1,2,3 as columns in an Identity 3x 3 Matrix 
Frame_A = np.eye(3)
print(Frame_A)
# Extract the first column of the frame matrix as a vector XA
XA=Frame_A[:,0]
YA=Frame_A[:,1]
ZA=Frame_A[:,2]
Frame_B=sp.SE3.Rx(np.pi/4).R@sp.SE3.Ry(np.pi/4).R@sp.SE3.Rz(np.pi/4).R@Frame_A
print(Frame_B)
XB=Frame_B[:,0]
YB=Frame_B[:,1]
ZB=Frame_B[:,2]

# Now create the Quiver plot of frames {A} and {B}

# Lets make a 3D plot of the Vector frame
figure1 = plt.figure()
Xa = figure1.add_subplot(111, projection='3d') # This creates an instance of the 3D plot

Xa.quiver(0, 0, 0, XA[0], XA[1], XA[2], color='b') # Plots the vector XA with origin 0 in 3D space
Xa.text(XA[0], XA[1], XA[2], 'XA', color='b', fontsize=7) # Adds the frame name to the vector XA

Xa.quiver(0, 0, 0, YA[0], YA[1], YA[2], color='b')
Xa.text(YA[0], YA[1], YA[2], 'YA', color='b', fontsize=7)

Xa.quiver(0, 0, 0, ZA[0], ZA[1], ZA[2], color='b')
Xa.text(ZA[0], ZA[1], ZA[2], 'ZA', color='b', fontsize=7)


# Propagating the Frame A to Frame B by rotating Frame A by 45 degrees about the X axis
Xa.quiver(0, 0, 0, XB[0], XB[1], XB[2], color='r') # Plots the vector XA with origin 0 in 3D space
Xa.text(XB[0], XB[1], XB[2], 'XB', color='r', fontsize=7) # Adds the frame name to the vector XA

Xa.quiver(0, 0, 0, YB[0], YB[1], YB[2], color='r')
Xa.text(YB[0], YB[1], YB[2], 'YB', color='r', fontsize=7)

Xa.quiver(0, 0, 0, ZB[0], ZB[1], ZB[2], color='r')
Xa.text(ZB[0], ZB[1], ZB[2], 'ZB', color='r', fontsize=7)


#Set the limits for the 3D plot 
Xa.set_xlim([
-1,1])
Xa.set_ylim([
-1,1])
Xa.set_zlim([
-1,1])
#set the axis labels
Xa.set_xlabel('X')
Xa.set_ylabel('Y')
Xa.set_zlabel('Z')
Xa.set_title('Frame A and Frame B')
plt.show()
