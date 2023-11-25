import numpy as np
# Create a 3D Origin vector i.e. Frame {A}
Frame_A = np.eye(3)
theta1=theta2=theta3=45 #Define the Angle of Rotation in the X axis as theta1, Y axis as theta2 and Zaxis as theta3.
# Convert the angles to radians
angle_x = np.radians(45) # Rotation around X-axis in radians
angle_y = np.radians(45) # Rotation around Y-axis in radians
angle_z = np.radians(45) # Rotation around Z-axis in radians
# Define rotation matrices
def rotation_matrix_x(angle):
 cos = np.cos(angle)
 sin = np.sin(angle)
 return np.array([
 [1, 0, 0],
 [0, cos, -sin],
 [0, sin, cos]
 ])

def rotation_matrix_y(angle):
 cos = np.cos(angle)
 sin = np.sin(angle)
 return np.array([
 [cos, 0, sin],
 [0, 1, 0],
 
[
-sin, 0, cos]
 ])
def rotation_matrix_z(angle):
 cos = np.cos(angle)
 sin = np.sin(angle)
 return np.array([
 [cos, 
-sin, 0],
 [sin, cos, 0],
 [0, 0, 1]
 ])

# Apply rotations in the specified order (X, Y, Z)
RotX = rotation_matrix_x(angle_x) # Rotation is about the X axis
RotY = rotation_matrix_y(angle_y)
RotZ = rotation_matrix_z(angle_z)
# The Frames {A} and {B} can now be printed out
Frame_B=RotX@RotY@RotZ #Multiply the resulting rotation matrices in the specified order
print('Frame_A',Frame_A)
print('\n')
print('Frame B', Frame_B)
# Extract the first column of the frame matrix as a vector XA
XA=Frame_A[:,0]
YA=Frame_A[:,1]
ZA=Frame_A[:,2]
XB=Frame_B[:,0]
YB=Frame_B[:,1]
ZB=Frame_B[:,2]

#you can then theoretically plt show if you first import matplotlib

