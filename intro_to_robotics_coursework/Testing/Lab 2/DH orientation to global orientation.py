# We can estimate the global Orientation of T0_3 Using the Euler Angles Roll 
# Pitch and Yaw i.e the X, Y, Z axis based on the Righthand rule with the index 
# finger and thumb point towards the X and Z axis)

'''
Write a python script function which uses the math library to compute XYZ Euler 
angles (roll, pitch, yaw) of a 2 DOF Planar Robot whose Base to End effector is 
described by the homogenous transformation matrix T0_3. 

Where, T0_3 is as follows:
T0_3 = 
 [ 0.1736, -0.9848, 0, 0.1736 ]
 [ 0.9848, 0.1736, 0, 0.9848 ]
 [ 0, 0, 1, 0 ]
 [ 0, 0, 0, 1 ]
'''

import math
import numpy as np

def Euler_Angles(Transformation_matrix):
    # Extract the rotational submatrix from the homogeneous transformation matrix
    Rotational_matrix = Transformation_matrix[:3, :3]

    #Roll angle (i.e the rotation aabout the x-axis)
    roll = math.atan2(Rotational_matrix[2, 1], Rotational_matrix[2, 2])

    # Pitch angle (i.e the rotation about the y-axis)
    pitch = math.atan2(-Rotational_matrix[2, 0],(Rotational_matrix[2, 1]+ 
    Rotational_matrix[2, 2]))
 
    # Yaw angle rotation about the z-axis
    yaw = math.atan2(Rotational_matrix[1, 0], Rotational_matrix[0, 0])

# Convertion of the angles to degrees 
    roll_deg = math.degrees(roll)
    pitch_deg = math.degrees(pitch)
    yaw_deg = math.degrees(yaw)
    
    return roll_deg, pitch_deg, yaw_deg

T0_3 = np.array([
 [ 0.1736, -0.9848, 0 , 0.1736 ],
 [ 0.9848, 0.1736,  0 , 0.9848 ],
 [   0   ,   0   ,  1 ,    0   ],
 [   0   ,   0   ,  0 ,    1   ]
])
print(T0_3)

[roll, pitch, yaw ]= Euler_Angles(T0_3)
print('Roll angle', roll) 
print('Pitch angle', pitch)
print('Yaw angle', yaw)
