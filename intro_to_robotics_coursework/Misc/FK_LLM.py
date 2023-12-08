'''
This code calculates the transformation matrix T
representing the forward kinematics solution for 
the given robot dimensions and initial joint variables.
The result will give you the pose of the end effector in the base frame.
'''
# FK SOLUTION TO CHECK MY SOLUTION
import numpy as np

# Given robot dimensions
L0 = 0.10
L1 = 0.20
L2 = 0.30
L3 = 0.30
L4 = 0.10
L5 = 0.05

# Given initial joint variables
theta1 = 0
d2 = 0.5
d3 = 0
theta4 = 0
theta5 = 0
theta6 = 0

# DH parameters
alpha = [0, 0, 90, 0, 90, 0, 0]
a = [0, 0, 0, L1, L2, 0, 0]
d = [0, d2, L3, 0, L5, L4, 0]
theta = [theta1, 0, 0, theta4, theta5, theta6, 0]

# Initialize transformation matrix
T = np.eye(4)

# Calculate transformation matrix using DH parameters
for i in range(7):
    A_i = np.array([[np.cos(np.radians(theta[i])), -np.sin(np.radians(theta[i])) * np.cos(np.radians(alpha[i])), np.sin(np.radians(theta[i])) * np.sin(np.radians(alpha[i])), a[i] * np.cos(np.radians(theta[i]))],
                    [np.sin(np.radians(theta[i])), np.cos(np.radians(theta[i])) * np.cos(np.radians(alpha[i])), -np.cos(np.radians(theta[i])) * np.sin(np.radians(alpha[i])), a[i] * np.sin(np.radians(theta[i]))],
                    [0, np.sin(np.radians(alpha[i])), np.cos(np.radians(alpha[i])), d[i]],
                    [0, 0, 0, 1]])
    T = np.dot(T, A_i)

# Display the forward kinematics solution
print("Forward Kinematics Solution:")
print(T)
