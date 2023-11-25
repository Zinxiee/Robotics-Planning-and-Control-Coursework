# SpatialMath (SE3) library offers fast computation of the forward kinematics directly from DH Table

'''
Write a Python Code which computes the forward transformation matrix from the Base to
the End-Effector ^Base (T)vEffector using the D-H Table with the spatialmaths SE3 library, if the
links lengths are L1=L2=0.5m and the corresponding Joints angles are θ1 =30° and θ2 =50
'''

import roboticstoolbox as rtb
from spatialmath import SE3
L0=0
L1=L2=0.5
#multiplying the Translation and Rotation from the DH Table rows i.e SE3(x,0,0)*SE3.Rz==Trans(x,0,0)*Rot(0,0,z)
Transformation_Matrix = SE3(L0,0,0) * SE3.Rz(30, 'deg')*SE3(L1,0,0) * SE3.Rz(50, 'deg')*SE3(L2,0,0) * SE3.Rz(0, 'deg')
#Print out the Transformation Matrix
T = Transformation_Matrix
print('\n')
print('Homogenous Transformation Matrix for 2DOF Robot :')
print(T)


##Note: missing code for Translational vector and rotational matrix