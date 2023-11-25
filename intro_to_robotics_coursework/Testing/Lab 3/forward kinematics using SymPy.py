'''
Write a Python Code which computes the forward transformation matrix from the Base to the 
End-Effector ^Base(T)vEffector using the D-H Table with SymPy library, if the links lengths 
are L1=L2=0.5m and the corresponding Joints angles are 
θ1=30° and θ2=50°.
'''

import sympy as sy
from sympy import Matrix
# Define the DH parameters in symbolic format
theta1 = sy.symbols('theta1') #This assigns the symbol theta1 i.e the first joint angle as a variable
theta2 = sy.symbols('theta2') #This assigns the symbol theta2(second joint angle) as a variable
#Base Link (L0) will be set set to zero since the origin reference frame {0} coincides with the workspace
L0=sy.symbols('L0')
L1=sy.symbols('L1') #Robots first Link length
L2=sy.symbols('L2')
# The DH Matrix Table is defined as follows:
DH = sy.Matrix([[L0, 0, 0, theta1],
[L1, 0, 0, theta2],
[L2, 0, 0, 0]])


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


#The Transformation matrix from the Base to frame {2} the End Effector of the Robot
T0_2 = T0_1*T1_2

#The Transformation matrix from the Base to frame {2} the End Effector of the Robot
T0_3 = T0_1*T1_2*T2_3

#Print the nested or simplified form of T0_3 you may compare it with the long form
print('\n', 'Base to End-Effector Homogeneous Transformation') #Print the title caption first
simplified_T0_3 = sy.simplify(T0_3)
print(simplified_T0_3)


#### To assign or substitute numerical variables for the symbolic variables in T0_3 the following code may be used
# Define angles as fractions of pi in radians then convert to Degrees otherwise you will have an erroneous answer

theta1_frac_pi = sy.pi / 6 # 30 degrees in radians is (pi/6)
theta2_frac_pi = 5 * sy.pi / 18 # 50 degrees in radians is (5/18 * pi)

T0_3_subs= T0_3.subs({theta1: theta1_frac_pi,theta2: theta2_frac_pi,L0: 0,L1: 0.5,L2: 0.5}) #This assigns fractions of pi e.g pi/2 rads (i.e 45 degrees if converted) for the theta 1 and theta 2 variables.

#Let us Print out the substituted numerical values in the T0_3_sub Matrix
print(T0_3_subs)

# The substitute numerical values can be evaluated by converting the symbolic variables numerically with Numpy
import numpy as np # import the numpy library as the accronym, np

T0_3_numerical = np.array(T0_3_subs).astype(float) # This specifies that the substituted numerical array is of type 'Float' in order to handle decimal points.

print("Numerical Transformation Matrix T0_3:")
print(T0_3_numerical)