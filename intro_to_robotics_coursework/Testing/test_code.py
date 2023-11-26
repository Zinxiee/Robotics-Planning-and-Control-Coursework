import roboticstoolbox as rtb
import numpy as np

# DH Table parameters:
# link twists (alpha.i-1):
twist3 = np.radians(0)
twist5 = np.radians(0)

# link lengths (a.i-1):
L2 = 0

# link offset (d.i):
L0 = 0
D2 = 0
D3 = 0
L1 = 0
L5 = 0
L3 = 0
L4 = 0

# joint angles (theta.i):
theta1 = np.radians(1)
theta4 = np.radians(1)
theta5 = np.radians(1)
theta6 = np.radians(1)

# Create the DH table
DH_Table = [
[0,      0,  L0, 0     ],
[0,      0,  0,  theta1],
[0,      0,  D2, 0     ],   # prismatic joint
[twist3, 0,  D3, 0     ],   # prismatic joint
[0,      0,  L1, theta4],
[twist5, L2, L5, theta5],
[0,      0,  L3, theta6],
[0,      0,  L4, 0     ]
]

robot = rtb.DHRobot(
    [
        rtb.RevoluteDH(d=L0),
        rtb.RevoluteDH(offset=theta1),
        rtb.PrismaticDH(d=D2),
        rtb.PrismaticDH(alpha=twist3, d=D3),
        rtb.RevoluteDH(d=L1, offset=theta4),
        rtb.RevoluteDH(alpha=twist5, a=L2, d=L5, offset=theta5),
        rtb.RevoluteDH(d=L3, offset=theta6),
        rtb.RevoluteDH(d=L4),
    ], name="RPPRRR Manipulator")

# puma = rtb.models.DH.Puma560()                  # instantiate robot model
print(robot)

# puma.plot((1,1), 'pyplot')