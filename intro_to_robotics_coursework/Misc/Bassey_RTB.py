#Robotics toolbox
import numpy as np
import roboticstoolbox as rtb
import matplotlib.pyplot as plt
L3=0.3
deg=np.pi/180
#'d, a==Ln, alpha, offset'
DH_Table= [[0.3, 0, 90*deg, 0]]
print(DH_Table)
robot = rtb.SerialLink([
    rtb.RevoluteDH(
        d=DH_Table[0][0],
        a=DH_Table[0][1],
        alpha=DH_Table[0][2],
        offset=DH_Table[0][3],
        qlim=[0 * deg, 90 * deg]
    )
], name="LURobot")

print(robot)
q_home=0 #i.e when theta is 0
T_robot_transformation_matrix = robot.fkine(q_home)  # forward kinematics - numerical
print(T_robot_transformation_matrix)
robot.plot(q_home, block=True)
plt.show()