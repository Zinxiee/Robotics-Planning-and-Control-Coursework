
import numpy as np
import roboticstoolbox as rtb

# Define the DH Table parameters
theta1 = np.radians(0) # Joint angle theta1
theta2 = np.radians(0) # Joint angle theta2
L0 = 0 # Base Link length (not used)
L1 = 0.5 # Link 1 length in meters
L2 = 0.5 # Link 2 length in meters
DH_Table = [
[0, L0, 0, theta1],
[0, L1, 0, theta2],
[0, L2, 0, 0], # Setting alpha to zero for the third joint
]
# Create a custom 2-link planar robot using the SerialLink class
robot = rtb.SerialLink(
[
rtb.RevoluteDH(d=DH_Table[0][0], a=DH_Table[0][1],
alpha=DH_Table[0][2], offset=DH_Table[0][3],qlim=[-
np.pi,np.pi]),
rtb.RevoluteDH(d=DH_Table[1][0], a=DH_Table[1][1],
alpha=DH_Table[1][2], offset=DH_Table[1][3]),
rtb.RevoluteDH(d=DH_Table[2][0], a=DH_Table[2][1],
alpha=DH_Table[2][2], offset=DH_Table[2][3]),
],
name='Planar2'
)
print(robot)

print(robot)
for x in range(1,90,30):
# We define a varying position such that the Joint angle 1 moves 30 degrees from it's previous position while J2 is fixed at 30 degrees
#x=np.radians(x)
    Joint_Angles = [x, 0.5236,0] #Joint Angle vector [theta 1, theta 2, theta 3] where theta 3 is set to 0 since it is a dummy joint angle for the end effector

# Plot the robot
robot.plot(Joint_Angles,block=True)

# Show the plot
# plt.show() //not sure if this is needed?
