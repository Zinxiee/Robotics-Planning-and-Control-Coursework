# BtoT_R = np.array([
#     [BtoT_Tf[0][0], BtoT_Tf[0][1], BtoT_Tf[0][2]],
#     [BtoT_Tf[1][0], BtoT_Tf[1][1], BtoT_Tf[1][2]],
#     [BtoT_Tf[2][0], BtoT_Tf[2][1], BtoT_Tf[2][2]]])
# rotate_jacobian = np.eye(6)

# rotate_jacobian[:3, :3] = BtoT_R
# rotate_jacobian[3:7, 3:7] = BtoT_R
# print("\n Jacobian matrix: End Effector Frame expressed in Base Frame\n",rotate_jacobian)
# # We will now use this new Jacobian to transform the jacobian in the world frame to the base frame. Then we will find velocity
# base_frame_jacobian = rotate_jacobian @ W_jacobian
# print("\nJacobian in Base Frame:\n", base_frame_jacobian)
# BtoT_velocities = base_frame_jacobian @ joint_velocity_vector
# print("\nVelocities at Tool expressed in Base Frame\n", BtoT_velocities)



# start_T_matrix = robot.fkine(start_joints_quintic.T)
# end_T_matrix = robot.fkine(finish_joints_quintic.T)
# quintic_joint_trajectory = robot.jtraj(start_T_matrix, end_T_matrix, 1)
# print(quintic_joint_trajectory) # TODO: what should 1 be?

# for q in quintic_joint_trajectory.q: # .q is joint angles, .qd is velocity, .qdd is acceleration
## ATTEMPT WITH QUINTIC FUNCTION:
# pos_quintic_joint_trajectory = []
# vel_quintic_joint_trajectory = []
# acc_quintic_joint_trajectory = []
# for i in range(6):
#     individual_quintic_joint_trajectory = rtb.tools.trajectory.quintic(q0=start_joints_quintic[i], qf=finish_joints_quintic[i], t=1)
#     pos_quintic_joint_trajectory.append(individual_quintic_joint_trajectory.q)
#     vel_quintic_joint_trajectory.append(individual_quintic_joint_trajectory.qd)
#     acc_quintic_joint_trajectory.append(individual_quintic_joint_trajectory.qdd)
#     # quintic_joint_trajectory.append(individual_quintic_joint_trajectory.qddd)
#     # Problem: doesn't give Jerk. If the Acc is all zeros, then its derivative is also all zeros.
# print("\npos Quintic Joint Trajectory: ",pos_quintic_joint_trajectory)
# print("\nvel Quintic Joint Trajectory: ",vel_quintic_joint_trajectory) #TODO: SHOULDNT ALL BE ZERO
# print("\nacc Quintic Joint Trajectory: ",acc_quintic_joint_trajectory) #TODO: SHOULDNT ALL BE ZERO
# Worst comes to worse - define each a coefficient using formulas


# Trapezoidal function may not work for 5d...
# list_of_plots = []
# # plt.subplot(1,6)
# for i in range(6):
#     trapezoidal_trajectory = rtb.tools.trajectory.trapezoidal(q0=current_joint_angles[i], qf=desired_joint_angles[i], t=time_vector)
#     # print("Length: ", len(trapezoidal_trajectory))
#     # print(trapezoidal_trajectory.q)
#     # list_of_plots[i] = trapezoidal_trajectory.plot(block=False)
#     # plt.subplot(1,6 i)
#     # [1,i].plot(list_of_plots[i])
# # plt.show()
    
# rtb.tools.trajectory.trapezoidal_func(q0=current_joint_angles[i], qf=desired_joint_angles[i], T=total_time)


# Calculate the static torques
# static_torques = np.dot(np.transpose(jacobian), gravity_vector)
# print("Static Torques:\n", static_torques)

import roboticstoolbox as rtb
import spatialmath as SE3
print(SE3.Rand())