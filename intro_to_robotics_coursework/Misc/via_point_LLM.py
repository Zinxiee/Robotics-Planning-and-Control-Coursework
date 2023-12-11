import numpy as np
import sympy as sp

def cubic_polynomial_trajectory(start_joint_positions, end_joint_positions, tf):
    list_of_coeffs = []
    for i in range(6):
        theta_0 = start_joint_positions[i]
        theta_f = end_joint_positions[i]
        a0 = theta_0
        a1 = 0
        a2 = (3 / tf**2) * (theta_f - theta_0)
        a3 = (-2 / tf**3) * (theta_f - theta_0)
        coeff = [a0, a1, a2, a3]
        print(theta_0, theta_f)
        # print("coefficients: ",coeff)
        list_of_coeffs.append(coeff)
    return(list_of_coeffs)

### c) Two cubic polynomials with via point: ###
t12 = 1 # t1 = t2 = 1 (relative time steps, so tf = 2)
t_via = 1
n_points = 100 # num of points in trajectory
start_joints_2CubicWithVia = [np.radians(100), 0.05, 0.05, np.radians(100), np.radians(100), np.radians(100)]
via_point = [np.radians(60), 0.075, 0.075, np.radians(60), np.radians(60), np.radians(60)]
finish_joints_2CubicWithVia = [np.radians(20), 0.1, 0.1, np.radians(20), np.radians(20), np.radians(20)]

# create a list of a coefficients from start to via point, and from via point to finish
t = sp.symbols('t')
poly_coeff_list_1 = np.float16(cubic_polynomial_trajectory(start_joints_2CubicWithVia, via_point, 1)) # 6 sets of a coefficients (a0, a1, a2, a3)
poly_coeff_list_2 = np.float16(cubic_polynomial_trajectory(via_point, finish_joints_2CubicWithVia, 1)) # 6 sets of a coefficients (a0, a1, a2, a3)
print(poly_coeff_list_1)
# Define the two cubic polynomial trajectories
# poly_coeff_list_1 = np.array([..., ...])  # Define the coefficients for the first polynomial trajectory
# poly_coeff_list_2 = np.array([..., ...])  # Define the coefficients for the second polynomial trajectory

# Define the start and end times of the trajectory
t_start = 0.0
t_end = 2.0

# Define the time of the via point
t_via = 1

# Create a list of intermediate joint angles for the first stage
q_intermediate_1 = np.zeros((n_points, 6))

# Interpolate between the start of the trajectory and the via point
for i in range(n_points):
    t = t_start + i / (n_points - 1)

    # Calculate the interpolation weights
    weight_1 = (t - t_start) / (t_via - t_start)
    weight_2 = 1 - weight_1

    # Calculate the intermediate joint angles
    for joint in range(6):
        # q_intermediate_1[i, joint] = weight_1 * poly_coeff_list_1[i, joint] + weight_2 * poly_coeff_list_2[i, joint]
        q_intermediate_1[i, :6] = weight_1 * poly_coeff_list_1[i, :6] + weight_2 * poly_coeff_list_2[i, :6]


# Create a list of intermediate joint angles for the second stage
q_intermediate_2 = np.zeros((n_points - 1, 6))

# Interpolate between the via point and the end of the trajectory
for i in range(n_points - 1):
    t = t_via + (i + 1) / (n_points - 1)

    # Calculate the interpolation weights
    weight_1 = (t - t_via) / (t_end - t_via)
    weight_2 = 1 - weight_1

    # Calculate the intermediate joint angles
    for joint in range(6):
        q_intermediate_2[i, joint] = weight_1 * poly_coeff_list_2[i, joint] + weight_2 * poly_coeff_list_2[i + 1, joint]

# Combine the intermediate joint angles from the two stages
q_intermediate = np.concatenate((q_intermediate_1, q_intermediate_2))

# Create a piecewise trajectory from the intermediate joint angles
q_piecewise = np.zeros((n_points, 6))

for i in range(n_points):
    t = t_start + i / (n_points - 1)
    q_piecewise[i] = cubic_polynomial_trajectory(t, t_start, t_end, q_intermediate[i])
