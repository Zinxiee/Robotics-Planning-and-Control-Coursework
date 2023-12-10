import numpy as np
import matplotlib.pyplot as plt
import sympy as sy

# function to calc cubic poly coefficients
def cubic_polynomial_trajectory(theta_0, theta_f, tf):
    # for theta_0 in start_joint_positions:
    #     for theta_f in end_joint_positions:
            a0 = theta_0
            a1 = 0
            a2 = (3 / tf**2) * (theta_f - theta_0)
            a3 = (-2 / tf**3) * (theta_f - theta_0)
            coeff = [a0, a1, a2, a3]
            print("COEFF: ", coeff)
            return coeff
    #     print("coefficients: ",coeff)
    # print_plot_trajectory(coeff, tf) #TODO: tab this forward?


def print_plot_trajectory(coeff, tf):
    t = sy.symbols('t')
    # for each polynomial function:
    polynomial_trajectory = coeff[0] + coeff[1]*t + coeff[2]*t*t + coeff[3]*t*t*t
    polynomial_velocity = sy.diff(polynomial_trajectory, t)
    polynomial_acceleration = sy.diff(polynomial_velocity, t)
    polynomial_jerk = sy.diff(polynomial_acceleration, t)

    print("Joint Angle: ")
    sy.pprint(polynomial_trajectory)
    plot1 = sy.plot(polynomial_trajectory, (t, 0, tf), ylabel='Theta (degree)', show=False, title='Position', line_color='magenta')

    print("Joint Velocity: ")
    sy.pprint(polynomial_velocity)
    plot2 = sy.plot(polynomial_velocity, (t, 0, tf), ylabel='Theta Dot', show=False, title='Velocity', line_color='blue')

    print("Joint Acceleration: ")
    sy.pprint(polynomial_acceleration)
    plot3 = sy.plot(polynomial_acceleration, (t, 0, tf), ylabel='Theta Double Dot', show=False, title='Acceleration', line_color='pink')

    print("Joint Jerk: ")
    sy.pprint(polynomial_jerk)
    plot4 = sy.plot(polynomial_jerk, (t, 0, tf), ylabel='Theta Triple Dot', show=False, title='Jerk', line_color='red')

    sy.plotting.PlotGrid(4, 1, plot1, plot2, plot3, plot4)

theta_0 = np.radians(100)
theta_f = np.radians(20)
tf = 1
coeff = cubic_polynomial_trajectory(theta_0, theta_f, tf)
print_plot_trajectory(coeff, tf)

# def main(): # param definituion
#         theta_0 = np.radians(100)
#         theta_f = np.radians(20)
#         tf = 1
#         coeff = cubic_polynomial_trajectory(theta_0, theta_f, tf)
#         print_plot_trajectory(coeff, tf)
        
        
# if __name__ == "__main__":
        # main()