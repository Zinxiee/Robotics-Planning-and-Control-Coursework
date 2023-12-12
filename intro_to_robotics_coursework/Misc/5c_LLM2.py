import numpy as np
import matplotlib.pyplot as plt
import sympy as sp

# Define symbolic variable
t = sp.symbols('t')

# Given cubic polynomial equations
first_segment = [1.396484375*t**3 - 2.09375*t**2 + 1.7451171875,
                 -0.04998779296875*t**3 + 0.07501220703125*t**2 + 0.04998779296875,
                 -0.04998779296875*t**3 + 0.07501220703125*t**2 + 0.04998779296875,
                 1.396484375*t**3 - 2.09375*t**2 + 1.7451171875,
                 1.396484375*t**3 - 2.09375*t**2 + 1.7451171875,
                 1.396484375*t**3 - 2.09375*t**2 + 1.7451171875]

second_segment = [1.396484375*t**3 - 2.09375*t**2 + 1.046875,
                  -0.04998779296875*t**3 + 0.07501220703125*t**2 + 0.07501220703125,
                  -0.04998779296875*t**3 + 0.07501220703125*t**2 + 0.07501220703125,
                  1.396484375*t**3 - 2.09375*t**2 + 1.046875,
                  1.396484375*t**3 - 2.09375*t**2 + 1.046875,
                  1.396484375*t**3 - 2.09375*t**2 + 1.046875]

# Combine symbolic expressions for the entire trajectory
trajectory = []
for poly in first_segment:
    trajectory.append(poly)
for poly in second_segment[1:]:  # Skip the first term to avoid duplication
    trajectory.append(poly)

# Convert SymPy expression to a NumPy function
trajectory_np = [sp.lambdify(t, poly, 'numpy') for poly in trajectory]

# Generate time values for plotting
time_values_first = np.linspace(0, 1, 100)
time_values_second = np.linspace(1, 2, 100)

# Evaluate polynomial segments at time values
trajectory_values_first = np.array([func(time_values_first) for func in trajectory_np[:len(first_segment)]])
trajectory_values_second = np.array([func(time_values_second) for func in trajectory_np[len(first_segment):]])

# Plotting
plt.plot(time_values_first, trajectory_values_first[0], label='Position (First Segment)')
plt.plot(time_values_second, trajectory_values_second[0], label='Position (Second Segment)')
plt.xlabel('Time')
plt.ylabel('Position')
plt.legend()
plt.title('Continuous Cubic Polynomial Segments')
plt.grid(True)
plt.show()

