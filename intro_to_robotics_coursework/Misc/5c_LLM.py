import sympy as sp

# Define symbolic variables
t = sp.symbols('t')
theta_s = 100  # degrees
theta_v = 60   # degrees
theta_f = 20   # degrees
t1 = 0
t2 = 1
tf = 2

# Define cubic polynomial equations for each segment
q1 = sp.Piecewise((theta_s, t < t1),
                  (sp.symbols('a0') + sp.symbols('a2') * t**2 + sp.symbols('a3') * t**3, t <= t2),
                  (theta_v, t < tf))

q2 = sp.Piecewise((theta_v, t < t2),
                  (sp.symbols('b0') + sp.symbols('b2') * (t - t2)**2 + sp.symbols('b3') * (t - t2)**3, t <= tf),
                  (theta_f, True))

# Formulate equations for matching velocity and acceleration at the via point
equations = [
    q1.diff(t, 1).subs(t, t2) - q2.diff(t, 1).subs(t, t2),  # match velocity
    q1.diff(t, 2).subs(t, t2) - q2.diff(t, 2).subs(t, t2)   # match acceleration
]

# Solve the system of equations
coefficients = sp.solve(equations, ['a0', 'a2', 'a3', 'b0', 'b2', 'b3'])

# Print the coefficients
print(coefficients)


# Formulate equations for matching velocity and acceleration at the via point
equations = [
    q1.diff(t, 1).subs(t, t2) - q2.diff(t, 1).subs(t, t2),  # match velocity
    q1.diff(t, 2).subs(t, t2) - q2.diff(t, 2).subs(t, t2)   # match acceleration
]

# Solve the system of equations
coefficients = sp.solve(equations, ['a0', 'a2', 'a3', 'b0', 'b2', 'b3'])

# Print the coefficients
print(coefficients)

# Verify velocity and acceleration at the via point
velocity_match = q1.diff(t, 1).subs(coefficients).subs(t, t2) == q2.diff(t, 1).subs(coefficients).subs(t, t2)
acceleration_match = q1.diff(t, 2).subs(coefficients).subs(t, t2) == q2.diff(t, 2).subs(coefficients).subs(t, t2)

# Print the verification results
print("Velocity at via point matches:", velocity_match)
print("Acceleration at via point matches:", acceleration_match)

