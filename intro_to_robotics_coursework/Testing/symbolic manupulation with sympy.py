import roboticstoolbox as rtb

import spatialmath.base as base
phi, theta, psi = base.sym.symbol('φ, ϴ, ψ')
array = base.rpy2r(phi, theta, psi)
print(array, "\n")

# The capability extends to forward kinematics:
puma = rtb.models.DH.Puma560(symbolic=True)
q = base.sym.symbol("q_:6") # q = (q_1, q_2, ... q_5)
T = puma.fkine(q)
x_coord_EE = T.t[0]
# print(T, "\n")
print(x_coord_EE)