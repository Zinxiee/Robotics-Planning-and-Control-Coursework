#### Sympy solution
import sympy as sy
def transformation(dh):
    alpha, a, d , theta = dh
    c = sy.cos
    s = sy.sin
    T = sy.Matrix([[c(theta)         , -s(theta)         ,  0       ,  a         ],
                   [s(theta)*c(alpha),  c(theta)*c(alpha), -s(alpha), -s(alpha)*d],
                   [s(theta)*s(alpha),  c(theta)*s(alpha),  c(alpha),  c(alpha)*d],
                   [0                ,  0                ,  0       ,  1         ]])
    return T
theta = sy.symbols('theta')
L3= sy.symbols('L3')

#  dh order: a(i-1), alpha(i-1), d(i), theta(i)
deg=sy.pi/180
dh_param = sy.Matrix([90*deg,  0,    L3,  0*deg])
T_ = transformation(dh_param)
print(T_)
T_=T_.subs({'L3':0.3})
sy.pprint(T_)
print('SymPy Solution')