import numpy as np
from pydrake.all import (
    Linearize,
    TemplateSystem,
    LeafSystem_,
    DiscreteTimeApproximation,
    DiscreteTimeLinearQuadraticRegulator,
)
import pyperclip

def rotation_matrix(phi, theta, psi):
    cphi, sphi = np.cos(phi), np.sin(phi)
    cth, sth = np.cos(theta), np.sin(theta)
    cpsi, spsi = np.cos(psi), np.sin(psi)

    R = np.array([
        [cth * cpsi,   cpsi * sth * sphi - spsi * cphi,   cpsi * sth * cphi + spsi * sphi],
        [cth * spsi,   spsi * sth * sphi + cpsi * cphi,   spsi * sth * cphi - cpsi * sphi],
        [-sth,         cth * sphi,                        cth * cphi]
    ])
    return R

def T_matrix(phi, theta):
    return np.array([
        [1, np.sin(phi) * np.tan(theta),  np.cos(phi) * np.tan(theta)],
        [0, np.cos(phi),                 -np.sin(phi)],
        [0, np.sin(phi)/np.cos(theta),   np.cos(phi)/np.cos(theta)]
    ])

@TemplateSystem.define("Quadrotor2D_")
def Quadrotor2D_(T):
    
    class Impl(LeafSystem_[T]):
        def _construct(self, converter=None):
            LeafSystem_[T].__init__(self, converter)
            
            # Inputs: thrust and torque
            self.DeclareVectorInputPort("u", 4)
            
            # States: [x, y, z, vx, vy, vz, roll, pitch, yaw, wx, wy, wz]
            state_index = self.DeclareContinuousState(12, 0, 0)
            self.DeclareStateOutputPort("x", state_index)
            
            # Parameters
            self.m = 0.034     # mass
            self.g = 9.81   # gravity
            self.J = np.array([
                [16.571710,  0.830806,  0.718277],
                [0.830806, 16.655602,  1.800197],
                [0.718277,  1.800197, 29.261652]
            ]) * 1e-6
            self.J_inv = np.linalg.inv(self.J)
            
        def _construct_copy(self, other, converter=None):
            Impl._construct(self, converter=converter)

        def DoCalcTimeDerivatives(self, context, derivatives):
            state = context.get_continuous_state_vector().CopyToVector()
            px, py, pz, vx, vy, vz, roll, pitch, yaw, wx, wy, wz = state
            x = np.array([px, py, pz])
            v = np.array([vx, vy, vz])
            rpy = np.array([roll, pitch, yaw])
            w = np.array([wx, wy, wz])

            f, M1, M2, M3 = self.get_input_port().Eval(context)
            M = np.array([M1, M2, M3])

            R = rotation_matrix(roll, pitch, yaw)
            T = T_matrix(roll, pitch)

            # Dynamics
            x_dot = v
            v_dot = R @ np.array([0, 0, f]) / self.m - np.array([0, 0, self.g])
            rpy_dot = T @ w
            w_dot = self.J_inv @ (M - np.cross(w, self.J @ w))
            
            derivatives.get_mutable_vector().SetFromVector(np.concatenate([x_dot, v_dot, rpy_dot, w_dot]))
    return Impl

Quadrotor2D = Quadrotor2D_[None]

if __name__ == "__main__":
    quad = Quadrotor2D()
    
    context = quad.CreateDefaultContext()
    # Hover equilibrium at origin: phi=0, thrust = m*g
    context.SetContinuousState(np.zeros(12))
    quad.get_input_port().FixValue(context, [quad.m * quad.g, 0, 0, 0])

    sys = Linearize(quad, context)

    freq = 500
    sysd = DiscreteTimeApproximation(sys, 1/freq)
    Ad, Bd = sysd.A(), sysd.B()
    
    # LQR
    Q = np.diag([1, 1, 1, 1, 1, 1, .0000001, .0000001, .0000001, 0, 0, 0])
    R = np.diag([1, 1, 1, 1])
    K = DiscreteTimeLinearQuadraticRegulator(Ad, Bd, Q, R)[0]

    # print("const float A[144] = {")
    # for i in range(12):
    #     print("  ", end="")
    #     for j in range(12):
    #         print(f"{Ad[i, j]}f, ", end="")
    #     print()
    # print("};")

    # print("const float B[48] = {")
    # for i in range(12):
    #     print("  ", end="")
    #     for j in range(4):
    #         print(f"{Bd[i, j]}f, ", end="")
    #     print()
    # print("};")

    output = "const float K[48] = {\n"
    for i in range(4):
        output += "  "
        for j in range(12):
            output += f"{K[i, j]}f, "
        output += "\n"
    output += "};"
    print(output)

    pyperclip.copy(output)