# linearization.py
import numpy as np
import config as cfg
from eom_6dof import equations_of_motion

def compute_linearized_model():
    """
    Computes numerical Jacobians A and B around a trim/steady-flight condition
    using central finite differences, and extracts eigenmode stability eigenvalues.
    """
    # 1. Define Trim Condition (Straight and level flight state & controls)
    # State: [u, v, w, p, q, r, phi, theta, psi, pn, pe, h]
    x0 = np.array([20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 100.0])
    # Controls: [delta_e, delta_a, delta_r, delta_t]
    u0 = np.array([-0.02, 0.0, 0.0, 0.6])

    n_states = len(x0)
    n_controls = len(u0)
    
    # Perturbation sizes
    eps_x = 1e-5
    eps_u = 1e-5

    # Initialize A (n_states x n_states) and B (n_states x n_controls) matrices
    A = np.zeros((n_states, n_states))
    B = np.zeros((n_states, n_controls))

    # Baseline derivative
    f0 = equations_of_motion(0.0, x0, u0)

    # 2. Compute Jacobian A (df/dx) via finite differences
    for i in range(n_states):
        x_perturbed = x0.copy()
        x_perturbed[i] += eps_x
        f_perturbed = equations_of_motion(0.0, x_perturbed, u0)
        A[:, i] = (f_perturbed - f0) / eps_x

    # 3. Compute Jacobian B (df/du) via finite differences
    for j in range(n_controls):
        u_perturbed = u0.copy()
        u_perturbed[j] += eps_u
        f_perturbed = equations_of_motion(0.0, x0, u_perturbed)
        B[:, j] = (f_perturbed - f0) / eps_u

    # 4. Extract Eigenvalues of the full system
    eigenvalues = np.linalg.eigvals(A)

    print("="*50)
    print("UAV LINEARIZATION & EIGENVALUE ANALYSIS")
    print("="*50)
    print("\nFull System Eigenvalues (Stability Roots):")
    for idx, ev in enumerate(eigenvalues):
        print(f"Eigenvalue {idx+1}: {ev.real:+.4f} {ev.imag:+.4f}j")

    # Separate Longitudinal Subsystem [u, w, q, theta] -> indices [0, 2, 4, 7]
    long_indices = [0, 2, 4, 7]
    A_long = A[np.ix_(long_indices, long_indices)]
    long_eigenvalues = np.linalg.eigvals(A_long)

    print("\nLongitudinal Modes (Phugoid & Short-Period):")
    for idx, ev in enumerate(long_eigenvalues):
        omega_n = np.abs(ev)
        damping = -ev.real / omega_n if omega_n > 0 else 0
        print(f"  Root {idx+1}: {ev.real:+.4f} {ev.imag:+.4f}j | Damping: {damping:.3f}, Freq: {omega_n:.3f} rad/s")

    return A, B, eigenvalues

if __name__ == "__main__":
    compute_linearized_model()