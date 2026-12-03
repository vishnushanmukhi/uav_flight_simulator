# eom_6dof.py
import numpy as np
import config as cfg
from aerodynamics import compute_forces_and_moments

def equations_of_motion(t, state, controls):
    """
    Computes the time derivatives of the 12-state vector for a rigid UAV.
    
    State Vector (12 elements):
      [u, v, w]   - Body-axis linear velocities [m/s]
      [p, q, r]   - Body-axis angular rates [rad/s]
      [phi, theta, psi] - Euler angles (Roll, Pitch, Yaw) [rad]
      [pn, pe, h] - North position, East position, Altitude (h = -down) [m]
      
    Controls:
      [delta_e, delta_a, delta_r, delta_t]
    """
    # Unpack states
    u, v, w = state[0], state[1], state[2]
    p, q, r = state[3], state[4], state[5]
    phi, theta, psi = state[6], state[7], state[8]
    # positions [pn, pe, h] are state[9], state[10], state[11] (used in kinematics)

    # Unpack controls
    delta_e, delta_a, delta_r, delta_t = controls

    # 1. Compute Aerodynamic Forces and Moments
    F_body, M_body = compute_forces_and_moments(u, v, w, p, q, r, delta_e, delta_a, delta_r, delta_t)
    Fx, Fy, Fz = F_body
    L_mom, M_mom, N_mom = M_body

    # 2. Gravity components in body frame
    g = 9.81
    Fx_g = -cfg.mass * g * np.sin(theta)
    Fy_g =  cfg.mass * g * np.cos(theta) * np.sin(phi)
    Fz_g =  cfg.mass * g * np.cos(theta) * np.cos(phi)

    # Total forces
    Total_Fx = Fx + Fx_g
    Total_Fy = Fy + Fy_g
    Total_Fz = Fz + Fz_g

    # 3. Linear Accelerations (Newton's Second Law)
    u_dot = (Total_Fx / cfg.mass) + (r * v - q * w)
    v_dot = (Total_Fy / cfg.mass) - (r * u - p * w)
    w_dot = (Total_Fz / cfg.mass) + (q * u - p * v)

    # 4. Angular Accelerations (Euler's Equations of Motion)
    # Using shorthand mass-inertia matrix inversions for standard cross-product of inertia (Ixz)
    Gamma = cfg.Ixx * cfg.Izz - cfg.Ixz**2
    Gamma1 = (cfg.Ixz * (cfg.Ixx - cfg.Iyy + cfg.Izz)) / Gamma
    Gamma2 = (cfg.Izz * (cfg.Izz - cfg.Iyy) + cfg.Ixz**2) / Gamma
    Gamma3 = cfg.Izz / Gamma
    Gamma4 = cfg.Ixz / Gamma
    Gamma5 = (cfg.Izz - cfg.Ixx) / cfg.Iyy
    Gamma6 = cfg.Ixz / cfg.Iyy
    Gamma7 = (cfg.Ixx * (cfg.Ixx - cfg.Iyy) + cfg.Ixz**2) / Gamma
    Gamma8 = cfg.Ixx / Gamma

    p_dot = Gamma1 * p * q - Gamma2 * q * r + Gamma3 * L_mom + Gamma4 * N_mom
    q_dot = Gamma5 * p * r - Gamma6 * (p**2 - r**2) + (1.0 / cfg.Iyy) * M_mom
    r_dot = Gamma7 * p * q - Gamma1 * q * r + Gamma4 * L_mom + Gamma8 * N_mom

    # 5. Kinematics: Euler Angle Rates
    phi_dot   = p + q * np.sin(phi) * np.tan(theta) + r * np.cos(phi) * np.tan(theta)
    theta_dot = q * np.cos(phi) - r * np.sin(phi)
    psi_dot   = (q * np.sin(phi) + r * np.cos(phi)) / np.cos(theta)

    # 6. Kinematics: Navigation Position Rates (Transforming body velocities to Earth/NED frame)
    R_body_to_earth = np.array([
        [np.cos(theta)*np.cos(psi), np.sin(phi)*np.sin(theta)*np.cos(psi) - np.cos(phi)*np.sin(psi), np.cos(phi)*np.sin(theta)*np.cos(psi) + np.sin(phi)*np.sin(psi)],
        [np.cos(theta)*np.sin(psi), np.sin(phi)*np.sin(theta)*np.sin(psi) + np.cos(phi)*np.cos(psi), np.cos(phi)*np.sin(theta)*np.sin(psi) - np.sin(phi)*np.cos(psi)],
        [-np.sin(theta),            np.sin(phi)*np.cos(theta),                                     np.cos(phi)*np.cos(theta)]
    ])
    
    v_earth = R_body_to_earth @ np.array([u, v, w])
    pn_dot, pe_dot, h_dot = v_earth[0], v_earth[1], -v_earth[2]  # h_dot is upward positive

    return np.array([u_dot, v_dot, w_dot, p_dot, q_dot, r_dot, phi_dot, theta_dot, psi_dot, pn_dot, pe_dot, h_dot])