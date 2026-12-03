# aerodynamics.py
import numpy as np
import config as cfg

def compute_forces_and_moments(u, v, w, p, q, r, delta_e, delta_a, delta_r, delta_t):
    """
    Computes aerodynamic forces and moments in body axes.
    """
    # 1. Airspeed and Angles
    V_a = np.sqrt(u**2 + v**2 + w**2)
    if V_a < 1e-3:
        V_a = 1e-3
        
    alpha = np.arctan2(w, u)
    beta = np.arcsin(np.clip(v / V_a, -1.0, 1.0))
    
    # Dynamic pressure
    q_bar = 0.5 * cfg.rho * V_a**2
    
    # 2. Lift and Drag Coefficients
    C_L = cfg.C_L_0 + cfg.C_L_alpha * alpha + cfg.C_L_delta_e * delta_e
    C_D = cfg.C_D_0 + cfg.C_D_alpha * alpha  # Simplified drag polar
    
    # Convert Lift/Drag to Body Axis
    F_x = q_bar * cfg.S * (-C_D * np.cos(alpha) + C_L * np.sin(alpha))
    F_y = q_bar * cfg.S * (cfg.C_Y_beta * beta)
    F_z = q_bar * cfg.S * (-C_D * np.sin(alpha) - C_L * np.cos(alpha))
    
    # 3. Aerodynamic Moments
    M = q_bar * cfg.S * cfg.c * (cfg.C_m_0 + cfg.C_m_alpha * alpha + (cfg.C_m_q * cfg.c * q) / (2 * V_a) + cfg.C_m_delta_e * delta_e)
    L = q_bar * cfg.S * cfg.b * (cfg.C_l_beta * beta)
    N = q_bar * cfg.S * cfg.b * (cfg.C_n_beta * beta)
    
    # Thrust force
    T_max = 50.0 # Newtons
    F_x_thrust = delta_t * T_max
    F_x += F_x_thrust
    
    return np.array([F_x, F_y, F_z]), np.array([L, M, N])