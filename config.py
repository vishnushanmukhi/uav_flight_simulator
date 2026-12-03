# config.py
import numpy as np

# Aircraft Mass & Inertia (Aerosonde-class UAV)
mass = 13.5          # kg
S = 0.55             # Wing area [m^2]
b = 2.89             # Wingspan [m]
c = 0.19             # Mean aerodynamic chord [m]
rho = 1.225          # Air density [kg/m^3]

# Inertia tensor components [kg*m^2]
Ixx = 0.8244
Iyy = 1.135
Izz = 1.759
Ixz = 0.120

# Stability Derivatives (Longitudinal & Lateral)
# Lift
C_L_0 = 0.28
C_L_alpha = 3.45
C_L_q = 0.0
C_L_delta_e = 0.35

# Drag
C_D_0 = 0.03
C_D_alpha = 0.03
C_D_delta_e = 0.0

# Pitching Moment
C_m_0 = 0.0
C_m_alpha = -0.38
C_m_q = -3.6
C_m_delta_e = -0.5

# Lateral-Directional
C_Y_beta = -0.56
C_l_beta = -0.12     # Roll due to sideslip
C_n_beta = 0.25      # Weathercock stability (C_n_beta)