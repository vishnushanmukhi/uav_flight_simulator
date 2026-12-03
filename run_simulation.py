# run_simulation.py
import numpy as np
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt
from eom_6dof import equations_of_motion

def run_test_flight():
    # Initial Conditions: level flight at ~20 m/s airspeed, altitude = 100m
    u0 = 20.0
    v0 = 0.0
    w0 = 0.0
    p0 = 0.0
    q0 = 0.0
    r0 = 0.0
    phi0 = 0.0
    theta0 = 0.05  # slight positive pitch angle [rad]
    psi0 = 0.0
    pn0 = 0.0
    pe0 = 0.0
    h0 = 100.0     # meters

    initial_state = [u0, v0, w0, p0, q0, r0, phi0, theta0, psi0, pn0, pe0, h0]

    # Controls: [delta_e, delta_a, delta_r, delta_t]
    # Slight elevator deflection and steady throttle
    controls = [-0.02, 0.0, 0.0, 0.6]

    # Time span for simulation (0 to 10 seconds)
    t_span = (0.0, 10.0)
    t_eval = np.linspace(0.0, 10.0, 200)

    # Solve ODE using SciPy
    sol = solve_ivp(
        fun=lambda t, y: equations_of_motion(t, y, controls),
        t_span=t_span,
        y0=initial_state,
        t_eval=t_eval,
        method='RK45'
    )

    # Plot results (Altitude and Airspeed over time)
    plt.figure(figsize=(10, 6))
    
    plt.subplot(2, 1, 1)
    plt.plot(sol.t, sol.y[11], label='Altitude (h)', color='b')
    plt.ylabel('Altitude [m]')
    plt.title('UAV Open-Loop Flight Simulation Test')
    plt.grid(True)
    plt.legend()

    plt.subplot(2, 1, 2)
    airspeed = np.sqrt(sol.y[0]**2 + sol.y[1]**2 + sol.y[2]**2)
    plt.plot(sol.t, airspeed, label='Airspeed ($V_a$)', color='r')
    plt.xlabel('Time [s]')
    plt.ylabel('Airspeed [m/s]')
    plt.grid(True)
    plt.legend()

    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    run_test_flight()