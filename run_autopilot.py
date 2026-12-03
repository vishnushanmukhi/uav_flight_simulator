# run_autopilot.py
import numpy as np
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt
from eom_6dof import equations_of_motion
from control import PIDController

def run_closed_loop_simulation():
    # Simulation setup
    dt = 0.02
    t_end = 15.0
    t_eval = np.arange(0, t_end, dt)

    # Initial State: level flight at 20 m/s, altitude = 100m
    state = np.array([20.0, 0.0, 0.0,  0.0, 0.0, 0.0,  0.0, 0.05, 0.0,  0.0, 0.0, 100.0])

    # Target Command: Step change in altitude from 100m to 120m at t = 2s
    target_altitude = 120.0
    target_airspeed = 20.0

    # Initialize PID controllers
    # Altitude loop outputs target pitch theta
    alt_pid = PIDController(kp=0.05, ki=0.005, kd=0.01, output_limits=(-0.3, 0.3))
    # Pitch loop outputs elevator deflection delta_e
    pitch_pid = PIDController(kp=2.0, ki=0.1, kd=0.5, output_limits=(-0.5, 0.5))
    # Airspeed loop outputs throttle delta_t
    speed_pid = PIDController(kp=0.1, ki=0.02, kd=0.01, output_limits=(0.0, 1.0))

    history_t = []
    history_h = []
    history_alt_cmd = []
    history_v = []

    for i in range(len(t_eval) - 1):
        t = t_eval[i]
        u, v, w = state[0], state[1], state[2]
        h = state[11]
        theta = state[7]
        
        V_a = np.sqrt(u**2 + v**2 + w**2)

        # Wind gust injection between t = 5s and t = 7s
        wind_gust = 3.0 if 5.0 <= t <= 7.0 else 0.0
        effective_u = u - wind_gust

        # Autopilot logic
        alt_error = target_altitude - h
        theta_cmd = alt_pid.compute(alt_error, dt)
        
        pitch_error = theta_cmd - theta
        delta_e = pitch_pid.compute(pitch_error, dt)

        speed_error = target_airspeed - V_a
        delta_t = speed_pid.compute(speed_error, dt)

        controls = [delta_e, 0.0, 0.0, delta_t]

        # Step ODE forward by dt using current state
        sol = solve_ivp(
            fun=lambda time, y: equations_of_motion(time, y, controls),
            t_span=(t, t + dt),
            y0=state,
            method='RK45'
        )
        state = sol.y[:, -1]

        history_t.append(t)
        history_h.append(h)
        history_alt_cmd.append(target_altitude)
        history_v.append(V_a)

    # Plot results
    plt.figure(figsize=(10, 6))

    plt.subplot(2, 1, 1)
    plt.plot(history_t, history_h, label='UAV Altitude [m]', color='b', linewidth=2)
    plt.plot(history_t, history_alt_cmd, label='Target Altitude [m]', color='k', linestyle='--')
    plt.title('Cascaded PID Autopilot Step Response (with Wind Gusts at t=5-7s)')
    plt.ylabel('Altitude [m]')
    plt.grid(True)
    plt.legend()

    plt.subplot(2, 1, 2)
    plt.plot(history_t, history_v, label='Airspeed [m/s]', color='r', linewidth=2)
    plt.xlabel('Time [s]')
    plt.ylabel('Airspeed [m/s]')
    plt.grid(True)
    plt.legend()

    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    run_closed_loop_simulation()