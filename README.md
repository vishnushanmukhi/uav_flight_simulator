# Fixed-Wing UAV 6-DOF Flight Dynamics and Autonomous Control Simulator

### Nonlinear Flight Dynamics | Longitudinal Stability Analysis | Cascaded PID Autopilot

A modular Python-based simulation framework for modelling, analysing, and controlling the flight dynamics of a fixed-wing Unmanned Aerial Vehicle (UAV), using Aerosonde UAV parameters.

The project integrates nonlinear six-degree-of-freedom (6-DOF) equations of motion, aerodynamic force and moment modelling, numerical linearization, longitudinal stability analysis, and a cascaded PID-based autopilot for closed-loop altitude and airspeed tracking under wind disturbances.

---

## 1. Project Overview

Understanding aircraft flight dynamics and control behaviour is fundamental to the design and development of autonomous aerial systems.

This project focuses on developing a computational framework to simulate fixed-wing UAV flight behaviour and investigate its dynamic stability and control response.

The simulator combines nonlinear aircraft dynamics with numerical stability analysis and feedback control techniques. It provides a modular environment for studying aircraft motion, longitudinal stability characteristics, and autonomous flight control performance.

**Primary objectives:**

- Develop a nonlinear 6-DOF mathematical model of a fixed-wing UAV.
- Implement aerodynamic force and moment calculations.
- Simulate open-loop aircraft flight dynamics.
- Perform numerical linearization of the nonlinear equations of motion.
- Investigate longitudinal stability modes through eigenvalue analysis.
- Design a cascaded PID autopilot for altitude and airspeed tracking.
- Evaluate closed-loop control performance under wind disturbances.

## 2. Key Features

- Nonlinear six-degree-of-freedom flight dynamics.
- Aerodynamic force and moment modelling.
- Aerosonde UAV parameter configuration.
- Open-loop flight dynamics simulation.
- Numerical Jacobian-based system linearization.
- Longitudinal eigenvalue and stability analysis.
- Phugoid and short-period mode investigation.
- Cascaded PID-based autopilot architecture.
- Closed-loop altitude and airspeed tracking.
- Flight control response analysis under wind disturbances.
- Python-based numerical simulation and visualization.

## 3. System Architecture

The project follows a modular architecture, separating aircraft configuration, aerodynamic modelling, flight dynamics, stability analysis, and control systems.

| Module | Description |
|---|---|
| `config.py` | UAV physical and aerodynamic parameter configuration |
| `aerodynamics.py` | Aerodynamic force and moment calculations |
| `eom_6dof.py` | Nonlinear six-degree-of-freedom equations of motion |
| `linearization.py` | Numerical Jacobian computation and longitudinal stability analysis |
| `control.py` | Cascaded PID flight control implementation |
| `run_simulation.py` | Open-loop flight dynamics simulation |
| `run_autopilot.py` | Closed-loop autopilot simulation and performance evaluation |

## 4. Mathematical Modelling and Methodology

### 4.1 Nonlinear 6-DOF Flight Dynamics

The UAV is modelled using six degrees of freedom, representing three translational and three rotational motions.

The equations of motion describe the aircraft's response to aerodynamic forces, moments, and external disturbances.

The nonlinear model provides the foundation for open-loop flight simulation and closed-loop control analysis.

### 4.2 Aerodynamic Modelling

Aerodynamic forces and moments are computed using the configured UAV aerodynamic parameters.

The aerodynamic model is integrated with the equations of motion to determine the aircraft's dynamic response during flight.

### 4.3 Numerical Linearization and Stability Analysis

Numerical Jacobian-based linearization is implemented to obtain a local linear representation of the nonlinear flight dynamics.

The resulting system is analysed using eigenvalue analysis to investigate longitudinal dynamic stability.

The two principal longitudinal dynamic modes investigated are:

- **Short-Period Mode:** Characterizes the aircraft's relatively rapid pitch-related dynamic response.
- **Phugoid Mode:** Characterizes the relatively slow exchange between kinetic and potential energy during longitudinal flight motion.

### 4.4 Cascaded PID Autopilot

A cascaded PID-based control architecture is implemented to achieve closed-loop altitude and airspeed tracking.

The controller is evaluated through simulation under wind disturbances to investigate tracking behaviour and disturbance rejection.

## 5. Simulation and Analysis

The project includes two primary simulation workflows:

**Open-Loop Flight Simulation**

Implemented in `run_simulation.py`.

Used to investigate the aircraft's nonlinear flight dynamics and observe its response without the closed-loop autopilot.

**Closed-Loop Autopilot Simulation**

Implemented in `run_autopilot.py`.

Used to evaluate the cascaded PID controller's ability to track altitude and airspeed references in the presence of wind disturbances.

### Results and Visualizations

Simulation plots and numerical results will be documented in this section.

Recommended visualizations include:

- Aircraft flight trajectory.
- Altitude and airspeed response.
- Pitch, roll, and yaw attitude response.
- Longitudinal eigenvalue distribution.
- Phugoid and short-period dynamic modes.
- Closed-loop altitude tracking.
- Closed-loop airspeed tracking.
- Response under wind disturbances.

*Add actual simulation figures and numerical results here.*

## 6. Technology Stack

| Category | Tools / Technologies |
|---|---|
| Programming Language | Python |
| Numerical Computing | NumPy |
| Scientific Computing | SciPy (if used) |
| Visualization | Matplotlib |
| Flight Dynamics | Nonlinear 6-DOF Modelling |
| Stability Analysis | Numerical Linearization and Eigenvalue Analysis |
| Control Systems | Cascaded PID Control |
| Development Environment | Visual Studio Code, Windows |
| Version Control | Git and GitHub |

## 7. Repository Structure

```text
uav_flight_simulator/
│
├── config.py
├── aerodynamics.py
├── eom_6dof.py
├── linearization.py
├── control.py
│
├── run_simulation.py
├── run_autopilot.py
│
└── README.md
```

## 8. Installation and Execution

### Prerequisites

- Python 3.x
- Git
- Required Python libraries

### Step 1: Clone the Repository

```bash
git clone https://github.com/vishnunushanmukhi/uav_flight_simulator.git
```

### Step 2: Navigate to the Project Directory

```bash
cd uav_flight_simulator
```

### Step 3: Install Dependencies

Install the libraries required by the project:

```bash
pip install numpy matplotlib scipy
```

Adjust the dependencies according to the actual imports in the source files.

### Step 4: Run Open-Loop Simulation

```bash
python run_simulation.py
```

### Step 5: Run Closed-Loop Autopilot Simulation

```bash
python run_autopilot.py
```

## 9. Potential Future Developments

The framework provides a foundation for further investigation and development in fixed-wing UAV flight dynamics and autonomous control.

Potential extensions include:

- Nonlinear aircraft trim and equilibrium analysis.
- Lateral-directional stability analysis.
- Advanced control strategies such as LQR and adaptive control.
- PID gain optimization and sensitivity analysis.
- Sensor modelling and state estimation.
- Autonomous waypoint navigation.
- Three-dimensional real-time flight visualization.
- Hardware-in-the-loop simulation.

## 10. Engineering and Research Relevance

This project explores concepts relevant to aerospace engineering research, particularly:

- Aircraft Flight Mechanics and Dynamics
- UAV Guidance, Navigation and Control
- Nonlinear Dynamic Systems
- Aircraft Stability and Control
- Numerical Modelling and Simulation
- Autonomous Flight Systems

The modular architecture provides a computational starting point for further studies in UAV flight dynamics, stability analysis, and autonomous control.

## 11. Author

**Vishnu Vardhan**

B.Tech – Aerospace Engineering

Research Interests:
- Flight Dynamics and Control
- Unmanned Aerial Vehicles (UAVs)
- Guidance and Navigation
- Autonomous Aerospace Systems
- Computational Aerodynamics

GitHub: [@vishnushanmukhi](https://github.com/vishnushanmukhi)

Project Repository: [UAV Flight Simulator](https://github.com/vishnushanmukhi/uav_flight_simulator/tree/main)

---

*Developed as an academic aerospace engineering simulation project. The model is intended for computational study and educational research. Its assumptions, parameter sources, and validation limitations should be considered when interpreting simulation results.*
