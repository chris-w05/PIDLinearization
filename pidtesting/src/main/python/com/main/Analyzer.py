import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import StateSpace
from scipy.integrate import solve_ivp

def pid_control(t, error, prev_error, integral, Kp, Ki, Kd, dt):
    """Computes the PID control signal."""
    integral += error * dt
    derivative = (error - prev_error) / dt
    control_signal = Kp * error + Ki * integral + Kd * derivative
    return control_signal, integral, error

def system_dynamics(t, x, system, target_func, Kp, Ki, Kd, dt, integral, prev_error):
    """Defines the system's closed-loop response with PID control."""
    target = target_func(t)
    error = target - system.C @ x  # Calculate error between target and system output
    u, integral, prev_error = pid_control(t, error, prev_error, integral, Kp, Ki, Kd, dt)
    dxdt = system.A @ x + system.B.flatten() * u  # Compute state derivatives
    return dxdt

def analyze_pid_response(Kp, Ki, Kd, num, den, target_func, t_end=10, dt=0.01, initial_conditions=None):
    """
    Analyzes and graphs a system's response given PID constants, system transfer function, and target function.
    """
    system_order = len(den) - 1
    A = np.zeros((system_order, system_order))
    B = np.zeros((system_order, 1))
    C = np.zeros((1, system_order))
    D = np.array([[0]])

    for i in range(system_order - 1):
        A[i, i + 1] = 1
    A[-1, :] = -np.array(den[1:]) / den[0]
    B[-1, 0] = 1 / den[0]
    num = np.pad(num, (system_order - len(num), 0), mode='constant')
    C[0, :] = num[-system_order:]

    system = StateSpace(A, B, C, D)
    
    if initial_conditions is None:
        initial_conditions = np.zeros(system_order)
    elif len(initial_conditions) != system_order:
        initial_conditions = np.pad(initial_conditions, (0, system_order - len(initial_conditions)), 'constant')
    
    integral = 0
    prev_error = 0
    
    t_eval = np.arange(0, t_end, dt)
    sol = solve_ivp(system_dynamics, [0, t_end], initial_conditions, t_eval=t_eval, args=(system, target_func, Kp, Ki, Kd, dt, integral, prev_error))
    
    target = np.array([target_func(time) for time in sol.t])
    output = system.C @ sol.y
    
    plt.figure(figsize=(10, 5))
    plt.plot(sol.t, target, 'r--', label='Target Function')
    plt.plot(sol.t, output.flatten(), 'b-', label='System Response')
    plt.xlabel('Time (s)')
    plt.ylabel('Response')
    plt.title('PID System Response')
    plt.legend()
    plt.grid()
    plt.show()

# Example Usage
def step_input(t):
    return 1 if t >= 0 else 0

Kp, Ki, Kd = 1, 0, 0
num = [1]
den = [100, 0, 0]
initial_conditions = [0, 0]
analyze_pid_response(Kp, Ki, Kd, num, den, step_input, initial_conditions=initial_conditions)
