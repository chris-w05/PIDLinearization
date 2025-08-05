import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import lti, lsim

class PIDController:
    def __init__(self, Kp, Ki, Kd, dt):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.integral = 0
        self.prev_error = 0
    
    def control(self, error):
        self.integral += error * self.dt
        derivative = (error - self.prev_error) / self.dt
        self.prev_error = error
        return self.Kp * error + self.Ki * self.integral + self.Kd * derivative

# Define system dynamics (example: second-order system)
num = [1]
den = [1, 3, 2]  # Example system: (s^2 + 3s + 2)
system = lti(num, den)

# Simulation parameters
dt = 0.01
t = np.arange(0, 10, dt)
reference = np.ones_like(t)  # Step input
y = np.zeros_like(t)
u = np.zeros_like(t)

# PID Controller parameters
Kp, Ki, Kd = 5.0, 1.0, 0.5
pid = PIDController(Kp, Ki, Kd, dt)

# Simulate closed-loop system
for i in range(1, len(t)):
    error = reference[i] - y[i-1]
    u[i] = pid.control(error)

    # Simulate the system using lsim
    # Control input is constant for each time step, so U is the same value repeated
    U = np.full_like(t[:2], u[i])  # Ensure U has the correct length for T
    _, y_temp, _ = lsim(system, U=U, T=t[i-1:i+1], X0=[y[i-1]])
    y[i] = y_temp[-1]

# Plot results
plt.figure(figsize=(10, 5))
plt.plot(t, reference, 'r--', label='Reference')
plt.plot(t, y, 'b-', label='System Output')
plt.xlabel('Time [s]')
plt.ylabel('Response')
plt.legend()
plt.title('PID Controlled System Response')
plt.grid()
plt.show()
