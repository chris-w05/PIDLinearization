package com.main;

import java.io.IOException;


/**
 * Main class that runs the simulation for a motor control system.
 * This class demonstrates the use of a Runge-Kutta 4th order (RK4) solver
 * to simulate a system's behavior with PID control, including realistic force calculations.
 */
public class Main {
    /**
     * Main method that sets up and runs the motor control system simulation.
     * It initializes the PID constants, motor settings, and the RK4 solver to simulate system behavior
     * with realistic physical parameters and generates plots of the simulation results.
     *
     * @param args Command-line arguments, not used in this implementation.
     * @throws IOException If there is an issue loading the motor or plotting the chart.
     */
    public static void main(String[] args) throws IOException {
        // Simulation settings
        double startTime = 0.0; // Start time for the simulation
        double endTime = 1.0;  // End time for the simulation
        double dt = 0.01;      // Reduced time step for better numerical stability

        // Initial conditions: [position, accumulated error, velocity, motor angular velocity, motor current]
        double[] initialConditions = {.01, 0, 0, 0};

        // Set up a dynamic target trajectory (sinusoidal for realistic tracking)
        double[] targets = new double[(int) Math.ceil((endTime - startTime) / dt)];
        for (int i = 0; i < targets.length; i++) {
            double time = i * dt;
            targets[i] =0;//.01 * Math.sin(0.000000005 * time); // Sinusoidal trajectory with amplitude 5, frequency 0.5 rad/s
        }

        // PID constants (tuned for a stable and responsive system)
        double P = 2.0;  // Proportional gain (N/m)
        double I = 0.1;   // Integral gain (N/(m·s))
        double D = 2.0;   // Derivative gain (N·s/m)
        double m = .1;   // Mass of the system (kg)
        double b = 0.5;   // Viscous friction coefficient (N·s/m)

        int number_motors = 1;

        // Motor settings
        Motor motor = MotorLoader.loadMotorByName("Kraken X60 (FOC)*"); // Load motor by name
        motor.setCurrentLimit(40.0); // Set current limit for the motor (A)

        // Feedforward function (accounts for friction and desired acceleration)
        FFFunction feedForward = (position, velocity, time) -> {
            double targetVelocity = 0.0;
            if (time < endTime - dt) {
                targetVelocity = (targets[Math.min((int)((time + dt) / dt), targets.length - 1)] - targets[(int)(time / dt)]) / dt;
            }
            return 0;
            // return m * targetVelocity + b * velocity; // Mass * acceleration + friction
        };

        // System forces (include viscous friction)
        SystemForceFunction systemForceFunc = (position, velocity, time) -> 0;//-b * velocity;

        // Force multiplication (e.g., gear ratio or mechanical advantage)
        ForceMultiplicationFunction forceMult = (position) -> 1.0; // Assume direct drive for simplicity

        // Create the RK4 solver with the control system dynamics
        RK4Solver solver = new RK4Solver(P, I, D, m, motor, feedForward, systemForceFunc, forceMult, number_motors, RK4Solver.ControlType.POSITION);

        // Run the simulation using the RK4 solver
        double[][] results = solver.runSimulation(initialConditions, targets, startTime, endTime, dt);

        // Create and display the simulation results using charts
        // ChartPlotter plotter = new ChartPlotter();
        // plotter.createCombinedChart("System Simulation Results", "Time (s)", results, targets, startTime, dt, 
        //     true,  // Plot position
        //     false,  // Plot error
        //     false,  // Plot velocity
        //     false, //plot acceleration
        //     false, // Skip motor current
        //     true   // Plot target
        // );
        // plotter.createCommandChart("Motor Commands Over Time", "Time (s)", "Motor Signal Voltage (V)", solver.getMotorCommands(), startTime, dt);
        System.out.print("Done");
    }
}