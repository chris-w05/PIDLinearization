package com.main;

import java.io.IOException;

import javax.swing.JFrame;

import org.jfree.chart.ChartFactory;
import org.jfree.chart.ChartPanel;
import org.jfree.chart.JFreeChart;
import org.jfree.chart.plot.PlotOrientation;
import org.jfree.data.xy.XYSeries;
import org.jfree.data.xy.XYSeriesCollection;


public class CombinedTest {
    public static void main(String[] args) throws IOException {
        // Simulation parameters
        double dt = .01; // Smaller time step for stability
        double endTime = 1.0;
        int steps = (int)(endTime / dt);

        // State: [y, a, v, ω, i] (a is accumulated error, unused in open-loop)
        double[] state = {1.0, 0.0, 2.0, 0.0, 0.0};
        double appliedVoltage = 12.0;

        // Plant parameters
        double mass = 1;
        double damping = 0.2;
        double radius = 0.01; // motor shaft -> linear motion

        // Create Motor instance
        Motor motor = MotorLoader.loadMotorByName("Kraken X60 (FOC)*"); // Load motor by name

        // Define functional interfaces
        FFFunction feedForward = (position, velocity, time) -> 0.0; // No feedforward
        SystemForceFunction systemForces = (position, velocity, time) -> -damping * velocity; // Damping force
        ForceMultiplicationFunction forceMultiplier = (position) -> 1.0 / radius; // Torque to force

        // Initialize RK4Solver in POSITION mode
        RK4Solver solver = new RK4Solver(
        0.0, 0.0, 0.0, // disable PID
        mass,
        motor,
        feedForward,
        systemForces,
        forceMultiplier,
        1,
        RK4Solver.ControlType.POSITION
        ) {
            @Override
            public double[] step(double[] currentState, double target, double time, double dt) {
                // Inject constant 12V as signal
                double[] state = currentState.clone();
                double y = state[0];
                double a = state[1];
                double b = state[2];
                double w = state[3];
                double i = state[4];

                double J = motor.getmoi().getMagnitude();
                double R = motor.getResistance();
                double L = 8e-6;
                double kT = motor.getKT();
                double kV = motor.getKV();

                double dw = (kT * i - motor.getDampingCoeff() * w) / J;
                double di = (appliedVoltage - kV * w - R * i) / L;
                double torque = kT * i;

                double dy = b;
                double db = (torque * 1 + systemForces.compute(y, b, time)) / mass;
                double da = 0; // ignore accumulated error

                return new double[]{dy, da, db, dw, di};
            }
        };


        // Create data series
        XYSeries posSeries = new XYSeries("Position (m)");
        XYSeries velSeries = new XYSeries("Velocity (m/s)");
        XYSeries omegaSeries = new XYSeries("Motor Speed (rad/s)");

        // Simulation loop using RK4Solver
        for (int n = 0; n < steps; n++) {
            double t = n * dt;

            // Stability check: Prevent large state values
            // if (Math.abs(state[0]) > 1e6 || Math.abs(state[1]) > 1e6 ||
            //     Math.abs(state[2]) > 1e6 || Math.abs(state[3]) > 1e6 ||
            //     Math.abs(state[4]) > 1e6) {
            //     throw new IllegalStateException("Simulation unstable: state values too large at time " + t);
            // }

            // Use appliedVoltage as target (mimics constant voltage input)
            state = solver.step(state, 0, t, dt);

            // Add data to series every 1000th step (adjusted for smaller dt)
            if (n % 1000 == 0) {
                posSeries.add(t, state[0]); // y: position
                velSeries.add(t, state[2]); // v: velocity
                omegaSeries.add(t, state[3]); // ω: motor speed
            }
        }

        // Create dataset and add series
        XYSeriesCollection dataset = new XYSeriesCollection();
        dataset.addSeries(posSeries);
        dataset.addSeries(velSeries);
        dataset.addSeries(omegaSeries);

        // Create chart
        JFreeChart chart = ChartFactory.createXYLineChart(
            "Full System Response (Step Voltage)", // Chart title
            "Time (s)",                           // X-axis label
            "Response",                           // Y-axis label
            dataset,                              // Dataset
            PlotOrientation.VERTICAL,             // Plot orientation
            true,                                 // Show legend
            true,                                 // Use tooltips
            false                                 // Use URLs
        );

        // Create and set up the window
        JFrame frame = new JFrame("Full System Test");
        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        ChartPanel chartPanel = new ChartPanel(chart);
        chartPanel.setPreferredSize(new java.awt.Dimension(800, 600));
        frame.setContentPane(chartPanel);
        frame.pack();
        frame.setLocationRelativeTo(null);
        frame.setVisible(true);
    }
}