package com.main;

import org.knowm.xchart.SwingWrapper;
import org.knowm.xchart.XYChart;
import org.knowm.xchart.XYChartBuilder;

public class MotorOnlyTest {
    public static void main(String[] args) {
        double dt = 1e-5;
        double endTime = 0.02;
        int steps = (int)(endTime/dt);

        double[] tArr = new double[steps];
        double[] wArr = new double[steps];
        double[] iArr = new double[steps];

        // State: [ω, i]
        double[] state = {0.0, 0.0};
        double V = 12.0;

        // Motor params
        double kT = 0.02;
        double kV = 1.0;
        double J  = 2.63e-5;
        double L  = 8e-6;
        double R  = 0.05;
        double b  = 1e-4;

        for (int n = 0; n < steps; n++) {
            double t = n * dt;

            double w = state[0];
            double i = state[1];

            // ODEs
            double dw = (kT * i - b * w) / J;
            double di = (V - kV * w - R * i) / L;

            // Euler
            state[0] += dw * dt;
            state[1] += di * dt;

            tArr[n] = t;
            wArr[n] = state[0];
            iArr[n] = state[1];
        }

        // Plot
        XYChart chart = new XYChartBuilder().width(800).height(600)
                .title("Motor Response").xAxisTitle("Time (s)").yAxisTitle("Values").build();
        chart.addSeries("Angular Velocity (rad/s)", tArr, wArr);
        chart.addSeries("Current (A)", tArr, iArr);

        new SwingWrapper<>(chart).displayChart();
    }
}
