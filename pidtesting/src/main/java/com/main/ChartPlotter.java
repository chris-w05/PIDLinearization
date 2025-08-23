package com.main;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.Map;

import javax.swing.JFrame;

import org.jfree.chart.ChartFactory;
import org.jfree.chart.ChartPanel;
import org.jfree.chart.JFreeChart;
import org.jfree.chart.axis.NumberAxis;
import org.jfree.chart.plot.XYPlot;
import org.jfree.chart.renderer.xy.XYLineAndShapeRenderer;
import org.jfree.data.Range;
import org.jfree.data.xy.XYSeries;
import org.jfree.data.xy.XYSeriesCollection;

/**
 * A class for creating various types of charts to visualize simulation results.
 * It uses the JFreeChart library to create line charts displaying data such as position, error, velocity, and current over time.
 */
class ChartPlotter {

    /**
     * Creates a simple XY line chart for a single data series.
     * 
     * @param title The title of the chart.
     * @param xLabel The label for the x-axis (typically "Time").
     * @param yLabel The label for the y-axis (depends on the data).
     * @param results A 1D array containing simulation results where each row represents a time step.
     * @param startTime The start time of the simulation.
     * @param dt The time step between simulation points.
     */
    public void createChart(String title, String xLabel, String yLabel, double[] results, double startTime, double dt) {
        // Create a series for the data to be plotted
        XYSeries series = new XYSeries(title);
        for (int i = 0; i < results.length; i++) {
            double time = startTime + i * dt;
            series.add(time, results[i]);
        }

        // Add the series to a dataset
        XYSeriesCollection dataset = new XYSeriesCollection();
        dataset.addSeries(series);

        // Create the chart using JFreeChart
        JFreeChart chart = ChartFactory.createXYLineChart(
                title,  // chart title
                xLabel, // x-axis label
                yLabel, // y-axis label
                dataset // data
        );

        // Display the chart in a new window
        JFrame frame = new JFrame(title);
        frame.setDefaultCloseOperation(JFrame.DISPOSE_ON_CLOSE);
        frame.add(new ChartPanel(chart));
        frame.pack();
        frame.setVisible(true);
    }

    /**
     * Creates a simple XY line chart for motor command data.
     * 
     * @param title The title of the chart.
     * @param xLabel The label for the x-axis (typically "Time").
     * @param yLabel The label for the y-axis (typically "Motor Signal Voltage").
     * @param results A list containing motor command values.
     * @param startTime The start time of the simulation.
     * @param dt The time step between simulation points.
     */
    public void createCommandChart(String title, String xLabel, String yLabel, ArrayList<Double> results, double startTime, double dt) {
        // Create a series for the data to be plotted
        XYSeries series = new XYSeries(title);
        for (int i = 0; i < results.size(); i++) {
            double time = startTime + i * dt; // Fixed time calculation
            series.add(time, results.get(i));
        }

        // Add the series to a dataset
        XYSeriesCollection dataset = new XYSeriesCollection();
        dataset.addSeries(series);

        // Create the chart using JFreeChart
        JFreeChart chart = ChartFactory.createXYLineChart(
                title,  // chart title
                xLabel, // x-axis label
                yLabel, // y-axis label
                dataset // data
        );

        // Display the chart in a new window
        JFrame frame = new JFrame(title);
        frame.setDefaultCloseOperation(JFrame.DISPOSE_ON_CLOSE);
        frame.add(new ChartPanel(chart));
        frame.pack();
        frame.setVisible(true);
    }

    /**
     * Creates an XY line chart for acceleration data based on the differences in velocity over time.
     * 
     * @param title The title of the chart.
     * @param xLabel The label for the x-axis (typically "Time").
     * @param yLabel The label for the y-axis (typically "Acceleration").
     * @param results A 2D array containing simulation results where each row represents a time step.
     * @param startTime The start time of the simulation.
     * @param dt The time step between simulation points.
     */
    public void createAccelerationChart(String title, String xLabel, String yLabel, double[][] results, double startTime, double dt) {
        // Create a series for the acceleration data
        XYSeries series = new XYSeries(title);
        for (int i = 1; i < results.length; i++) {
            double time = startTime + i * dt;
            double acceleration = (results[i][2] - results[i - 1][2]) / dt; // Calculate acceleration
            series.add(time, acceleration);
        }

        // Add the series to a dataset
        XYSeriesCollection dataset = new XYSeriesCollection();
        dataset.addSeries(series);

        // Create the chart using JFreeChart
        JFreeChart chart = ChartFactory.createXYLineChart(
                title,  // chart title
                xLabel, // x-axis label
                yLabel, // y-axis label
                dataset // data
        );

        // Display the chart in a new window
        JFrame frame = new JFrame(title);
        frame.setDefaultCloseOperation(JFrame.DISPOSE_ON_CLOSE);
        frame.add(new ChartPanel(chart));
        frame.pack();
        frame.setVisible(true);
    }

    /**
     * Creates a combined XY line chart with optional data series.
     * Allows the user to select which data series to plot.
     * 
     * @param title The title of the chart.
     * @param xLabel The label for the x-axis (typically "Time").
     * @param results A 2D array containing simulation results where each row represents a time step.
     * @param targets A 1D array of the targets for the system
     * @param startTime The start time of the simulation.
     * @param dt The time step between simulation points.
     * @param plotPosition Whether to include the position series in the chart.
     * @param plotError Whether to include the error series in the chart.
     * @param plotVelocity Whether to include the velocity series in the chart.
     * @param plotAcceleration Whether to include the acceleration series in the chart.
     * @param plotCurrent Whether to include the current series in the chart.
     * @param plotTarget Whether to include the target series in the chart.
     */
    public void createCombinedChart(String title, String xLabel, double[][] results, double[] targets, double startTime, double dt,
        boolean plotPosition, boolean plotError, boolean plotVelocity, boolean plotAcceleration,
        boolean plotCurrent, boolean plotTarget) {

        // Create a map for series with labels as keys
        Map<String, XYSeries> seriesMap = new LinkedHashMap<>();
        if (plotPosition) seriesMap.put("Position (m)", new XYSeries("Position (m)"));
        if (plotError) seriesMap.put("Error (m)", new XYSeries("Error (m)"));
        if (plotVelocity) seriesMap.put("Velocity (m/s)", new XYSeries("Velocity (m/s)"));
        if (plotAcceleration) seriesMap.put("Acceleration (m/s²)", new XYSeries("Acceleration (m/s²)"));
        if (plotCurrent) seriesMap.put("Current (A)", new XYSeries("Current (A)"));
        if (plotTarget) seriesMap.put("Target (m)", new XYSeries("Target (m)"));

        // Populate the series using a single loop
        for (int i = 0; i < results.length; i++) {
            double time = startTime + i * dt;
            if (plotPosition) seriesMap.get("Position (m)").add(time, results[i][0]);
            if (plotError) seriesMap.get("Error (m)").add(time, results[i][1]);
            if (plotVelocity) seriesMap.get("Velocity (m/s)").add(time, results[i][2]);
            if (plotAcceleration && i > 0) {
                double acceleration = (results[i][2] - results[i - 1][2]) / dt;
                seriesMap.get("Acceleration (m/s²)").add(time, acceleration);
            }
            if (plotCurrent) seriesMap.get("Current (A)").add(time, results[i][3]);
            if (plotTarget) {
                seriesMap.get("Target (m)").add(time, targets[i]);
            }
        }

        // Create the plot and add each dataset with its corresponding axis and renderer
        XYPlot plot = new XYPlot();
        int datasetIndex = 0;
        for (Map.Entry<String, XYSeries> entry : seriesMap.entrySet()) {
            XYSeriesCollection dataset = new XYSeriesCollection(entry.getValue());
            NumberAxis axis = new NumberAxis(entry.getKey());
            axis.setAutoRangeIncludesZero(false);
            axis.setRange(calculateAxisRange(entry.getValue()));
            XYLineAndShapeRenderer renderer = new XYLineAndShapeRenderer(true, false);
            
            plot.setDataset(datasetIndex, dataset);
            plot.setRenderer(datasetIndex, renderer);
            plot.setRangeAxis(datasetIndex, axis);
            datasetIndex++;
        }
        
        // Shared time (domain) axis for all datasets
        NumberAxis timeAxis = new NumberAxis(xLabel);
        timeAxis.setRange(startTime, startTime + (results.length - 1) * dt); // Ensure time axis spans 0 to 10
        plot.setDomainAxis(timeAxis);

        // Create and display the chart
        JFreeChart combinedChart = new JFreeChart(title, JFreeChart.DEFAULT_TITLE_FONT, plot, true);
        JFrame frame = new JFrame(title);
        frame.setDefaultCloseOperation(JFrame.DISPOSE_ON_CLOSE);
        frame.add(new ChartPanel(combinedChart));
        frame.pack();
        frame.setVisible(true);
    }

    /**
     * Helper method to calculate the axis range for a series.
     * 
     * @param series The series for which to calculate the axis range.
     * @return The range to be set for the axis.
     */
    private Range calculateAxisRange(XYSeries series) {
        double min = Double.MAX_VALUE;
        double max = Double.MIN_VALUE;
        for (int i = 0; i < series.getItemCount(); i++) {
            double value = series.getY(i).doubleValue();
            if (value < min) min = value;
            if (value > max) max = value;
        }

        // Handle case where series is empty or has a single value
        if (min == max) {
            min -= 1.0;
            max += 1.0;
        }

        // Add padding to the axis range
        double padding = (max - min) * 0.1;
        return new Range(min - padding, max + padding);
    }
}