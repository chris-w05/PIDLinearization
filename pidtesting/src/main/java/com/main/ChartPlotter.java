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
 * It uses the JFreeChart library to create line charts displaying data such as position, error, velocity, and acceleration over time.
 */
class ChartPlotter {

    /**
     * Creates a simple XY line chart for a single data series.
     * 
     * @param title The title of the chart.
     * @param xLabel The label for the x-axis (typically "Time").
     * @param yLabel The label for the y-axis (depends on the data).
     * @param results A 1D array containing simulation results where each row represents a time step.
     * @param times A 1D array of times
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
        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        frame.add(new ChartPanel(chart));
        frame.pack();
        frame.setVisible(true);
    }

    /**
     * Creates a simple XY line chart for a single data series.
     * 
     * @param title The title of the chart.
     * @param xLabel The label for the x-axis (typically "Time").
     * @param yLabel The label for the y-axis (depends on the data).
     * @param results A 1D array containing simulation results where each row represents a time step.
     * @param times A 1D array of times
     */
    public void createCommandChart(String title, String xLabel, String yLabel, ArrayList<Double> results, double startTime, double dt) {
        // Create a series for the data to be plotted
        XYSeries series = new XYSeries(title);
        for (int i = 0; i < results.size(); i+=4) {
            double time = startTime + i * dt/4;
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
        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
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
        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        frame.add(new ChartPanel(chart));
        frame.pack();
        frame.setVisible(true);
    }

    /**
     * Creates a combined XY line chart displaying multiple data series (position, error, velocity, and acceleration).
     * 
     * @param title The title of the chart.
     * @param xLabel The label for the x-axis (typically "Time").
     * @param results A 2D array containing simulation results where each row represents a time step.
     * @param startTime The start time of the simulation.
     * @param dt The time step between simulation points.
     */
    public void createCombinedChart(String title, String xLabel, double[][] results, double startTime, double dt) {
        // Create separate series for each data type
        XYSeries positionSeries = new XYSeries("Position (y)");
        XYSeries errorSeries = new XYSeries("Accumulated Error (a)");
        XYSeries velocitySeries = new XYSeries("Velocity (b)");
        XYSeries accelerationSeries = new XYSeries("Acceleration");

        // Populate the series with data
        for (int i = 0; i < results.length; i++) {
            double time = startTime + i * dt;
            positionSeries.add(time, results[i][0]);
            errorSeries.add(time, results[i][1]);
            velocitySeries.add(time, results[i][2]);
            if (i > 0) {
                double acceleration = (results[i][2] - results[i - 1][2]) / dt; // Calculate acceleration
                accelerationSeries.add(time, acceleration);
            }
        }

        // Create datasets for each series
        XYSeriesCollection positionDataset = new XYSeriesCollection(positionSeries);
        XYSeriesCollection errorDataset = new XYSeriesCollection(errorSeries);
        XYSeriesCollection velocityDataset = new XYSeriesCollection(velocitySeries);
        XYSeriesCollection accelerationDataset = new XYSeriesCollection(accelerationSeries);

        // Create axes for each data type
        NumberAxis positionAxis = new NumberAxis("Position (y)");
        positionAxis.setAutoRangeIncludesZero(false); 
        positionAxis.setRange(calculateAxisRange(positionSeries));

        NumberAxis errorAxis = new NumberAxis("Accumulated Error (a)");
        errorAxis.setAutoRangeIncludesZero(false);
        errorAxis.setRange(calculateAxisRange(errorSeries));

        NumberAxis velocityAxis = new NumberAxis("Velocity (b)");
        velocityAxis.setAutoRangeIncludesZero(false);
        velocityAxis.setRange(calculateAxisRange(velocitySeries));

        NumberAxis accelerationAxis = new NumberAxis("Acceleration");
        accelerationAxis.setAutoRangeIncludesZero(false);
        accelerationAxis.setRange(calculateAxisRange(accelerationSeries));

        // Set up renderers for each dataset
        XYLineAndShapeRenderer renderer1 = new XYLineAndShapeRenderer(true, false);
        XYLineAndShapeRenderer renderer2 = new XYLineAndShapeRenderer(true, false);
        XYLineAndShapeRenderer renderer3 = new XYLineAndShapeRenderer(true, false);
        XYLineAndShapeRenderer renderer4 = new XYLineAndShapeRenderer(true, false);

        // Create the plot and add datasets with corresponding renderers
        XYPlot plot = new XYPlot();
        plot.setDataset(0, positionDataset);
        plot.setRenderer(0, renderer1);
        plot.setRangeAxis(0, positionAxis);

        plot.setDataset(1, errorDataset);
        plot.setRenderer(1, renderer2);
        plot.setRangeAxis(1, errorAxis);

        plot.setDataset(2, velocityDataset);
        plot.setRenderer(2, renderer3);
        plot.setRangeAxis(2, velocityAxis);

        plot.setDataset(3, accelerationDataset);
        plot.setRenderer(3, renderer4);
        plot.setRangeAxis(3, accelerationAxis);

        // Shared time axis for all plots
        NumberAxis timeAxis = new NumberAxis(xLabel);
        plot.setDomainAxis(timeAxis);

        // Create the chart using JFreeChart
        JFreeChart combinedChart = new JFreeChart(title, JFreeChart.DEFAULT_TITLE_FONT, plot, true);

        // Display the chart in a new window
        JFrame frame = new JFrame(title);
        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        frame.add(new ChartPanel(combinedChart));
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
     * @param startTime The start time of the simulation.
     * @param dt The time step between simulation points.
     * @param plotPosition Whether to include the position series in the chart.
     * @param plotError Whether to include the error series in the chart.
     * @param plotVelocity Whether to include the velocity series in the chart.
     * @param plotAcceleration Whether to include the acceleration series in the chart.
     */
    public void createCombinedChart(String title, String xLabel, double[][] results, double startTime, double dt,
        boolean plotPosition, boolean plotError, boolean plotVelocity, boolean plotAcceleration,
        boolean plotMotorPosition, boolean plotMotorVelocity) {

    // Create a map for series with labels as keys
    Map<String, XYSeries> seriesMap = new LinkedHashMap<String, XYSeries>();
    if (plotPosition) seriesMap.put("Position (y)", new XYSeries("Position (y)"));
    if (plotError) seriesMap.put("Accumulated Error (a)", new XYSeries("Accumulated Error (a)"));
    if (plotVelocity) seriesMap.put("Velocity (b)", new XYSeries("Velocity (b)"));
    if (plotAcceleration) seriesMap.put("Acceleration", new XYSeries("Acceleration"));
    if (plotMotorPosition) seriesMap.put("Motor Position", new XYSeries("Motor Position"));
    if (plotMotorVelocity) seriesMap.put("Motor Velocity", new XYSeries("Motor Velocity"));

    // Populate the series using a single loop
    for (int i = 0; i < results.length; i++) {
        double time = startTime + i * dt;
        if (plotPosition) seriesMap.get("Position (y)").add(time, results[i][0]);
        if (plotError) seriesMap.get("Accumulated Error (a)").add(time, results[i][1]);
        if (plotVelocity) seriesMap.get("Velocity (b)").add(time, results[i][2]);
        if (plotAcceleration && i > 0) {
            double acceleration = (results[i][2] - results[i - 1][2]) / dt;
            seriesMap.get("Acceleration").add(time, acceleration);
        }
        if (plotMotorPosition) seriesMap.get("Motor Position").add(time, results[i][3]);
        if (plotMotorVelocity) seriesMap.get("Motor Velocity").add(time, results[i][4]);
    }

    // Create the plot and add each dataset with its corresponding axis and renderer
    XYPlot plot = new XYPlot();
    int datasetIndex = 0;
    for (Map.Entry<String, XYSeries> entry : seriesMap.entrySet()) {
        XYSeriesCollection dataset = new XYSeriesCollection(entry.getValue());
        NumberAxis axis = new NumberAxis(entry.getKey());
        axis.setAutoRangeIncludesZero(false);
        axis.setRange(calculateAxisRange(entry.getValue())); // Assumes calculateAxisRange returns a Range
        XYLineAndShapeRenderer renderer = new XYLineAndShapeRenderer(true, false);
        
        plot.setDataset(datasetIndex, dataset);
        plot.setRenderer(datasetIndex, renderer);
        plot.setRangeAxis(datasetIndex, axis);
        datasetIndex++; // Ensure each series gets a unique index
    }
    
    // Shared time (domain) axis for all datasets
    NumberAxis timeAxis = new NumberAxis(xLabel);
    plot.setDomainAxis(timeAxis);

    // Create and display the chart
    JFreeChart combinedChart = new JFreeChart(title, JFreeChart.DEFAULT_TITLE_FONT, plot, true);
    JFrame frame = new JFrame(title);
    frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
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

        // Add padding to the axis range
        double padding = (max - min) * 0.1;
        return new Range(min - padding, max + padding);
    }
}
