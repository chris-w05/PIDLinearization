package com.main;

import java.io.IOException;

import javax.swing.JFrame;

import org.jfree.chart.ChartFactory;
import org.jfree.chart.ChartPanel;
import org.jfree.chart.JFreeChart;
import org.jfree.data.xy.XYSeries;
import org.jfree.data.xy.XYSeriesCollection;


public class Motor {
    // Units
    private double kT;            // Nm/A
    private double kV;            // radians/(second*volt)
    private double iFree;         // Amp
    private double resistance;    // Ohm
    private double currentLimit = 40;        // Amp
    private final double vFree = 12;    //Volts

    // Additional fields for JSON
    private String name;
    private Measurement freeSpeed;
    private double dampingCoeff = 0; //damping 
    private Measurement stallTorque;
    private Measurement stallCurrent;
    private Measurement freeCurrent;
    private Measurement weight;
    private Measurement diameter;
    private String url;
    private Measurement controllerWeight;
    private Measurement moi;
    private double[] state = new double[2] ; // [angular velocity, current]

    private final ODENoTarget motorKinematics = new ODENoTarget() {
        @Override
        public double[] compute(double[] state, double target, double time) {
            return compute(state, time); // delegate to 2-arg version
        }

        @Override
        public double[] compute(double[] state, double time) {
            double omega = state[0];
            double current = state[1];

            double b = dampingCoeff;
            double J = 2.63e-5;
            double L = 8e-6;

            double[] result = new double[2];
            result[0] = (-omega * b + kT * current) / J;
            result[1] = (-kV * omega - resistance * current) / L;
            return result;
        }
    };

    private final RK4Solver motorSolver = new RK4Solver(motorKinematics);


    // Constructor to initialize Motor object
    public Motor(double kT, double kV, double iFree, double resistance) {
        this.kT = kT;
        this.kV = kV;
        this.iFree = iFree;
        this.resistance = resistance;
    }

    // Constructor for Jackson JSON parsing
    public Motor() {
        this.kT = 0;
        this.kV = 0;
        this.iFree = 0;
        this.resistance = 0;
    }


    public void step(double dt) {
        // Use the RK4 solver to update the state
        state = motorSolver.step(state, 0.0, 0.0, dt);
    }


    public void setCurrentLimit(double limit) {
        this.currentLimit = limit;
    }

    public double torqueFromCurrent(double amperage) {
        return kT * (amperage - iFree);
    }

    //Deprecated
    public double torqueFromVoltage(double v_applied, double velocity) {
        double computedCurrent = (v_applied - velocity / kV) / resistance;
        // Clamp the current to the range [-currentLimit, currentLimit]
        computedCurrent = Math.max(-currentLimit, Math.min(computedCurrent, currentLimit));
    return kT * (computedCurrent - iFree);
}

    public double voltageFromTorque(double torque){
        double desired_i = torque/kT;
        return vFree * desired_i/freeCurrent.getMagnitude();
    }

    public double maxTorqueFromVel(double velocity){
        return  kT*maxCurrentFromVel(velocity);
    }

    public double controllerSignalFromTorque( double torque, double velocity){
        double maxTorque = maxTorqueFromVel(velocity);
        return Math.max( Math.min(torque/maxTorque, 1), -1);
    }

    public double maxCurrentFromVel(double velocity){
        return stallCurrent.getMagnitude() + velocity*(freeCurrent.getMagnitude() - stallCurrent.getMagnitude())/freeSpeed.getMagnitude();
    }

    public static void main(String[] args) throws IOException{
        //Debugging Torque curve
        double maxV = 10000;
        int numberPoints = 100;
        XYSeries series = new XYSeries("T vs V");
        Motor motor = MotorLoader.loadMotorByName("Kraken X60 (FOC)*");
        motor.setCurrentLimit(100);
        for( int i = 0; i < numberPoints; i ++ ){
            double velocity = maxV * i / numberPoints;
            series.add( velocity, motor.maxTorqueFromVel( velocity));
        }
        XYSeriesCollection dataset = new XYSeriesCollection();
        dataset.addSeries(series);

        JFreeChart chart = ChartFactory.createXYLineChart(
                "T vs V",
                "Velocity",
                "Torque",
                dataset
        );

        JFrame frame = new JFrame();
        frame.setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        frame.add(new ChartPanel(chart));
        frame.pack();
        frame.setVisible(true);

    }



    // Getters for the fields
    public String getName() {
        return name;
    }

    public Measurement getFreeSpeed() {
        return freeSpeed;
    }

    public Measurement getStallTorque() {
        return stallTorque;
    }

    public Measurement getStallCurrent() {
        return stallCurrent;
    }

    public Measurement getFreeCurrent() {
        return freeCurrent;
    }

    public Measurement getWeight() {
        return weight;
    }

    public Measurement getDiameter() {
        return diameter;
    }

    public String getUrl() {
        return url;
    }

    public double getResistance(){
        return resistance;
    }

    public double getDampingCoeff(){
        return dampingCoeff;
    }


    public Measurement getControllerWeight() {
        return controllerWeight;
    }

    public Measurement getmoi(){
        return moi;
    }

    public double getIFree(){
        return iFree;
    }

    public double getKT() {
        return kT;
    }

    public double getKV(){
        return kV;
    }

    public void setKT(double value){
        this.kT = value;
    }

    public void setKV(double value){
        this.kV = value;
    }

    public void setResistance(double value){
        this.resistance = value;
    }

    public void setDampingCoeff(double value){
        this.dampingCoeff = value;
    }

    public void setIFree(double value){
        this.iFree = value;
    }

    public void setMOI(double value, String unit){
        if (this.moi == null) {
            this.moi = new Measurement();
        }
        this.moi.magnitude = value;
        this.moi.unit = unit;
    }

    public void setMOI(double value){
        setMOI(value, "kg*m^2");
    }

    // Inner class for units
    public static class Measurement {
        private double magnitude;
        private String unit;

        // Getters
        public double getMagnitude() {
            return magnitude;
        }

        public String getUnit() {
            return unit;
        }
        
    }
}
