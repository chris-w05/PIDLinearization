package com.main;

import java.util.ArrayList;

class RK4Solver {
    private ODEFunction odeFunction;
    private ControlType mode;
    private FFFunction feedForwardFunction;
    private SystemForceFunction systemForcesFunc;
    private ForceMultiplicationFunction forceMultiplication;
    private ArrayList<Double> motorCommands;
    private double kP = 0;
    private double kI = 0;
    private double kD = 0;
    private double mass = 1;
    private Motor motor;
    private int num_motors;

    private ODEFunction positionODE = (input, target, time) -> {
        // Unpack state
        double y = input[0]; // Plant position
        double b = input[1]; // Plant velocity
        double a = input[2]; // Accumulated error
        double i = input[3]; // Motor current

        //Stability check: Prevent large state values
        if (Math.abs(y) > 1e6 || Math.abs(b) > 1e6 || Math.abs(i) > 1e6) {
            throw new IllegalStateException("Simulation unstable: state values too large at time " + time);
        }

        // Errors
        double error = target - y;
        double dError = -b; // Derivative of position error = -velocity

        // PID controller (position control) with corrected signs
        double signal = kP * error 
                        + kI * a 
                        + kD * dError 
                        + feedForwardFunction.compute(y, b, time);

        // Clamp signal to voltage supply
        double voltageLimit = 12.0;
        signal = Math.max(-voltageLimit, Math.min(voltageLimit, signal));
        motorCommands.add(signal);

        boolean notSaturated = Math.abs(signal) <= voltageLimit + 1e-12;
        boolean saturatingAgainstError = (signal > voltageLimit && error > 0) || (signal < -voltageLimit && error < 0);
        double da = (notSaturated || !saturatingAgainstError) ? error : 0.0;

        // Motor parameters
        double J_one = motor.getmoi().getMagnitude(); // Inertia per motor
        double R = motor.getResistance();
        double L = 8e-3;//8e-6;//59e-6; // Inductance from Kraken X60 specs (59 uH)
        double kT = motor.getKT();
        double kV = motor.getKV();
        double damping_one = motor.getDampingCoeff();

        // Force multiplication
        double fm = forceMultiplication.compute(y);

        // Coupled motor angular velocity
        double w = b * fm;

        // Reflected inertia and damping
        double J_ref = mass / (fm * fm);
        double J_total = num_motors * J_one + J_ref;
        double damping_total = num_motors * damping_one;

        // Reflected system forces
        double reflected = systemForcesFunc.compute(y, b, time) / fm;

        // Total electromagnetic torque
        double total_em_torque = num_motors * (kT * i);

        // Angular acceleration of motor
        double dw = (total_em_torque - damping_total * w + reflected) / J_total;

        // Plant acceleration
        double db = dw / fm;

        // Plant ODEs
        double dy = b;

        // Motor current ODE
        double di = (signal - kV * w - R * i) / L;

        return new double[]{dy, db, da, di};
    };

    private final ODEFunction velocityODE = (input, target, time) -> {
        // Unpack the state variables
        double y = input[0]; // Position
        double a = input[1]; // Error (accumulated)
        double b = input[2]; // Velocity

        // Stability check: Prevent large state values
        if (Math.abs(y) > 1e6 || Math.abs(b) > 1e6) {
            throw new IllegalStateException("Simulation unstable: state values too large at time " + time);
        }

        // State equations for the system
        double dy = b; // Position derivative is the velocity
        double forceMultiplier = forceMultiplication.compute(y);
        double da = (target - b); // Error term (target - current velocity)

        double systemForces = systemForcesFunc.compute(y, b, time);
        double maxForce = motor.maxTorqueFromVel(b * forceMultiplier) * forceMultiplier;
        double motorForce = forceMultiplier * Math.max(-maxForce / forceMultiplier, Math.min(
                (kP * (target - b) + kI * a + feedForwardFunction.compute(y, b, time)) / (1 + kD), maxForce / forceMultiplier)) * forceMultiplier;

        motorCommands.add(motor.controllerSignalFromTorque(motorForce / forceMultiplier, b * forceMultiplier));

        double db = (motorForce * num_motors + systemForces) / this.mass;

        return new double[]{dy, da, db};
    };

    public enum ControlType {
        POSITION,
        VELOCITY
    }

    public RK4Solver(ODEFunction odeFunction) {
        this.odeFunction = odeFunction;
        this.motorCommands = new ArrayList<>();
    }

    public RK4Solver(double kP, double kI, double kD, double mass, Motor motor,
                     FFFunction ff, SystemForceFunction sff, ForceMultiplicationFunction fmf,
                     int num_motors, ControlType mode) {
        this.mode = mode;
        this.feedForwardFunction = ff;
        this.systemForcesFunc = sff;
        this.forceMultiplication = fmf;
        this.kP = Math.max(0, kP);
        this.kI = Math.max(0, kI);
        this.kD = Math.max(0, kD);
        this.mass = Math.max(1e-6, mass);
        this.motor = motor;
        this.num_motors = Math.max(1, num_motors);
        this.motorCommands = new ArrayList<>();

        if (mode == null) {
            this.odeFunction = (input, target, time) -> new double[]{0, 0, 0};
        } else {
            switch (mode) {
                case POSITION:
                    this.odeFunction = positionODE;
                    break;
                case VELOCITY:
                    this.odeFunction = velocityODE;
                    break;
                default:
                    this.odeFunction = (input, target, time) -> new double[]{0, 0, 0};
                    break;
            }
        }
    }

    public RK4Solver(Motor motor, FFFunction ff, SystemForceFunction sff, ForceMultiplicationFunction fmf, ControlType mode) {
        this.mode = mode;
        this.feedForwardFunction = ff;
        this.systemForcesFunc = sff;
        this.forceMultiplication = fmf;
        this.motor = motor;
        this.num_motors = 1;
        this.motorCommands = new ArrayList<>();

        if (mode == null) {
            this.odeFunction = (input, target, time) -> new double[]{0, 0, 0};
        } else {
            switch (mode) {
                case POSITION:
                    this.odeFunction = positionODE;
                    break;
                case VELOCITY:
                    this.odeFunction = velocityODE;
                    break;
                default:
                    this.odeFunction = (input, target, time) -> new double[]{0, 0, 0};
                    break;
            }
        }
    }

    public void setParams(double kP, double kI, double kD, double mass) {
        this.kP = Math.max(0, kP);
        this.kI = Math.max(0, kI);
        this.kD = Math.max(0, kD);
        this.mass = Math.max(1e-6, mass);
    }

    public void setMode(ControlType mode) {
        this.mode = mode;
        if (mode == null) {
            this.odeFunction = (input, target, time) -> new double[]{0, 0, 0};
        } else {
            switch (mode) {
                case POSITION:
                    this.odeFunction = positionODE;
                    break;
                case VELOCITY:
                    this.odeFunction = velocityODE;
                    break;
                default:
                    this.odeFunction = (input, target, time) -> new double[]{0, 0, 0};
                    break;
            }
        }
    }

    public double[] step(double[] currentState, double target, double time, double dt) {
        double[] k1 = odeFunction.compute(currentState, target, time);
        double[] k2 = odeFunction.compute(add(currentState, mult(k1, dt / 2)), target, time + dt / 2);
        double[] k3 = odeFunction.compute(add(currentState, mult(k2, dt / 2)), target, time + dt / 2);
        double[] k4 = odeFunction.compute(add(currentState, mult(k3, dt)), target, time + dt);

        return add(currentState, mult(add(k1, mult(k2, 2), mult(k3, 2), k4), dt / 6));
    }

    public double[][] runSimulation(double[] initialState, double[] targets, double startTime, double endTime, double dt) {
        int steps = (int) Math.ceil((endTime - startTime) / dt);
        double[][] results = new double[steps][initialState.length];
        results[0] = initialState.clone();

        for (int i = 1; i < steps; i++) {
            double time = startTime + (i - 1) * dt; // Time at the start of the current step
            double target = targets[Math.min(i - 1, targets.length - 1)]; // Use target corresponding to current step
            results[i] = step(results[i - 1], target, time, dt);
        }

        return results;
    }

    private double[] add(double[]... arrays) {
        int length = arrays[0].length;
        double[] result = new double[length];
        for (double[] array : arrays) {
            for (int i = 0; i < length; i++) {
                result[i] += array[i];
            }
        }
        return result;
    }

    private double[] mult(double[] arr, double scalar) {
        double[] result = new double[arr.length];
        for (int i = 0; i < arr.length; i++) {
            result[i] = arr[i] * scalar;
        }
        return result;
    }

    public ArrayList<Double> getMotorCommands() {
        return motorCommands;
    }
}

@FunctionalInterface
interface ODEFunction {
    double[] compute(double[] state, double target, double time);
}

@FunctionalInterface
interface ODENoTarget extends ODEFunction {
    default double[] compute(double[] state, double time) {
        return compute(state, 0, time);
    }
}

@FunctionalInterface
interface FFFunction {
    double compute(double position, double velocity, double time);
}

@FunctionalInterface
interface SystemForceFunction {
    double compute(double position, double velocity, double time);
}

@FunctionalInterface
interface ForceMultiplicationFunction {
    double compute(double position);
}