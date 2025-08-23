package com.main;

import java.io.File;
import java.io.IOException;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;

import com.fasterxml.jackson.databind.ObjectMapper;

public class MotorLoader {
    public static List<Motor> loadMotors() throws IOException {
        Path currentPath = Paths.get("").toAbsolutePath();
        String filePath = currentPath + "/pidtesting/src/main/java/com/main/motors.json";
        ObjectMapper mapper = new ObjectMapper();
        return mapper.readValue(new File(filePath), mapper.getTypeFactory().constructCollectionType(List.class, Motor.class));
    }

    public static Motor loadMotorByName(String motorName) throws IOException {
        // Assumes the motor is using 12V

        List<Motor> motors = loadMotors();
        Motor output = motors.stream()
                .filter(motor -> motor.getName().equalsIgnoreCase(motorName))
                .findFirst().get();
        double kT = output.getStallTorque().getMagnitude() / output.getStallCurrent().getMagnitude();
        double kV = output.getFreeSpeed().getMagnitude() / 12;
        double resistance = 12 / output.getStallCurrent().getMagnitude();
        output.setKT(kT);
        output.setKV(kV); // ASSUMES A 12V DYNO
        output.setResistance(resistance);
        output.setDampingCoeff(kT * output.getIFree() / output.getFreeSpeed().getMagnitude());
        // Try to load angular momentum, set to default if missing
        Motor.Measurement moi = output.getmoi(); //MOMent of intertia
        if (moi == null) {
            // Set to predetermined default value, e.g., 0.0001
            output.setMOI(.0000263, "kg*m^2");
        }

        return output;
    }
}