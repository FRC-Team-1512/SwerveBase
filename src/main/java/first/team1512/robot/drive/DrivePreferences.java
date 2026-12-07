package first.team1512.robot.drive;

import org.wpilib.preferences.Preferences;
import org.wpilib.telemetry.Telemetry;

public class DrivePreferences {
    
    public static final String wheelDiameterMetersKey = "Drive/WheelDiameterMeters";

    public static final double defaultWheelDiameterMeters = DriveConstants.Tunable.WHEEL_DIAMETER_METERS;

    public DrivePreferences() {
        Preferences.initDouble(wheelDiameterMetersKey, defaultWheelDiameterMeters);
    }

    void setNewWheelDiameterMeters(double newDiameter) {
        Preferences.setDouble(wheelDiameterMetersKey, newDiameter); // implement safety check later.
        Telemetry.log("Drive/Preferences", "Diameter now set to : " + newDiameter + " meters"); // log just in case.
    }

    public double getWheelDiameterMeters() {
        return Preferences.getDouble(wheelDiameterMetersKey, defaultWheelDiameterMeters);
    }

    public double getWheelCircumferenceMeters() {
        return getWheelDiameterMeters() * Math.PI;
    }
}
