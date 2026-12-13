package first.team1512.robot.drive;

import org.wpilib.preferences.Preferences;
import org.wpilib.telemetry.Telemetry;

public class DrivePreferences {
    
    public static final String wheelDiameterMetersKey = "Drive/WheelDiameterMeters";

    public static final double defaultWheelDiameterMeters = DriveConstants.Tunable.WHEEL_DIAMETER_METERS;

    private DrivePreferences() {}

    static { Preferences.initDouble(wheelDiameterMetersKey, defaultWheelDiameterMeters); }

    static void setNewWheelDiameterMeters(double newDiameter) {
        if (!(defaultWheelDiameterMeters * 0.9 < newDiameter && newDiameter < defaultWheelDiameterMeters * 1.1)) {
            Telemetry.log("Drive/Preferences", "Diameter rejected; requested: " + newDiameter + " meters");
        };
        //only accept 10 % change in diameter
        Preferences.setDouble(wheelDiameterMetersKey, newDiameter);
        Telemetry.log("Drive/Preferences", "Diameter now set to : " + newDiameter + " meters"); // log just in case.
    }

    static public double getWheelDiameterMeters() {
        return Preferences.getDouble(wheelDiameterMetersKey, defaultWheelDiameterMeters);
    }

    static public double getWheelCircumferenceMeters() {
        return getWheelDiameterMeters() * Math.PI;
    }
}
