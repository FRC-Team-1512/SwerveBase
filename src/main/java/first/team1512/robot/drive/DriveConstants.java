package first.team1512.robot.drive;

import first.team1512.robot.Ports;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class DriveConstants {
    private DriveConstants() {}

    public enum ModuleLocation {
        FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT
    }

    public static final int ODOMETRY_FREQUENCY = 250; // Hz
    public static final int SYSID_SIGNAL_FREQUENCY = 100; // Hz, signals only used for sysId
    
    public static final class Module {
        public static final double STEER_SENSOR_TO_MECHANISM_RATIO = 1.0/1.0;
        public static final double STEER_ROTOR_TO_SENSOR_RATIO = 287.0 / 11.0; // around 26.09

        public static final double DRIVE_SENSOR_TO_MECHANISM_RATIO = 6.03; // mk5n, R2

        public static final int STEER_SUPPLY_CURRENT_LIMIT = 40;
        public static final int STEER_STATOR_CURRENT_LIMIT = 60;
        public static final NeutralModeValue STEER_NEUTRAL_MODE = NeutralModeValue.Brake;
        public static final InvertedValue STEER_INVERTED = InvertedValue.CounterClockwise_Positive;

        public static final int DRIVE_SUPPLY_CURRENT_LIMIT = 60;
        public static final int DRIVE_STATOR_CURRENT_LIMIT = 100;
        public static final int DRIVE_PEAK_CURRENT_FORWARD = 80;
        public static final int DRIVE_PEAK_CURRENT_REVERSE = 80;
        public static final NeutralModeValue DRIVE_NEUTRAL_MODE = NeutralModeValue.Brake;

        public static final double FB_LENGTH = 0.55245; // 21.75 inches, 27 in frame
        public static final double LR_LENGTH = 0.55245; // 21.75 inches, 27 in frame
        public static final double BUMPER_FB_LENGTH = 0.8509; // estimate.
        public static final double BUMPER_LR_LENGTH = 0.8509;

        public static final SwerveModule.ModuleConfiguration FRONT_LEFT = new SwerveModule.ModuleConfiguration(
            "FrontLeft", ModuleLocation.FRONT_LEFT, new Translation2d(FB_LENGTH/2.0, LR_LENGTH/2.0), Rotation2d.fromRotations(0.0955), new CANBus(Ports.CanId.FL_STEER.port)
        );
        public static final SwerveModule.ModuleConfiguration FRONT_RIGHT = new SwerveModule.ModuleConfiguration(
            "FrontRight", ModuleLocation.FRONT_RIGHT, new Translation2d(FB_LENGTH/2.0, -LR_LENGTH/2.0), Rotation2d.fromRotations(0.2302), new CANBus(Ports.CanId.FR_STEER.port)
        );
        public static final SwerveModule.ModuleConfiguration BACK_LEFT = new SwerveModule.ModuleConfiguration(
            "BackLeft", ModuleLocation.BACK_LEFT, new Translation2d(-FB_LENGTH/2.0, LR_LENGTH/2.0), Rotation2d.fromRotations(-0.1323), new CANBus(Ports.CanId.BL_STEER.port)
        );
        public static final SwerveModule.ModuleConfiguration BACK_RIGHT = new SwerveModule.ModuleConfiguration(
            "BackRight", ModuleLocation.BACK_RIGHT, new Translation2d(-FB_LENGTH/2.0, -LR_LENGTH/2.0), Rotation2d.fromRotations(-0.0169), new CANBus(Ports.CanId.BR_STEER.port)
        );
    }

    public static final class Chassis {

    }

    public static final class Tunable {

        public static final double EVASIVE_MANEUVER_OMEGA = 2.0;


        // test numbers based on VelocityVoltage, will be tuned.
        public static final double STEER_KS = 0.31;
        public static final double STEER_KV = 2.58;
        public static final double STEER_KA = 0.33; // from sysid.
        public static final double STEER_KP = 113.0;
        public static final double STEER_KI = 0.0;
        public static final double STEER_KD = 5.0;
        public static final double STEER_MM_CRUISE_VELOCITY = 0.0;
        public static final double STEER_MM_EXPO_KV = 3.1;
        public static final double STEER_MM_EXPO_KA = 0.38;

        public static final double DRIVE_KS = 3.0;
        public static final double DRIVE_KV = 0.078;
        public static final double DRIVE_KA = 0.0; // 1.30 use this only when accelerating with useAccel
        public static final double DRIVE_KP = 16.6;
        public static final double DRIVE_KI = 0.0;
        public static final double DRIVE_KD = 0.0;

        public static final double HEADING_KP = 6.7;
        public static final double HEADING_KD = 0.0;
        public static final double HEADING_MAX_SPEED_RAD_PER_SEC = 6.0;
        public static final double HEADING_MAX_DECEL_RAD_PER_SEC_SQ = 15.0;

        public static final double AUTO_TRANSLATION_KP = 0.5;
        public static final double AUTO_TRANSLATION_KI = 0.0;
        public static final double AUTO_TRANSLATION_KD = 0.0;
        public static final double AUTO_ROTATION_KP = 0.5;
        public static final double AUTO_ROTATION_KI = 0.0;
        public static final double AUTO_ROTATION_KD = 0.0;

        public static final double WHEEL_DIAMETER_METERS = 0.1016; // 4 inches, referred from preferences
    }
}
