package first.team1512.robot.turt;

import java.util.function.Supplier;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.pathplanner.lib.config.ModuleConfig;

import first.team1512.robot.Constants;
import first.team1512.robot.Ports;
import first.team1512.robot.drive.DriveConstants;
import first.team1512.robot.drive.SwerveModule;
import first.team1512.robot.drive.SwerveModule.ModuleConfiguration;
import first.team1512.robot.util.ApplyConfig;

public class Turt extends SubsystemBase {
    private TalonFX motor;
    private CANcoder encoder;
    private PositionDutyCycle motorPosititionDutyCycle;
    private double targetMotorRotations;
    private StatusSignal<Angle> motorPosititonSignal;
    private Supplier<Rotation2d> getHeading;
    private Supplier<Pose2d> getPosition;

    public Turt(Supplier<Rotation2d> getHeading, Supplier<Pose2d> getPosition) {
        this.motor = new TalonFX(20, new CANBus(CANPort.CAN_S1));
        this.getHeading = getHeading;
        this.getPosition = getPosition;
    
        TalonFXConfiguration motor_config = new TalonFXConfiguration();

        motor_config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motor_config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        motor_config.Slot0.kP = 1;
        motor_config.Slot0.kI = 0;
        motor_config.Slot0.kD = 0;
        motor_config.Feedback.SensorToMechanismRatio = 1.0;    
        
        StatusCode apply_config = ApplyConfig.withRetry("Turt", () -> this.motor.getConfigurator().apply(motor_config));
        if (!apply_config.isOK()) {
            Telemetry.log("turt/config", "config failed!!");
        }

        this.motorPosititionDutyCycle = new PositionDutyCycle(0.0).withSlot(0);
        this.targetMotorRotations = 0;
        this.motorPosititonSignal = this.motor.getPosition();
    }

    public double rotation2dToRotations(Rotation2d rot) {
        return rot.getDegrees() / 360;
    }

    public Pose2d getTurtPosition() {
        Pose2d robotPose = this.getPosition.get();
        Telemetry.log("turt/pose", robotPose);
        Rotation2d rot = robotPose.getRotation();
        Pose2d turt_pose = new Pose2d(
            robotPose.getX() + Math.cos(rot.getRadians())*DriveConstants.Module.FB_LENGTH / 2, 
            robotPose.getY() + Math.sin(rot.getRadians())*DriveConstants.Module.FB_LENGTH / 2, 
            rot
        );
        Telemetry.log("turt/pose", turt_pose);
        return turt_pose;
    }

    public void setMotorAngleRotations(double AngleRotations) {
        targetMotorRotations = AngleRotations;
    }

    public double getMotorAngle() {
        return motorPosititonSignal.getValueAsDouble();
    }

    @Override
    public void periodic() {
        com.ctre.phoenix6.BaseStatusSignal.refreshAll(motorPosititonSignal);
        Pose2d turt_pose = getTurtPosition();
        Telemetry.log("turt/heading", turt_pose.getRotation());
        setMotorAngleRotations(
            -rotation2dToRotations(turt_pose.getRotation()) + 
            rotation2dToRotations(Rotation2d.fromRadians(Math.atan2(turt_pose.getY(), turt_pose.getX())))
        );
        updateState();
    }

    private void updateState() {
        this.motor.setControl(motorPosititionDutyCycle.withPosition(targetMotorRotations));
    }
}
