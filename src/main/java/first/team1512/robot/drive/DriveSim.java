package first.team1512.robot.drive;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;

public class DriveSim {
    private final ModuleSim[] modules = new ModuleSim[4];
    private final Pigeon2SimState gyro;
    private final SwerveDriveKinematics kinematics;
    private Pose2d truePose;
    private final Notifier loop = new Notifier(this::update);

    double lastTime;
    double yaw;
    
    public DriveSim(SwerveModule[] modules, Pigeon2 gyro, SwerveDriveKinematics kinematics) {
        for (int i = 0; i < 4; ++i) {
            this.modules[i] = new ModuleSim(modules[i].getDriveSim(), modules[i].getSteerSim(), modules[i].getEncoderSim(), modules[i].getEncoderOffset().getRotations());
        }
        this.gyro = gyro.getSimState();
        this.kinematics = kinematics;
        truePose = new Pose2d();
        yaw = truePose.getRotation().getRadians();
    }

    void start() {
        lastTime = Timer.getTimestamp();
        loop.startPeriodic(0.004); // seconds, 250 Hz
    }

    private void update() {
        double now = Timer.getTimestamp();
        double dt = now - lastTime;
        lastTime = now;

        SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; ++i) {
            modules[i].periodic(dt, 12); // 12V battery supply, should implement battery voltage
            velocities[i] = modules[i].velocity();
        }

        ChassisVelocities v = kinematics.toChassisVelocities(velocities);
        truePose = truePose.plus(new Twist2d(v.vx * dt, v.vy * dt, v.omega * dt).exp());
        yaw += v.omega * dt;
        gyro.setSupplyVoltage(12); // really necessary???
        gyro.setRawYaw(Math.toDegrees(yaw));
        gyro.setAngularVelocityZ(Math.toDegrees(v.omega));

        Telemetry.log("Drive/simPose", truePose);
    }

    class ModuleSim {
        private final TalonFXSimState drive, steer;
        private final CANcoderSimState encoder;
        private final DCMotorSim driveModel;
        private final DCMotorSim steerModel;

        ModuleSim(TalonFXSimState drive, TalonFXSimState steer, CANcoderSimState encoder, double encoderOffset) {
            this.drive = drive;
            this.steer = steer;
            this.encoder = encoder;
            this.encoder.SensorOffset = encoderOffset;

            driveModel = new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(DCMotor.getKrakenX60Foc(1), 0.026, DriveConstants.Module.DRIVE_SENSOR_TO_MECHANISM_RATIO), 
                                DCMotor.getKrakenX60Foc(1));
            steerModel = new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(DCMotor.getKrakenX44Foc(1), 0.01, DriveConstants.Module.STEER_ROTOR_TO_SENSOR_RATIO), 
                                DCMotor.getKrakenX44Foc(1));

            this.drive.setMotorType(TalonFXSimState.MotorType.KrakenX60);
            this.steer.setMotorType(TalonFXSimState.MotorType.KrakenX44);
        }

        void periodic(double dt, double volts) {
            step(drive, driveModel, DriveConstants.Module.DRIVE_SENSOR_TO_MECHANISM_RATIO, dt, volts);
            step(steer, steerModel, DriveConstants.Module.STEER_ROTOR_TO_SENSOR_RATIO, dt, volts);
            encoder.setSupplyVoltage(volts);
            encoder.setRawPosition(Radians.of(steerModel.getAngularPosition()));
            encoder.setVelocity(RadiansPerSecond.of(steerModel.getAngularVelocity()));
        }

        private static void step(
                TalonFXSimState m, DCMotorSim p, double ratio, double dt, double volts) {
            m.setSupplyVoltage(volts);
            p.setInputVoltage(m.getMotorVoltage());
            p.update(dt);
            m.setRawRotorPosition(Radians.of(p.getAngularPosition() * ratio));
            m.setRotorVelocity(RadiansPerSecond.of(p.getAngularVelocity() * ratio));
        }

        SwerveModuleVelocity velocity() {
            return new SwerveModuleVelocity(
                driveModel.getAngularVelocity() * (DriveConstants.Tunable.WHEEL_DIAMETER_METERS / 2.0),
                new Rotation2d(steerModel.getAngularPosition())
            );
        }
    }
}
