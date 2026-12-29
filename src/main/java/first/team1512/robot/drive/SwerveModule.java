package first.team1512.robot.drive;

import first.team1512.robot.util.ApplyConfig;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleAcceleration;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.math.kinematics.SwerveModulePosition;

public class SwerveModule {
    private final TalonFX steerMotor;
    private final TalonFX driveMotor;
    private final CANcoder steerEncoder;
    private final ModuleConfiguration config;
    private final OdometrySignals odometrySignals;
    
    private final SwerveModuleAcceleration setpointAcceleration;
    private final SwerveModuleVelocity setpointVelocity;

    private final MotionMagicExpoVoltage steerRequest;
    private final VelocityTorqueCurrentFOC driveRequest;

    private double wheelCircumferenceMeters;

    private final VoltageOut steerSysIdRequest;
    private final TorqueCurrentFOC driveSysIdRequest;
    private final Rotation2d rotationSteerPosition;

    public SwerveModule(int steerCanId, int driveCanId, int encoderCanId, ModuleConfiguration config, double wheelCircumferenceMeters) {
        this.steerMotor = new TalonFX(steerCanId, config.canBus());
        this.driveMotor = new TalonFX(driveCanId, config.canBus());
        this.steerEncoder = new CANcoder(encoderCanId, config.canBus());
        this.config = config;
        this.odometrySignals = new OdometrySignals(steerMotor.getPosition(), steerMotor.getVelocity(), driveMotor.getPosition(), driveMotor.getVelocity());

        configure();

        setpointAcceleration = new SwerveModuleAcceleration();
        setpointVelocity = new SwerveModuleVelocity();

        steerRequest = new MotionMagicExpoVoltage(0);
        driveRequest = new VelocityTorqueCurrentFOC(0);

        this.wheelCircumferenceMeters = wheelCircumferenceMeters;

        steerSysIdRequest = new VoltageOut(0.0);
        driveSysIdRequest = new TorqueCurrentFOC(0.0).withDeadband(0.1);
        rotationSteerPosition = config.position.getAngle().orElseThrow().plus(Rotation2d.CCW_90DEG);
    }

    private void configure() {
        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
        encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        encoderConfig.MagnetSensor.withMagnetOffset(config.encoderOffset().getRotations());
        ApplyConfig.withRetry(config.moduleName() + " Encoder", () -> steerEncoder.getConfigurator().apply(encoderConfig));

        TalonFXConfiguration steerConfig = new TalonFXConfiguration();
        steerConfig.Feedback.withFusedCANcoder(steerEncoder);
        steerConfig.Feedback.SensorToMechanismRatio = DriveConstants.Module.STEER_SENSOR_TO_MECHANISM_RATIO;
        steerConfig.Feedback.RotorToSensorRatio = DriveConstants.Module.STEER_ROTOR_TO_SENSOR_RATIO;
        Slot0Configs steerSlot0 = steerConfig.Slot0;
        steerSlot0.kS = DriveConstants.Tunable.STEER_KS;
        steerSlot0.kV = DriveConstants.Tunable.STEER_KV;
        steerSlot0.kA = DriveConstants.Tunable.STEER_KA;
        steerSlot0.kP = DriveConstants.Tunable.STEER_KP;
        steerSlot0.kI = DriveConstants.Tunable.STEER_KI;
        steerSlot0.kD = DriveConstants.Tunable.STEER_KD;
        MotionMagicConfigs steerMotionMagic = steerConfig.MotionMagic;
        steerMotionMagic.MotionMagicCruiseVelocity = DriveConstants.Tunable.STEER_MM_CRUISE_VELOCITY;
        steerMotionMagic.MotionMagicExpo_kV = DriveConstants.Tunable.STEER_MM_EXPO_KV;
        steerMotionMagic.MotionMagicExpo_kA = DriveConstants.Tunable.STEER_MM_EXPO_KA;
        steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
        steerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        steerConfig.CurrentLimits.SupplyCurrentLimit = DriveConstants.Module.STEER_SUPPLY_CURRENT_LIMIT;
        steerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        steerConfig.CurrentLimits.StatorCurrentLimit = DriveConstants.Module.STEER_STATOR_CURRENT_LIMIT;
        steerConfig.MotorOutput.NeutralMode = DriveConstants.Module.STEER_NEUTRAL_MODE;
        steerConfig.MotorOutput.Inverted = DriveConstants.Module.STEER_INVERTED;
        ApplyConfig.withRetry(config.moduleName() + " Steer", () -> steerMotor.getConfigurator().apply(steerConfig));

        TalonFXConfiguration driveConfig = new TalonFXConfiguration();
        driveConfig.Feedback.SensorToMechanismRatio = DriveConstants.Module.DRIVE_SENSOR_TO_MECHANISM_RATIO;
        Slot0Configs driveSlot0 = driveConfig.Slot0;
        driveSlot0.kS = DriveConstants.Tunable.DRIVE_KS;
        driveSlot0.kV = DriveConstants.Tunable.DRIVE_KV;
        driveSlot0.kA = DriveConstants.Tunable.DRIVE_KA;
        driveSlot0.kP = DriveConstants.Tunable.DRIVE_KP;
        driveSlot0.kI = DriveConstants.Tunable.DRIVE_KI;
        driveSlot0.kD = DriveConstants.Tunable.DRIVE_KD;
        driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        driveConfig.CurrentLimits.SupplyCurrentLimit = DriveConstants.Module.DRIVE_SUPPLY_CURRENT_LIMIT;
        driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        driveConfig.CurrentLimits.StatorCurrentLimit = DriveConstants.Module.DRIVE_STATOR_CURRENT_LIMIT;
        driveConfig.MotorOutput.NeutralMode = DriveConstants.Module.DRIVE_NEUTRAL_MODE;
        ApplyConfig.withRetry(config.moduleName() + " Drive", () -> driveMotor.getConfigurator().apply(driveConfig));

        BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.ODOMETRY_FREQUENCY, odometrySignals.all());
        BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.SYSID_SIGNAL_FREQUENCY, 
            steerMotor.getTorqueCurrent(), steerMotor.getMotorVoltage(),
            driveMotor.getTorqueCurrent(), driveMotor.getMotorVoltage()
        );
        BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.SYSID_SIGNAL_FREQUENCY, 
            steerEncoder.getPosition(), steerEncoder.getVelocity()
        ); // just in case. same rate with sysid, which is adequate.
        ParentDevice.optimizeBusUtilizationForAll(steerMotor, driveMotor, steerEncoder);
    }

    public void setVelocity(SwerveModuleVelocity velocity) {
        setTarget(velocity, new SwerveModuleAcceleration());
    }

    public void setTarget(SwerveModuleVelocity velocity, SwerveModuleAcceleration acceleration) {
        setpointVelocity.velocity = velocity.velocity;
        setpointVelocity.angle = velocity.angle;
        setpointAcceleration.acceleration = acceleration.acceleration;
        setpointAcceleration.angle = acceleration.angle;
    }

    void updateSignals() {
        BaseStatusSignal.refreshAll(odometrySignals.all());
    }

    public void setWheelCircumferenceMeters(double wheelCircumferenceMeters) { this.wheelCircumferenceMeters = wheelCircumferenceMeters; }

    void periodic() {
        SwerveModuleVelocity optimized = setpointVelocity.optimize(getMeasuredSteerAngle());
        double optimizedRotation = optimized.angle.getRotations();
        double optimizedVelocity = optimized.velocity;
        double optimizedVelocityRps = optimizedVelocity / wheelCircumferenceMeters;

        double wheelAccel = setpointAcceleration.acceleration * setpointAcceleration.angle.minus(optimized.angle).getCos();
        double wheelAccelRpsPerSec = wheelAccel / wheelCircumferenceMeters;

        steerMotor.setControl(steerRequest.withPosition(optimizedRotation));
        driveMotor.setControl(driveRequest.withVelocity(optimizedVelocityRps).withAcceleration(wheelAccelRpsPerSec));
    }

    // use these only for sysId. do not call periodic on same loop.
    void overrideSteerControl(double steerVolts) { steerMotor.setControl(steerSysIdRequest.withOutput(steerVolts)); }
    void overrideSteerPosition(Rotation2d steerSetpoint) { steerMotor.setControl(steerRequest.withPosition(steerSetpoint.getRotations())); }
    void overrideSteerForRotation() { steerMotor.setControl(steerRequest.withPosition(rotationSteerPosition.getRotations())); }
    void overrideDriveControl(double driveAmps) { driveMotor.setControl(driveSysIdRequest.withOutput(driveAmps)); }

    TalonFXSimState getDriveSim() { return driveMotor.getSimState(); }
    TalonFXSimState getSteerSim() { return steerMotor.getSimState(); }
    CANcoderSimState getEncoderSim() { return steerEncoder.getSimState(); }

    public Rotation2d getMeasuredSteerAngle() {
        return Rotation2d.fromRotations(odometrySignals.steerPos().getValueAsDouble());
    }

    public SwerveModuleVelocity getMeasuredVelocity() {
        double metersPerSecond = odometrySignals.driveVel.getValueAsDouble() * wheelCircumferenceMeters;
        return new SwerveModuleVelocity(metersPerSecond, getMeasuredSteerAngle());
    }

    public Angle getDriveWheelPosition() {
        return odometrySignals.drivePos.getValue();
    }

    public boolean isHealthy() {
        return steerMotor.isConnected() && driveMotor.isConnected() && steerEncoder.isConnected();
    }

    public int getIndex() {
        return config.moduleLocation().ordinal();
    }

    public Translation2d getLocation() {
        return config.position();
    }

    public DriveConstants.ModuleLocation getModuleLocation() {
        return config.moduleLocation();
    }

    public SwerveModulePosition getMeasuredPosition() {
        double rotations = odometrySignals.drivePos.getValueAsDouble();
        double distanceMeters = rotations * wheelCircumferenceMeters;
        return new SwerveModulePosition(distanceMeters, getMeasuredSteerAngle());
    }

    public Rotation2d getEncoderOffset() {
        return config.encoderOffset;
    }

    OdometrySignals getOdometrySignals() {
        return odometrySignals;
    }

    public record ModuleConfiguration(
        String moduleName, 
        DriveConstants.ModuleLocation moduleLocation, 
        Translation2d position, 
        Rotation2d encoderOffset, 
        CANBus canBus) {}

    record OdometrySignals(
        StatusSignal<Angle> steerPos,
        StatusSignal<AngularVelocity> steerVel,
        StatusSignal<Angle> drivePos,
        StatusSignal<AngularVelocity> driveVel) {
            BaseStatusSignal[] all() {
                return new BaseStatusSignal[] { steerPos, steerVel, drivePos, driveVel };
            }
        }
}