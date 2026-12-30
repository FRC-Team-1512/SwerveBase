package first.team1512.robot.drive;

import first.team1512.robot.Constants;
import first.team1512.robot.Ports;
import first.team1512.robot.drive.DriveState.Linear;
import first.team1512.robot.drive.DriveState.Rotation;
import first.team1512.robot.drive.DriveState.Steer;
import first.team1512.robot.drive.vision.LimeLightCameras;
import first.team1512.robot.util.AllianceUtil;
import first.team1512.robot.util.SqrtController;

import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.kinematics.SwerveModuleAcceleration;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.limelightvision.PoseEstimate;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.auto.AutoBuilder;

public class Drivetrain extends SubsystemBase {
    private final SwerveModule[] modules;
    private final Pigeon2 gyro;

    private final GyroSignals gyroSignals;

    private final DriveStateMachine stateMachine;
    private DriveState currentState;

    private ChassisVelocities setpointChassisVelocities;
    private DriveFeedforwards driveFeedforwards;

    private SwerveModulePosition[] measuredModulePositions;

    private final SwerveDriveKinematics kinematics;
    private final SwerveDrivePoseEstimator odometry;
    private final LimeLightCameras llCameras;

    private final SqrtController headingController;

    private double sysIdInput = 0.0;

    private static final DriveFeedforwards ZERO_FF = DriveFeedforwards.zeros(4);

    private final DriveSim sim;

    public Drivetrain() {
        modules = new SwerveModule[4];
        modules[DriveConstants.ModuleLocation.FRONT_LEFT.ordinal()]
            = new SwerveModule(Ports.CanId.FL_STEER.id, Ports.CanId.FL_DRIVE.id, Ports.CanId.FL_ENCODER.id, DriveConstants.Module.FRONT_LEFT, DrivePreferences.getWheelCircumferenceMeters());
        modules[DriveConstants.ModuleLocation.FRONT_RIGHT.ordinal()]
            = new SwerveModule(Ports.CanId.FR_STEER.id, Ports.CanId.FR_DRIVE.id, Ports.CanId.FR_ENCODER.id, DriveConstants.Module.FRONT_RIGHT, DrivePreferences.getWheelCircumferenceMeters());
        modules[DriveConstants.ModuleLocation.BACK_LEFT.ordinal()]
            = new SwerveModule(Ports.CanId.BL_STEER.id, Ports.CanId.BL_DRIVE.id, Ports.CanId.BL_ENCODER.id, DriveConstants.Module.BACK_LEFT, DrivePreferences.getWheelCircumferenceMeters());
        modules[DriveConstants.ModuleLocation.BACK_RIGHT.ordinal()]
            = new SwerveModule(Ports.CanId.BR_STEER.id, Ports.CanId.BR_DRIVE.id, Ports.CanId.BR_ENCODER.id, DriveConstants.Module.BACK_RIGHT, DrivePreferences.getWheelCircumferenceMeters());
        gyro = new Pigeon2(Ports.CanId.PIGEON.id, new CANBus(Ports.CanId.PIGEON.port));
        
        gyroSignals = new GyroSignals(gyro.getYaw(), gyro.getAngularVelocityZWorld());
        configureSignals();

        stateMachine = new DriveStateMachine();
        currentState = stateMachine.getState();

        setpointChassisVelocities = new ChassisVelocities();
        driveFeedforwards = ZERO_FF;

        measuredModulePositions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; ++i) { measuredModulePositions[i] = modules[i].getMeasuredPosition(); }

        kinematics = new SwerveDriveKinematics(
            DriveConstants.Module.FRONT_LEFT.position(),
            DriveConstants.Module.FRONT_RIGHT.position(),
            DriveConstants.Module.BACK_LEFT.position(),
            DriveConstants.Module.BACK_RIGHT.position()
        );

        odometry = new SwerveDrivePoseEstimator(kinematics, getGyroHeading(), measuredModulePositions, Pose2d.ZERO);

        llCameras = new LimeLightCameras();

        headingController = new SqrtController(DriveConstants.Tunable.HEADING_MAX_DECEL_RAD_PER_SEC_SQ, DriveConstants.Tunable.HEADING_MAX_SPEED_RAD_PER_SEC, DriveConstants.Tunable.HEADING_KP)
            .withErrorDeadband(Math.toRadians(1.0))
            .withSmoothingFactorP(8)
            .withAccelLeadTime(0.05);

        RobotConfig config = null;
        try { config = RobotConfig.fromGUISettings(); } catch (Exception e) { e.printStackTrace(); }
        AutoBuilder.configure(
            this::getPose,
            this::resetPose,
            this::getRobotRelativeMeasuredVelocities,
            (speeds, ff) -> driveAutomatedRobot(speeds, ff),
            new PPHolonomicDriveController( new PIDConstants(DriveConstants.Tunable.AUTO_TRANSLATION_KP,
                                                            DriveConstants.Tunable.AUTO_TRANSLATION_KI,
                                                            DriveConstants.Tunable.AUTO_TRANSLATION_KD),
                                            new PIDConstants(DriveConstants.Tunable.AUTO_ROTATION_KP,
                                                            DriveConstants.Tunable.AUTO_ROTATION_KI,
                                                            DriveConstants.Tunable.AUTO_ROTATION_KD)
            ),
            config,
            AllianceUtil::isRed,
            this);
        
        PathPlannerLogging.setLogActivePathCallback((poses) -> {}); // TODO: implement publish active path.
        PathPlannerLogging.setLogTargetPoseCallback((pose) -> {}); // TODO: implement publish target pose 

        sim = new DriveSim(modules, gyro, kinematics);
        sim.start();
    }

    @Override
    public void periodic() {
        updateSignals();
        updateState();
        updatePreferences();
        updateOdometry();
        updateVelocities();
        updateModules();
        Telemetry.log("Drive/pose", getPose());
    }

    private void configureSignals() {
        BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.ODOMETRY_FREQUENCY, gyroSignals.all());
        ParentDevice.optimizeBusUtilizationForAll(gyro);
    }

    private void updateModules() {
        switch (currentState) {
            case DriveState.VelocityControlled _ -> {
                for (int i = 0; i < 4; ++i) { modules[i].periodic(); }
            }
            case DriveState.SysId sysIdType -> {
                sysIdOverrideControl(sysIdType);
            }
        }
    }

    private void updateSignals() {
        for (int i = 0; i < 4; ++i) { modules[i].updateSignals(); }
        StatusSignal.refreshAll(gyroSignals.all());
    }

    private void updateVelocities() {
        ChassisVelocities headingAdjusted = new ChassisVelocities(setpointChassisVelocities.vx, setpointChassisVelocities.vy, setpointChassisVelocities.omega);
        Translation2d rotationCenter = new Translation2d();

        if (!(currentState instanceof DriveState.VelocityControlled velocityState)) { return; }
        switch (velocityState) {
            case DriveState.Automated(), DriveState.Manual() -> {}
            case DriveState.HeadingLock(Rotation2d target) -> {
                headingAdjusted.omega += headingController.calculateRotation(getHeading().getRadians(), target.getRadians(), getGyroYawOmega());
            }
            case DriveState.EvasiveManeuver(Translation2d rc) -> {
                rotationCenter = rc;
            }
        }
        ChassisVelocities discretized = headingAdjusted.discretize(Constants.LOOP_PERIOD);
        SwerveModuleVelocity setpointModuleVelocities[] = kinematics.toSwerveModuleVelocities(discretized, rotationCenter);
        setModuleTargets(setpointModuleVelocities);
        Telemetry.log("Drive/SwerveSetpoint", setpointModuleVelocities);
    }

    private void setModuleTargets(SwerveModuleVelocity[] moduleTargets) {
        moduleTargets = SwerveDriveKinematics.desaturateWheelVelocities(moduleTargets, 4.7); // TODO use real max vel meters per second... I think use physical limits here.
        for (int i = 0; i < 4; ++i) {
            SwerveModuleAcceleration acc = new SwerveModuleAcceleration(driveFeedforwards.accelerations()[i].in(MetersPerSecondPerSecond), moduleTargets[i].angle);
            modules[i].setTarget(moduleTargets[i], acc);
        }
    }

    private void setRobotRelativeVelocities(ChassisVelocities velocities, DriveFeedforwards ff) {
        setpointChassisVelocities = velocities;
        driveFeedforwards = ff;
    }

    private void setRobotRelativeVelocities(ChassisVelocities velocities) { setRobotRelativeVelocities(velocities, DriveFeedforwards.zeros(4)); }

    private void setFieldRelativeVelocities(ChassisVelocities fieldRelativeVelocities) { setRobotRelativeVelocities(fieldRelativeVelocities.toRobotRelative(getHeading())); }

    void driveAutomatedField(ChassisVelocities v) {
        stateMachine.request(new StateRequest.AutomatedInput());
        setFieldRelativeVelocities(v);
    }

    void driveAutomatedRobot(ChassisVelocities v) {
        stateMachine.request(new StateRequest.AutomatedInput());
        setRobotRelativeVelocities(v);
    }

    void driveAutomatedRobot(ChassisVelocities v, DriveFeedforwards ff) {
        stateMachine.request(new StateRequest.AutomatedInput());
        setRobotRelativeVelocities(v, ff);
    }

    void driveManualField(ChassisVelocities v) {
        stateMachine.request(new StateRequest.ManualInput(v.omega, getRobotRelativeMeasuredVelocities().omega, getHeading()));
        setFieldRelativeVelocities(v);
    }

    void driveManualRobot(ChassisVelocities v) {
        stateMachine.request(new StateRequest.ManualInput(v.omega, getRobotRelativeMeasuredVelocities().omega, getHeading()));
        setRobotRelativeVelocities(v);
    }

    void driveEvasiveRobot(ChassisVelocities v, boolean passLeft) {
        Translation2d avoidZero = Math.hypot(v.vx, v.vy) < 0.05 ? new Translation2d(1, 0) : new Translation2d(v.vx, v.vy);
        Translation2d squareTransformed = new Translation2d(avoidZero.getX() / (DriveConstants.Module.BUMPER_FB_LENGTH / 2), avoidZero.getY() / (DriveConstants.Module.BUMPER_LR_LENGTH / 2));
        Translation2d p = squareTransformed.rotateBy(Rotation2d.fromDegrees(passLeft ? 45 : -45));
        Translation2d pivot = new Translation2d(p.getX() >= 0 ? DriveConstants.Module.BUMPER_FB_LENGTH / 2 : - DriveConstants.Module.BUMPER_FB_LENGTH / 2,
            p.getY() >= 0 ? DriveConstants.Module.BUMPER_LR_LENGTH / 2 : - DriveConstants.Module.BUMPER_LR_LENGTH / 2);
        stateMachine.request(new StateRequest.EvasiveInput(pivot));
        ChassisVelocities omegaFixed = new ChassisVelocities(v.vx, v.vy, passLeft? - DriveConstants.Tunable.EVASIVE_MANEUVER_OMEGA : DriveConstants.Tunable.EVASIVE_MANEUVER_OMEGA);
        setRobotRelativeVelocities(omegaFixed);
    }

    void driveEvasiveField(ChassisVelocities v, boolean passLeft) {
        ChassisVelocities robotRelative = v.toRobotRelative(getHeading());
        driveEvasiveRobot(robotRelative, passLeft);
    }
  
    void runSteerSysId(double steerVolts) {
        stateMachine.request(new StateRequest.SysIdInput(new Steer()));
        sysIdInput = steerVolts;
    }

    void runLinearSysId(double driveAmps) {
        stateMachine.request(new StateRequest.SysIdInput(new Linear()));
        sysIdInput = driveAmps;
    }

    void runRotationSysId(double driveAmps) {
        stateMachine.request(new StateRequest.SysIdInput(new Rotation()));
        sysIdInput = driveAmps;
    }

    private void sysIdOverrideControl(DriveState.SysId sysIdType) {
        switch(sysIdType) {
            case Steer() -> {
                for(int i = 0;i < 4; ++i) {
                    modules[i].overrideSteerControl(sysIdInput);
                    modules[i].overrideDriveControl(0.0);
                }
            }
            case Linear() -> {
                for (int i = 0;i < 4; ++i) {
                    modules[i].overrideSteerPosition(Rotation2d.ZERO);
                    modules[i].overrideDriveControl(sysIdInput);
                }
            }
            case Rotation() -> {
                for (int i = 0;i < 4; ++i) {
                    modules[i].overrideSteerForRotation();
                    modules[i].overrideDriveControl(sysIdInput);
                }
            }
        }
    }

    void snapHeading(Rotation2d target) {
        stateMachine.request(new StateRequest.ManualInputWithTarget(target));
    }

    void zeroIMU() {
        // to prevent from locking to previous values.
        stateMachine.request(new StateRequest.Release());
        resetPose(new Pose2d(getPose().getTranslation(), new Rotation2d(0.0)));
    }

    public ChassisVelocities getRobotRelativeMeasuredVelocities() {
        SwerveModuleVelocity[] moduleVelocities = new SwerveModuleVelocity[modules.length];
        for (SwerveModule module : modules) { moduleVelocities[module.getIndex()] = module.getMeasuredVelocity(); }
        return kinematics.toChassisVelocities(moduleVelocities);
    }

    public Translation2d getFieldRelativeVelocity() {
        ChassisVelocities robotVelocities = getRobotRelativeMeasuredVelocities();
        return new Translation2d(robotVelocities.vx, robotVelocities.vy)
            .rotateBy(getHeading());
    }

    private Rotation2d getGyroHeading() {
        double yawDeg = gyroSignals.yaw().getValueAsDouble();
        return Rotation2d.fromDegrees(yawDeg);
    }

    private double getGyroYawOmega() {
        return Math.toRadians(gyroSignals.yawRate().getValueAsDouble());
    }

    Angle getUnwrappedGyroHeading() {
        return gyroSignals.yaw().getValue();
    }

    AngularVelocity getGyroOmega() {
        return gyroSignals.yawRate().getValue();
    }

    Angle[] getModuleDrivePositions() {
        Angle pos[] = new Angle[4];
        for (int i = 0; i < 4; ++i) { pos[i] = modules[i].getDriveWheelPosition(); }
        return pos;
    }

    public Rotation2d getHeading() {
        return odometry.getEstimatedPosition().getRotation();
    }

    private void updateOdometry() {
        for (SwerveModule module : modules) { measuredModulePositions[module.getIndex()] = module.getMeasuredPosition(); }
        odometry.updateWithTime(Timer.getTimestamp(), getGyroHeading(), measuredModulePositions); // TODO: use odometry thread later.
        
        for (PoseEstimate estimate : llCameras.periodic(getHeading())) {
            odometry.addVisionMeasurement(estimate.pose, estimate.timestampSeconds);
        }
    }

    public Pose2d getPose() { return odometry.getEstimatedPosition(); }

    void resetPose(Pose2d pose) { odometry.resetPose(pose); }

    private void updatePreferences() {
        if (RobotState.isDisabled() && getFieldRelativeVelocity().getNorm() < 0.1) { // only when its stopped and disabled.
            for (int i = 0;i < 4; ++i) {
                modules[i].setWheelCircumferenceMeters(DrivePreferences.getWheelCircumferenceMeters());
            }
        } 
    }

    private void updateState() {
        if (RobotState.isDisabled()) { stateMachine.request(new StateRequest.Release()); }
        currentState = stateMachine.getState();
        Telemetry.log("Drive/State", currentState.toString());
    }

    record GyroSignals (
        StatusSignal<Angle> yaw,
        StatusSignal<AngularVelocity> yawRate) {
            BaseStatusSignal[] all() {
                return new BaseStatusSignal[] { yaw, yawRate };
            }
        }
}
