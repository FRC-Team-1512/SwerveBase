package first.team1512.robot.drive;

import first.team1512.robot.Constants;
import first.team1512.robot.Ports;
import first.team1512.robot.util.AllianceUtil;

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
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.Pigeon2;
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

    private ChassisVelocities setpointChassisVelocities;
    private DriveFeedforwards driveFeedforwards;

    private SwerveModulePosition[] measuredModulePositions;

    private final SwerveDriveKinematics kinematics;
    private final SwerveDrivePoseEstimator odometry;

    private static final DrivePreferences drivePreferences = new DrivePreferences();

    private static final DriveFeedforwards ZERO_FF = DriveFeedforwards.zeros(4);

    public Drivetrain() {
        modules = new SwerveModule[4];
        modules[DriveConstants.ModuleLocation.FRONT_LEFT.ordinal()]
            = new SwerveModule(Ports.CanId.FL_STEER.id, Ports.CanId.FL_DRIVE.id, Ports.CanId.FL_ENCODER.id, DriveConstants.Module.FRONT_LEFT, drivePreferences.getWheelCircumferenceMeters());
        modules[DriveConstants.ModuleLocation.FRONT_RIGHT.ordinal()]
            = new SwerveModule(Ports.CanId.FR_STEER.id, Ports.CanId.FR_DRIVE.id, Ports.CanId.FR_ENCODER.id, DriveConstants.Module.FRONT_RIGHT, drivePreferences.getWheelCircumferenceMeters());
        modules[DriveConstants.ModuleLocation.BACK_LEFT.ordinal()]
            = new SwerveModule(Ports.CanId.BL_STEER.id, Ports.CanId.BL_DRIVE.id, Ports.CanId.BL_ENCODER.id, DriveConstants.Module.BACK_LEFT, drivePreferences.getWheelCircumferenceMeters());
        modules[DriveConstants.ModuleLocation.BACK_RIGHT.ordinal()]
            = new SwerveModule(Ports.CanId.BR_STEER.id, Ports.CanId.BR_DRIVE.id, Ports.CanId.BR_ENCODER.id, DriveConstants.Module.BACK_RIGHT, drivePreferences.getWheelCircumferenceMeters());
        gyro = new Pigeon2(Ports.CanId.PIGEON.id, new CANBus(Ports.CanId.PIGEON.port));

        gyroSignals = new GyroSignals(gyro.getYaw(), gyro.getAngularVelocityZWorld());
        configureSignals();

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

        RobotConfig config = null;
        try { config = RobotConfig.fromGUISettings(); } catch (Exception e) { e.printStackTrace(); }
        AutoBuilder.configure(
            this::getPose,
            this::resetPose,
            this::getRobotRelativeMeasuredVelocities,
            (speeds, ff) -> setRobotRelativeVelocities(speeds, ff),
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
    }

    @Override
    public void periodic() {
        updateSignals();
        updatePreferences();
        updateOdometry();
        updateVelocities();
        runModulePeriodics();
    }

    private void configureSignals() {
        BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.ODOMETRY_FREQUENCY, gyroSignals.all());
        ParentDevice.optimizeBusUtilizationForAll(gyro);
    }

    private void runModulePeriodics() {
        for (int i = 0; i < 4; ++i) { modules[i].periodic(); }
    }

    private void updateSignals() {
        for (int i = 0; i < 4; ++i) { modules[i].updateSignals(); }
        StatusSignal.refreshAll(gyroSignals.all());
    }

    private void updateVelocities() {
        ChassisVelocities discretized = setpointChassisVelocities.discretize(Constants.LOOP_PERIOD);
        SwerveModuleVelocity setpointModuleVelocities[] = kinematics.toSwerveModuleVelocities(discretized);
        setModuleTargets(setpointModuleVelocities);
    }

    private void setModuleTargets(SwerveModuleVelocity[] moduleTargets) {
        moduleTargets = SwerveDriveKinematics.desaturateWheelVelocities(moduleTargets, 10); // TODO use real max vel meters per second... I think use physical limits here.
        for (int i = 0; i < 4; ++i) {
            SwerveModuleAcceleration acc = new SwerveModuleAcceleration(driveFeedforwards.accelerations()[i].in(MetersPerSecondPerSecond), moduleTargets[i].angle);
            modules[i].setTarget(moduleTargets[i], acc);
        }
    }

    public void setRobotRelativeVelocities(ChassisVelocities velocities) {
        setRobotRelativeVelocities(velocities, DriveFeedforwards.zeros(4));
    }

    public void setRobotRelativeVelocities(ChassisVelocities velocities, DriveFeedforwards ff) {
        setpointChassisVelocities = velocities;
        driveFeedforwards = ff;
    }

    public void setFieldRelativeVelocities(ChassisVelocities fieldRelativeVelocities) {
        setRobotRelativeVelocities(fieldRelativeVelocities.toRobotRelative(getHeading()));
    }

    void zeroIMU() {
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

    public Rotation2d getHeading() {
        return odometry.getEstimatedPosition().getRotation();
    }

    private void updateOdometry() {
        for (SwerveModule module : modules) { measuredModulePositions[module.getIndex()] = module.getMeasuredPosition(); }
        odometry.updateWithTime(Timer.getTimestamp(), getGyroHeading(), measuredModulePositions); // TODO: use odometry thread later.
    }

    public Pose2d getPose() { return odometry.getEstimatedPosition(); }

    public void resetPose(Pose2d pose) { odometry.resetPose(pose); }

    private void updatePreferences() {
        if (RobotState.isDisabled() && getFieldRelativeVelocity().getNorm() < 0.1) { // only when its stopped and disabled.
            for (int i = 0;i < 4; ++i) {
                modules[i].setWheelCircumferenceMeters(drivePreferences.getWheelCircumferenceMeters());
            }
        } 
    }

    record GyroSignals (
        StatusSignal<Angle> yaw,
        StatusSignal<AngularVelocity> yawRate) {
            BaseStatusSignal[] all() {
                return new BaseStatusSignal[] { yaw, yawRate };
            }
        }
}
