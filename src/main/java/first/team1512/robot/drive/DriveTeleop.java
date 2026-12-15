package first.team1512.robot.drive;

import org.wpilib.command2.Command;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;

import first.team1512.robot.Robot;
import first.team1512.robot.RobotContainer;
import first.team1512.robot.util.AllianceUtil;

public class DriveTeleop extends Command {
    Drivetrain _drivetrain;

    //SlewRateLimiter _vxLimiter = new SlewRateLimiter(16.0);
    //SlewRateLimiter _vyLimiter = new SlewRateLimiter(16.0);
    //SlewRateLimiter _rotLimiter = new SlewRateLimiter(10.0);
    
    public DriveTeleop(Drivetrain drivetrain) {
        _drivetrain = drivetrain;
        addRequirements(_drivetrain);
    }

    @Override
    public void execute() {
        boolean isSlowMode = RobotContainer.driver.rightTrigger().getAsBoolean();

        // double vx = -MathUtil.applyDeadband(RobotContainer.driver.getLeftY(), 0.15);
        // double vy = -MathUtil.applyDeadband(RobotContainer.driver.getLeftX(), 0.15);
        // double rot = -MathUtil.applyDeadband(RobotContainer.driver.getRightX(), 0.15);

        double vx = RobotContainer.driver.getLeftY();
        double vy = RobotContainer.driver.getLeftX();
        double rot = RobotContainer.driver.getRightX();

        boolean evasiveLeft = RobotContainer.driver.leftBumper().getAsBoolean();
        boolean evasiveRight = RobotContainer.driver.rightBumper().getAsBoolean();

        vx = Math.copySign(vx * vx, vx);
        vy = Math.copySign(vy * vy, vy);
        rot = Math.copySign(rot * rot, rot);

        double translationCoeff = isSlowMode ? 5.5 : 1.2;
        double rotationCoeff = isSlowMode ? 2.0 : 1.2;

        vx *= translationCoeff;
        vy *= translationCoeff;
        rot *= rotationCoeff;

        if (AllianceUtil.isRed()) {
            vx *= -1;
            vy *= -1;
            rot *= -1;
        }

        //vx = _vxLimiter.calculate(vx);
        //vy = _vyLimiter.calculate(vy);
        //rot = _rotLimiter.calculate(rot);

        if (evasiveLeft) {
            _drivetrain.driveEvasiveField(new ChassisVelocities(vx, vy, rot), false);
        } else if (evasiveRight) {
            _drivetrain.driveEvasiveField(new ChassisVelocities(vx, vy, rot), true);
        } else {
            _drivetrain.driveManualField(new ChassisVelocities(vx, vy, rot));
        }

        Telemetry.log("vx", vx);
        Telemetry.log("vy", vy);
        Telemetry.log("rot", rot);
    }
}
