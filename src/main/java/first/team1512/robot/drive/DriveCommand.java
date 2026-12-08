package first.team1512.robot.drive;

import org.wpilib.command2.Command;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;

import first.team1512.robot.RobotContainer;

public class DriveCommand extends Command {
    Drivetrain _drivetrain;

    //SlewRateLimiter _vxLimiter = new SlewRateLimiter(16.0);
    //SlewRateLimiter _vyLimiter = new SlewRateLimiter(16.0);
    //SlewRateLimiter _rotLimiter = new SlewRateLimiter(10.0);
    
    public DriveCommand(Drivetrain drivetrain) {
        _drivetrain = drivetrain;
        addRequirements(_drivetrain);
    }

    @Override
    public void execute() {
        boolean isSlowMode = RobotContainer.driver.leftBumper().getAsBoolean();

        double vx = -MathUtil.applyDeadband(RobotContainer.driver.getLeftY(), 0.15);
        double vy = -MathUtil.applyDeadband(RobotContainer.driver.getLeftX(), 0.15);
        double rot = -MathUtil.applyDeadband(RobotContainer.driver.getRightX(), 0.15);

        vx = Math.copySign(vx * vx, vx);
        vy = Math.copySign(vy * vy, vy);
        rot = Math.copySign(rot * rot, rot);

        double translationCoeff = isSlowMode ? 1.2 : 3.67;
        double rotationCoeff = isSlowMode ? 1.2 : 2.0;

        vx *= translationCoeff;
        vy *= translationCoeff;
        rot *= rotationCoeff;

        //vx = _vxLimiter.calculate(vx);
        //vy = _vyLimiter.calculate(vy);
        //rot = _rotLimiter.calculate(rot);

        _drivetrain.setFieldRelativeVelocities(new ChassisVelocities(vx, vy, rot));

        Telemetry.log("vx", vx);
        Telemetry.log("vy", vy);
        Telemetry.log("rot", rot);
    }
}
