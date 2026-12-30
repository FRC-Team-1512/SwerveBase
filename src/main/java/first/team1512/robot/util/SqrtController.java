package first.team1512.robot.util;

public class SqrtController {
    private final double maxAcceleration;
    private final double maxVelocity;
    private final double kp;

    private final double errorDeadband; // abs value. (means half the full range)
    private final double toleranceRange; // abs value as well. 

    private final double smoothingFactorP;
    private final double accelLeadTime;

    private final double finalSpeed;
    
    public SqrtController(double maxAcceleration, double maxVelocity, double kp, double errorDeadband, double toleranceRange, double smoothingFactorP, double accelLeadTime, double finalSpeed) {
        if (!(kp > 0.0)) {
            throw new IllegalArgumentException("kp must be > 0, got " + kp);
        }
        this.maxAcceleration = maxAcceleration;
        this.maxVelocity = maxVelocity;
        this.kp = kp;
        this.errorDeadband = errorDeadband;
        this.toleranceRange = toleranceRange;
        this.smoothingFactorP = smoothingFactorP;
        this.accelLeadTime = accelLeadTime;
        this.finalSpeed = finalSpeed;
    }

    // minimum requirements
    public SqrtController(double maxAcceleration, double maxVelocity, double kp) {
        this(maxAcceleration, maxVelocity, kp, 0.0, 0.0, Double.POSITIVE_INFINITY, 0.05, 0.05);
    }

    public SqrtController withErrorDeadband(double errorDeadband) {
        return new SqrtController(this.maxAcceleration, this.maxVelocity, this.kp, errorDeadband, this.toleranceRange, this.smoothingFactorP, this.accelLeadTime, this.finalSpeed);
    }

    public SqrtController withToleranceRange(double toleranceRange) {
        return new SqrtController(this.maxAcceleration, this.maxVelocity, this.kp, this.errorDeadband, toleranceRange, this.smoothingFactorP, this.accelLeadTime, this.finalSpeed);
    }

    public SqrtController withSmoothingFactorP(double smoothingFactorP) {
        return new SqrtController(this.maxAcceleration, this.maxVelocity, this.kp, this.errorDeadband, this.toleranceRange, smoothingFactorP, this.accelLeadTime, this.finalSpeed);
    }

    public SqrtController withAccelLeadTime(double accelLeadTime) {
        return new SqrtController(this.maxAcceleration, this.maxVelocity, this.kp, this.errorDeadband, this.toleranceRange, this.smoothingFactorP, accelLeadTime, this.finalSpeed);
    }

    public SqrtController withFinalSpeed(double finalSpeed) {
        return new SqrtController(this.maxAcceleration, this.maxVelocity, this.kp, this.errorDeadband, this.toleranceRange, this.smoothingFactorP, this.accelLeadTime, finalSpeed);
    }

    public double calculate(double err, double currentApproachingVelocity, double newMaxAcceleration) {
        err = applyDeadband(err, errorDeadband);
        double errMag = Math.abs(err);

        double transitionPoint = newMaxAcceleration / (kp * kp);
        double v1;

        if (errMag < transitionPoint) {
            v1 = kp * errMag;
        } else {
            v1 = Math.sqrt(2 * newMaxAcceleration * (errMag - transitionPoint / 2));
        }
        double v2 = maxVelocity;

        if (smoothingFactorP != Double.POSITIVE_INFINITY) {
            v1 = Math.pow((Math.pow(v1, -smoothingFactorP) + Math.pow(v2, -smoothingFactorP)), -(1 / smoothingFactorP));
        }

        double v3 = currentApproachingVelocity + newMaxAcceleration * accelLeadTime;

        return Math.signum(err) * Math.min(Math.min(v1, v2), v3);
    }

    public double calculateLinear(double current, double target, double currentVelocity, double newMaxAcceleration) {
        double err = getLinearError(current, target);
        double approachingVelocity = Math.signum(err) * currentVelocity;
        return calculate(err, approachingVelocity, newMaxAcceleration);
    }

    public double calculateLinear(double current, double target, double currentVelocity) {
        return calculateLinear(current, target, currentVelocity, maxAcceleration);
    }

    public double calculateLinear(double current, double target) {
        return calculate(getLinearError(current, target), Double.POSITIVE_INFINITY, maxAcceleration);
    }

    public boolean atGoalLinear(double current, double target) {
        return isWithinTolerance(getLinearError(current, target), toleranceRange);
    }

    public boolean atGoalLinear(double current, double target, double speed) {
        return isWithinTolerance(getLinearError(current, target), toleranceRange) && isWithinTolerance(speed, finalSpeed);
    }

    public double calculateRotation(double current, double target, double currentVelocity, double newMaxAcceleration) {
        double err = getRotationError(current, target);
        double approachingVelocity = Math.signum(err) * currentVelocity;
        return calculate(err, approachingVelocity, newMaxAcceleration);
    }

    public double calculateRotation(double current, double target, double currentVelocity) {
        return calculateRotation(current, target, currentVelocity, maxAcceleration);
    }

    public double calculateRotation(double current, double target) {
        double err = getRotationError(current, target);
        return calculate(err, Double.POSITIVE_INFINITY, maxAcceleration);
    }

    public boolean atGoalRotation(double current, double target) {
        return isWithinTolerance(getRotationError(current, target), toleranceRange);
    }

    public boolean atGoalRotation(double current, double target, double speed) {
        return isWithinTolerance(getRotationError(current, target), toleranceRange) && isWithinTolerance(speed, finalSpeed);
    }

    private static double applyDeadband(double value, double deadband) {
        return Math.copySign(Math.max(0.0, Math.abs(value) - deadband), value);
    }

    private static double getLinearError(double current, double target) {
        return target - current;
    }

    private static double getRotationError(double current, double target) {
        double rawErr = target - current;
        return Math.IEEEremainder(rawErr, 2 * Math.PI);
    }

    private static boolean isWithinTolerance(double value, double tolerance) {
        return Math.abs(value) < tolerance;
    }
}
