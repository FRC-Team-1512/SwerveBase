package first.team1512.robot.drive;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

import first.team1512.robot.drive.StateRequest.AutomatedInput;
import first.team1512.robot.drive.StateRequest.EvasiveInput;
import first.team1512.robot.drive.StateRequest.SysIdInput;
import first.team1512.robot.drive.StateRequest.ManualInput;
import first.team1512.robot.drive.StateRequest.ManualInputWithTarget;
import first.team1512.robot.drive.StateRequest.Release;

sealed interface DriveState {
    sealed interface VelocityControlled extends DriveState{}
    record Automated() implements VelocityControlled{}
    record Manual() implements VelocityControlled{}
    record HeadingLock(Rotation2d target) implements VelocityControlled{}
    record EvasiveManeuver(Translation2d rotationCenter) implements VelocityControlled{}

    sealed interface SysId extends DriveState{}
    record Steer() implements SysId{}
    record Linear() implements SysId{}
    record Rotation() implements SysId{}
}

sealed interface StateRequest {
    record ManualInput(double omega, double measuredOmega, Rotation2d heading) implements StateRequest{}
    record ManualInputWithTarget(Rotation2d targetHeading) implements StateRequest{}
    record EvasiveInput(Translation2d rotationCenter) implements StateRequest{}
    record AutomatedInput() implements StateRequest{}
    record SysIdInput(DriveState.SysId sysIdType) implements StateRequest{}

    record Release() implements StateRequest{}
}

public class DriveStateMachine {
    private DriveState driveState = new DriveState.Manual();

    public DriveState getState() { return driveState; }

    void request(StateRequest req) {
        DriveState next = next(driveState, req);
        // can implement logic for rejection
        driveState = next;
    }

    private DriveState next(DriveState curr, StateRequest req) {
        DriveState next = curr;
        switch(req) {
            case ManualInput(double omega, double measuredOmega, Rotation2d heading) -> {
                if (Math.abs(omega) > 0.1) {
                    // has the intention to spin => no heading lock
                    next = new DriveState.Manual();
                } else {
                    if (Math.abs(measuredOmega) < 0.1) {
                        // want to lock and yaw is already locked
                        if (curr instanceof DriveState.HeadingLock) next = curr;
                        else next = new DriveState.HeadingLock(heading);
                    } else {
                        if (curr instanceof DriveState.HeadingLock) {
                            // got hit or something. let's keep the previous heading lock.
                            next = curr; // just being explicit :)
                        } else {
                            // want to lock, but waiting for chassis to slow down
                            next = new DriveState.Manual();
                        }
                    }
                }
            }
            
            case ManualInputWithTarget(Rotation2d targetHeading) -> {
                next = new DriveState.HeadingLock(targetHeading);
            }

            case EvasiveInput(Translation2d rotationCenter) -> {
                if (curr instanceof DriveState.EvasiveManeuver) {
                    next = curr;
                } else {
                    next = new DriveState.EvasiveManeuver(rotationCenter);
                }
            }
            
            case AutomatedInput() -> { next = new DriveState.Automated(); }
            
            case SysIdInput(DriveState.SysId sysIdType) -> { next = sysIdType; }

            case Release() -> { next = new DriveState.Manual(); }
        };
        return next;
    }
}
