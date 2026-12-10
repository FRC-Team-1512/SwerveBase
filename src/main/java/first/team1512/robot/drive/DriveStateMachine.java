package first.team1512.robot.drive;

import org.wpilib.math.geometry.Rotation2d;

import first.team1512.robot.drive.DriveRequest.AutomatedInput;
import first.team1512.robot.drive.DriveRequest.SysIdInput;
import first.team1512.robot.drive.DriveRequest.TeleopInput;
import first.team1512.robot.drive.DriveRequest.TeleopInputWithTarget;

sealed interface DriveState {
    sealed interface VelocityControlled extends DriveState{}
    record Automated() implements VelocityControlled{}
    record Teleop() implements VelocityControlled{}
    record HeadingLock(Rotation2d target) implements VelocityControlled{}

    record SysId() implements DriveState {}
}

sealed interface DriveRequest {
    record TeleopInput(double omega, double measuredOmega, Rotation2d heading) implements DriveRequest{}
    record TeleopInputWithTarget(Rotation2d targetHeading) implements DriveRequest{}
    record AutomatedInput() implements DriveRequest{}
    record SysIdInput() implements DriveRequest{}
}

public class DriveStateMachine {
    private DriveState driveState = new DriveState.Teleop();

    public DriveState getState() { return driveState; }

    void request(DriveRequest req) {
        DriveState next = next(driveState, req);
        // can implement logic for rejection
        driveState = next;
    }

    private DriveState next(DriveState curr, DriveRequest req) {
        DriveState next = curr;
        switch(req) {
            case TeleopInput(double omega, double measuredOmega, Rotation2d heading) -> {
                if (omega > 0.1) {
                    // has the intention to spin => no heading lock
                    next = new DriveState.Teleop();
                } else {
                    if (measuredOmega < 0.1) {
                        // want to lock and yaw is already locked
                        next = new DriveState.HeadingLock(heading);
                    } else {
                        if (curr instanceof DriveState.HeadingLock) {
                            // got hit or something. let's keep the previous heading lock.
                            next = curr; // just being explicit :)
                        } else {
                            // want to lock, but waiting for chassis to slow down
                            next = new DriveState.Teleop();
                        }
                    }
                }
            }
            
            case TeleopInputWithTarget(Rotation2d targetHeading) -> {
                next = new DriveState.HeadingLock(targetHeading);
            }
            
            case AutomatedInput() -> { next = new DriveState.Automated(); }
            
            case SysIdInput() -> { next = new DriveState.SysId(); }
        };
        return next;
    }
}
