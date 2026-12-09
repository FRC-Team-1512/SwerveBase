package first.team1512.robot;

import org.wpilib.hardware.bus.CANPort;

public class Ports {
    private Ports() {}

    public enum CanId {
        FL_STEER(CANPort.CAN_S0, 4),
        FL_DRIVE(CANPort.CAN_S0, 8),
        FL_ENCODER(CANPort.CAN_S0, 12),
        FR_STEER(CANPort.CAN_S0, 2),
        FR_DRIVE(CANPort.CAN_S0, 6),
        FR_ENCODER(CANPort.CAN_S0, 10),
        BL_STEER(CANPort.CAN_S1, 1),
        BL_DRIVE(CANPort.CAN_S1, 5),
        BL_ENCODER(CANPort.CAN_S1, 9),
        BR_STEER(CANPort.CAN_S1, 3),
        BR_DRIVE(CANPort.CAN_S1, 7),
        BR_ENCODER(CANPort.CAN_S1, 11),

        PIGEON(CANPort.CAN_S0, 0);

        public final CANPort port;
        public final int id;

        CanId(CANPort port, int id) {
            this.port = port;
            this.id = id;
        }
    }
}
