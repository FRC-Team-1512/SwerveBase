package first.team1512.robot;

import org.wpilib.hardware.bus.CANPort;

public class Ports {
    private Ports() {}

    public enum CanId {
        FL_STEER(CANPort.CAN_S0, 1),
        FL_DRIVE(CANPort.CAN_S0, 2),
        FL_ENCODER(CANPort.CAN_S0, 3),
        FR_STEER(CANPort.CAN_S1, 4),
        FR_DRIVE(CANPort.CAN_S1, 5),
        FR_ENCODER(CANPort.CAN_S1, 6),
        BL_STEER(CANPort.CAN_S0, 7),
        BL_DRIVE(CANPort.CAN_S0, 8),
        BL_ENCODER(CANPort.CAN_S0, 9),
        BR_STEER(CANPort.CAN_S1, 10),
        BR_DRIVE(CANPort.CAN_S1, 11),
        BR_ENCODER(CANPort.CAN_S1, 12),

        PIGEON(CANPort.CAN_S0, 18);

        public final CANPort port;
        public final int id;

        CanId(CANPort port, int id) {
            this.port = port;
            this.id = id;
        }
    }
}
