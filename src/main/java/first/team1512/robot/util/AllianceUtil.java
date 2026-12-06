package first.team1512.robot.util;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;

public final class AllianceUtil {
    private AllianceUtil() {}

    public static boolean isRed() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }
}
