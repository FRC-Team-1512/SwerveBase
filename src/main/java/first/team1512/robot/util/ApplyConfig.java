package first.team1512.robot.util;

import com.ctre.phoenix6.StatusCode;
import java.util.concurrent.Callable;
import org.wpilib.util.Alert;

public class ApplyConfig {
    private ApplyConfig() {}

    public static StatusCode withRetry(String deviceName, Callable<StatusCode> applier) {
        int maxAttempts = 5;
        StatusCode status = StatusCode.StatusCodeNotInitialized;

        for (int attempt = 1; attempt <= maxAttempts; ++attempt) {
            try {
                status = applier.call();
            } catch (Exception e) {
                status = StatusCode.GeneralError;
            }
            if (status.isOK()) { return status; }
        }
        new Alert("Config", deviceName,  deviceName + " config Failed: " + status, Alert.Level.HIGH).set(true);
        return status;
    }
}
