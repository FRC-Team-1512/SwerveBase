package first.team1512.robot.util;

import com.ctre.phoenix6.StatusCode;

import java.util.function.Supplier;

import org.wpilib.util.Alert;

public class ApplyConfig {
    private ApplyConfig() {}

    public static StatusCode withRetry(String deviceName, Supplier<StatusCode> applier) {
        int maxAttempts = 5;
        StatusCode status = StatusCode.StatusCodeNotInitialized;

        for (int attempt = 1; attempt <= maxAttempts; ++attempt) {
            try {
                status = applier.get();
            } catch (Exception e) {
                status = StatusCode.GeneralError;
            }
            if (status.isOK()) { return status; }
        }
        try (Alert alert = new Alert("Config", deviceName, deviceName + " config Failed: " + status, Alert.Level.HIGH)) {
            alert.set(true);
        }
        return status;
    }
}
