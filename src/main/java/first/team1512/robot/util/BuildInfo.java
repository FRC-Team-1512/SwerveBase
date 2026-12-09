package first.team1512.robot.util;

import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;

import first.team1512.BuildConstants;

public class BuildInfo {
    private BuildInfo() {}

    private static final Alert alert = new Alert("Metadata", "buildGitDirty", Alert.Level.MEDIUM);

    public static void log() {
        Telemetry.log("Metadata/GitSHA", BuildConstants.GIT_SHA);
        Telemetry.log("Metadata/GitBranch", BuildConstants.GIT_BRANCH);
        Telemetry.log("Metadata/GitDirty", BuildConstants.GIT_DIRTY);
        Telemetry.log("Metadata/BuildDate", BuildConstants.BUILD_DATE);

        if (BuildConstants.GIT_DIRTY) {
            alert.set(true);
        }
    }
}
