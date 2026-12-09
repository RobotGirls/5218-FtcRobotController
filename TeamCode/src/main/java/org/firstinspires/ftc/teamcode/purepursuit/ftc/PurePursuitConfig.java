package org.firstinspires.ftc.teamcode.purepursuit.ftc;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.purepursuit.DriveSimulator;
import org.firstinspires.ftc.teamcode.purepursuit.PurePursuitFollower;
import org.firstinspires.ftc.teamcode.purepursuit.TuningFile;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.Properties;

/** Pure pursuit settings, live editable from FTC Dashboard (192.168.43.1:8080/dash). */
@Config
public final class PurePursuitConfig {
    private PurePursuitConfig() {}

    /** Where PP Auto Tuner saves its results on the Control Hub. */
    private static final File TUNING_FILE = new File(AppUtil.FIRST_FOLDER, "purepursuit_tuning.properties");
    private static long loadedModified = -1;
    private static TuningFile savedTuning;

    public enum DriveType {
        /** BioBuzz starter bot: TankDrive with the Pinpoint localizer. */
        TANK,
        /** Road Runner quickstart MecanumDrive with the Pinpoint localizer. */
        MECANUM,
        /** Comp5218MecanumDrive with drive encoder + IMU localization. */
        COMP_MECANUM
    }

    /** Which drive class (and therefore which Road Runner localizer) the pure pursuit OpModes use. */
    public static DriveType DRIVE_TYPE = DriveType.MECANUM;

    /** Follower tuning shared by every path. */
    public static PurePursuitFollower.Params FOLLOWER = new PurePursuitFollower.Params();

    /**
     * Lowest min move / turn power the autos use, whatever PP Auto Tuner saved. The tuner measures
     * what moves the whole robot, but near the end of a path forward, strafe and turn partly cancel
     * on three mecanum wheels, so only one wheel turned (Dec 5). The tuner itself ignores these.
     */
    public static double MIN_MOVE_POWER_FLOOR = 0.17;
    public static double MIN_TURN_POWER_FLOOR = 0.14;

    /** FOLLOWER with the min power floors applied, for running paths. */
    public static PurePursuitFollower.Params followerForPaths() {
        PurePursuitFollower.Params params = FOLLOWER.copy();
        params.minMovePower = Math.max(params.minMovePower, MIN_MOVE_POWER_FLOOR);
        params.minTurnPower = Math.max(params.minTurnPower, MIN_TURN_POWER_FLOOR);
        return params;
    }

    /** Send frames to the FieldViewer laptop app when it's connected. */
    public static boolean STREAM_TO_FIELD_VIEWER = true;

    /** Use the values PP Auto Tuner saved on the Control Hub instead of the defaults. */
    public static boolean USE_SAVED_TUNING = true;

    /**
     * Which way each drive axis really moves the robot: 1, or -1 when the drive class moves it the
     * opposite way. PP Auto Tuner finds these and saves them on the Control Hub (one file per
     * drive type); every pure pursuit OpMode applies them to the powers it sends.
     */
    public static double FORWARD_SIGN = 1;
    public static double STRAFE_SIGN = 1;
    public static double TURN_SIGN = 1;

    private static Boolean signsLoadedFor;
    private static long signsModified = -1;

    private static File signsFile(boolean holonomic) {
        // "_v2": the first file said forward -1, which MecanumDrive's motor mapping fix (Nov 21)
        // made unnecessary; a new name means that old flip is ignored instead of reversing it again
        return new File(AppUtil.FIRST_FOLDER, "purepursuit_drive_signs_v2_" + (holonomic ? "mecanum" : "tank") + ".properties");
    }

    /**
     * Loads this drive type's saved axis signs. Called whenever a pure pursuit drive is made; only
     * reads the file again when the drive or the file changed, so Dashboard edits made since stay.
     */
    public static synchronized void loadDriveSigns(boolean holonomic) {
        File file = signsFile(holonomic);
        long modified = file.isFile() ? file.lastModified() : 0;
        if (signsLoadedFor != null && signsLoadedFor == holonomic && modified == signsModified) {
            return;
        }
        signsLoadedFor = holonomic;
        signsModified = modified;
        FORWARD_SIGN = 1;
        STRAFE_SIGN = 1;
        TURN_SIGN = 1;
        if (modified == 0) {
            return;
        }
        Properties properties = new Properties();
        try (InputStream in = new FileInputStream(file)) {
            properties.load(in);
            FORWARD_SIGN = sign(properties.getProperty("forward"));
            STRAFE_SIGN = sign(properties.getProperty("strafe"));
            TURN_SIGN = sign(properties.getProperty("turn"));
            RobotLog.ii("PurePursuitConfig", "drive signs: forward %.0f, strafe %.0f, turn %.0f",
                    FORWARD_SIGN, STRAFE_SIGN, TURN_SIGN);
        } catch (IOException e) {
            RobotLog.ww("PurePursuitConfig", "couldn't read %s: %s", file, e);
        }
    }

    /** Saves the current axis signs for this drive type so every pure pursuit OpMode uses them. */
    public static synchronized void saveDriveSigns(boolean holonomic) throws IOException {
        File file = signsFile(holonomic);
        Properties properties = new Properties();
        properties.setProperty("forward", String.valueOf((int) FORWARD_SIGN));
        properties.setProperty("strafe", String.valueOf((int) STRAFE_SIGN));
        properties.setProperty("turn", String.valueOf((int) TURN_SIGN));
        try (OutputStream out = new FileOutputStream(file)) {
            properties.store(out, "Saved by PP Auto Tuner: -1 means that drive axis was backwards.");
        }
        signsLoadedFor = holonomic;
        signsModified = file.lastModified();
    }

    private static double sign(String text) {
        return "-1".equals(text == null ? null : text.trim()) ? -1 : 1;
    }

    /**
     * Copies PP Auto Tuner's saved values into FOLLOWER. Called when each pure pursuit OpMode
     * starts; only reads the file again when it changed, so Dashboard edits made since stay.
     */
    public static synchronized void loadSavedTuning() {
        if (!USE_SAVED_TUNING) {
            return;
        }
        long modified = TUNING_FILE.isFile() ? TUNING_FILE.lastModified() : 0;
        if (modified == loadedModified) {
            return;
        }
        loadedModified = modified;
        savedTuning = TuningFile.load(TUNING_FILE);
        if (savedTuning != null) {
            savedTuning.applyTo(FOLLOWER);
            RobotLog.ii("PurePursuitConfig", "loaded auto tuner values saved %s", savedTuning.savedAt);
        } else if (DRIVE_TYPE != DriveType.TANK) {
            MECANUM_TUNING.applyTo(FOLLOWER);
            RobotLog.ii("PurePursuitConfig", "no saved tuning; using the mecanum tuning in the code (%s)",
                    MECANUM_TUNING.savedAt);
        }
    }

    /**
     * PP Auto Tuner's results on the mecanum robot (Dec 5 2026, after fixing MecanumDrive's
     * inPerTick; the run ended matched), used when the Control Hub has no saved tuning file.
     * The tank starter bot never uses these.
     */
    private static final TuningFile MECANUM_TUNING = mecanumTuning();

    private static TuningFile mecanumTuning() {
        PurePursuitFollower.Params follower = new PurePursuitFollower.Params();
        follower.forwardSlipSeconds = 0.190;
        follower.strafeSlipSeconds = 0.092;
        follower.turnSlipSeconds = 0.054;
        follower.minMovePower = 0.111;
        follower.minTurnPower = 0.091;
        // measured drive, for the FieldViewer simulator
        DriveSimulator.Params drive = new DriveSimulator.Params();
        drive.maxForwardVel = 41;
        drive.maxStrafeVel = 45;
        drive.maxAngVel = Math.toRadians(303);
        drive.timeConstant = 0.32;
        drive.staticFrictionPower = 0.04;
        return TuningFile.of(follower, drive, "Dec 5");
    }

    /** Saves the tuner's results so every pure pursuit OpMode loads them from now on. */
    public static synchronized void saveTuning(TuningFile tuning) throws IOException {
        tuning.save(TUNING_FILE);
        tuning.applyTo(FOLLOWER);
        savedTuning = tuning;
        loadedModified = TUNING_FILE.lastModified();
    }

    /** Deletes the saved values and puts the defaults back. */
    public static synchronized void clearSavedTuning() {
        if (TUNING_FILE.isFile() && !TUNING_FILE.delete()) {
            RobotLog.ww("PurePursuitConfig", "couldn't delete %s", TUNING_FILE);
        }
        PurePursuitFollower.Params defaults = new PurePursuitFollower.Params();
        FOLLOWER.forwardSlipSeconds = defaults.forwardSlipSeconds;
        FOLLOWER.strafeSlipSeconds = defaults.strafeSlipSeconds;
        FOLLOWER.turnSlipSeconds = defaults.turnSlipSeconds;
        FOLLOWER.minMovePower = defaults.minMovePower;
        FOLLOWER.minTurnPower = defaults.minTurnPower;
        savedTuning = null;
        loadedModified = 0;
    }

    /** The values loaded from PP Auto Tuner's file, or null if the defaults are in use. */
    public static synchronized TuningFile savedTuning() {
        return USE_SAVED_TUNING ? savedTuning : null;
    }

    /** One line for telemetry saying where the follower values came from. */
    public static String tuningSource() {
        TuningFile saved = savedTuning();
        if (saved != null) {
            return "PP Auto Tuner, saved " + saved.savedAt;
        }
        return DRIVE_TYPE != DriveType.TANK ? "mecanum tuning in the code (" + MECANUM_TUNING.savedAt + ")"
                : "defaults (run PP Auto Tuner to tune)";
    }
}
