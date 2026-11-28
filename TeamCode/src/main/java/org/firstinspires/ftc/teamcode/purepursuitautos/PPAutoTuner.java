package org.firstinspires.ftc.teamcode.purepursuitautos;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.purepursuit.AutoTuner;
import org.firstinspires.ftc.teamcode.purepursuit.DriveSimulator;
import org.firstinspires.ftc.teamcode.purepursuit.TuningFile;
import org.firstinspires.ftc.teamcode.purepursuit.paths.TestRoutes;
import org.firstinspires.ftc.teamcode.purepursuit.ftc.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.purepursuit.ftc.PurePursuitDrive;

import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Measures the robot and tunes the pure pursuit follower to match it (see {@link AutoTuner}).
 * Put the robot at the TEST Tuning Course start, (-48, -48) facing +x in the bottom-left tile
 * lane, with the lane clear. Watch it in the FieldViewer's Live mode.
 *
 * First it checks the drive directions: it nudges the robot forward, left and counter-clockwise,
 * and asks the driver on gamepad 1 whether the robot really went that way (A = yes, B = no).
 * A backwards axis is flipped and saved (PurePursuitConfig FORWARD_SIGN / STRAFE_SIGN /
 * TURN_SIGN), and if the localizer reads an axis backwards it stops and says which. Then it tunes.
 *
 * The results are saved on the Control Hub, so every pure pursuit OpMode loads them on its own
 * from then on, and the FieldViewer picks them up in Live mode. Press B during init to delete
 * them and go back to the defaults.
 */
// a TeleOp, not an Autonomous: the Driver Station stops autonomous OpModes after 30 s, and
// tuning takes a few minutes
@TeleOp(name = "PP Auto Tuner", group = "Pure Pursuit")
public class PPAutoTuner extends LinearOpMode {
    /**
     * Each direction nudge stops once the localizer sees this much movement, or after
     * NUDGE_SECONDS. A fixed time moved 2.4 in one run and 17.6 in the next, so it goes by distance.
     */
    static final double NUDGE_INCHES = 6;
    static final double NUDGE_DEGREES = 30;
    static final double NUDGE_POWER = 0.4;
    static final double NUDGE_SECONDS = 1.0;
    /** Less movement than this means the robot (or the localizer) didn't move at all. */
    static final double MIN_NUDGE_INCHES = 1.5;
    static final double MIN_NUDGE_DEGREES = 8;

    private PurePursuitDrive drive;
    private String directionProblem;
    private final List<String> directionLog = new ArrayList<>();

    @Override
    public void runOpMode() {
        Pose2d start = TestRoutes.TUNING_COURSE.startPose;
        drive = PurePursuitDrive.create(hardwareMap, start);
        drive.setRouteName("Auto Tuner");
        AutoTuner tuner = new AutoTuner(start, PurePursuitConfig.FOLLOWER, drive.holonomic);
        boolean bWasPressed = false;

        while (opModeInInit()) {
            if (gamepad1.b && !bWasPressed) {
                PurePursuitConfig.clearSavedTuning();
            }
            bWasPressed = gamepad1.b;

            drive.updatePoseEstimate();
            drive.reportIdle("place the robot at the tuning course start");
            telemetry.addLine("Put the robot at (-48, -48) facing +x (bottom-left lane), lane clear.");
            telemetry.addLine("It drives about 4 ft forward, strafes, and spins. Press Stop to abort.");
            telemetry.addLine("First it checks directions: answer on gamepad 1 with A = yes, B = no.");
            telemetry.addData("Drive", PurePursuitConfig.DRIVE_TYPE);
            telemetry.addData("Drive signs", "forward %.0f, strafe %.0f, turn %.0f",
                    PurePursuitConfig.FORWARD_SIGN, PurePursuitConfig.STRAFE_SIGN, PurePursuitConfig.TURN_SIGN);
            telemetry.addData("Tuning now", PurePursuitConfig.tuningSource());
            telemetry.addLine("Press B (gamepad 1) to delete the saved tuning and use the defaults.");
            telemetry.addData("Localizer pose", drive.getPose());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        checkDirections();
        // in the robot log too, so the result can be read from the Control Hub afterwards
        for (String line : directionLog) {
            RobotLog.ii("PPAutoTuner", "direction check: %s", line);
        }
        if (directionProblem != null) {
            RobotLog.ww("PPAutoTuner", "tuning didn't start: %s", directionProblem);
        }
        if (directionProblem != null || !opModeIsActive()) {
            drive.stop();
            while (opModeIsActive()) {
                drive.updatePoseEstimate();
                drive.reportIdle("stopped: " + directionProblem);
                telemetry.addLine("Tuning didn't start:");
                telemetry.addLine(String.valueOf(directionProblem));
                for (String line : directionLog) {
                    telemetry.addLine(line);
                }
                telemetry.update();
            }
            return;
        }

        // the tuner changes FOLLOWER as it goes; put it back if the run doesn't finish
        TuningFile before = TuningFile.of(PurePursuitConfig.FOLLOWER, new DriveSimulator.Params(), "");
        ElapsedTime loopTimer = new ElapsedTime();
        try {
            while (opModeIsActive() && !tuner.isDone()) {
                PoseVelocity2d velocity = drive.updatePoseEstimate();
                double dt = Math.min(loopTimer.seconds(), 0.1);
                loopTimer.reset();
                drive.setPowers(tuner.update(drive.getPose(), velocity, dt));
                drive.reportIdle(tuner.getStatus());

                telemetry.addData("Status", tuner.getStatus());
                for (String line : tuner.getLog()) {
                    telemetry.addLine(line);
                }
                telemetry.update();
            }
        } finally {
            drive.stop();
        }
        if (!tuner.isDone()) {
            tuner.abort("stopped early");
        }

        String saved;
        if (tuner.isAborted()) {
            before.applyTo(PurePursuitConfig.FOLLOWER);
            saved = "Not saved (the tuner didn't finish). Tuning is back to: " + PurePursuitConfig.tuningSource();
        } else {
            String when = new SimpleDateFormat("MMM d h:mm a", Locale.US).format(new Date());
            try {
                PurePursuitConfig.saveTuning(TuningFile.of(PurePursuitConfig.FOLLOWER, tuner.measuredDrive, when));
                saved = "Tuned and saved on the Control Hub. Every pure pursuit OpMode uses these now; nothing else to do.";
            } catch (IOException e) {
                saved = "Couldn't save (" + e.getMessage() + "). In use until the robot restarts.";
            }
        }
        RobotLog.ii("PPAutoTuner", saved);
        for (String line : tuner.javaLines()) {
            RobotLog.ii("PPAutoTuner", line);
        }

        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            drive.reportIdle(tuner.getStatus());
            telemetry.addData("Status", tuner.getStatus());
            telemetry.addLine(saved);
            if (!tuner.isAborted()) {
                telemetry.addLine(tuner.isMatched() ? "The robot stops where the paths say."
                        : "Not fully matched yet; these are the best values found.");
                telemetry.addLine("(Optional, for git: these can also go in PurePursuitConfig.MECANUM_TUNING.)");
                for (String line : tuner.javaLines()) {
                    telemetry.addLine(line);
                }
            }
            telemetry.addLine("");
            for (String line : directionLog) {
                telemetry.addLine(line);
            }
            for (String line : tuner.getLog()) {
                telemetry.addLine(line);
            }
            telemetry.update();
        }
    }

    // ---- direction check -----------------------------------------------------------------

    private enum Axis { FORWARD, STRAFE, TURN }

    /**
     * Nudges the robot along each axis and asks the driver which way it really went, so a
     * backwards drive axis is fixed (and saved) and a backwards localizer axis stops the run
     * before the tuner measures anything wrong. Leaves the robot about where it started.
     */
    private void checkDirections() {
        boolean changed = false;
        for (Axis axis : Axis.values()) {
            if (!opModeIsActive() || directionProblem != null) {
                break;
            }
            if (axis == Axis.STRAFE && !drive.holonomic) {
                continue;
            }
            changed |= checkAxis(axis);
        }
        if (changed) {
            try {
                PurePursuitConfig.saveDriveSigns(drive.holonomic);
                directionLog.add("Fixed drive directions saved on the Control Hub.");
            } catch (IOException e) {
                directionLog.add("Couldn't save the drive directions (" + e.getMessage() + "); in use until restart.");
            }
        }
        String signs = String.format(Locale.US, "Drive signs: forward %.0f, strafe %.0f, turn %.0f",
                PurePursuitConfig.FORWARD_SIGN, PurePursuitConfig.STRAFE_SIGN, PurePursuitConfig.TURN_SIGN);
        directionLog.add(signs);
        RobotLog.ii("PPAutoTuner", signs);
    }

    /** @return true if this axis's drive sign was flipped */
    private boolean checkAxis(Axis axis) {
        String name = axis == Axis.FORWARD ? "FORWARD (toward its front)"
                : axis == Axis.STRAFE ? "LEFT (sideways, without turning)" : "LEFT (counter-clockwise)";
        String verb = axis == Axis.TURN ? "turn " : "move ";

        Pose2d before = drive.getPose();
        nudge("direction check: " + axis.name().toLowerCase(Locale.US), axis, 1,
                axis == Axis.TURN ? Math.toRadians(NUDGE_DEGREES) : NUDGE_INCHES);
        double moved = movedAlong(axis, before, drive.getPose());
        boolean tooSmall = axis == Axis.TURN ? Math.abs(Math.toDegrees(moved)) < MIN_NUDGE_DEGREES
                : Math.abs(moved) < MIN_NUDGE_INCHES;

        boolean wentRight = ask("Did the robot " + verb + name + "?");
        if (!opModeIsActive()) {
            return false;
        }
        boolean flipped = false;
        if (!wentRight) {
            flipSign(axis);
            flipped = true;
        }
        String measured = axis == Axis.TURN
                ? String.format(Locale.US, "%.0f deg", Math.toDegrees(moved))
                : String.format(Locale.US, "%.1f in", moved);
        directionLog.add(String.format(Locale.US, "%s: robot went %s, localizer read %s%s",
                axis.name().toLowerCase(Locale.US), wentRight ? "the right way" : "backwards",
                measured, flipped ? " -> drive axis flipped" : ""));

        if (tooSmall) {
            directionProblem = "The localizer barely saw the " + axis.name().toLowerCase(Locale.US)
                    + " nudge (" + measured + "). Check the Pinpoint is plugged in and configured as \"pinpoint\".";
            return flipped;
        }
        // with the right drive sign, a nudge the robot really made the right way must read positive
        boolean localizerRight = (moved > 0) == wentRight;
        if (!localizerRight) {
            directionProblem = axis == Axis.FORWARD
                    ? "The localizer reads FORWARD backwards. Flip initialParDirection in PinpointLocalizer."
                    : axis == Axis.STRAFE
                    ? "The localizer reads SIDEWAYS backwards. Flip initialPerpDirection in PinpointLocalizer."
                    : "The localizer reads TURNING backwards. Check how the Pinpoint is mounted (it should be flat, label up).";
            return flipped;
        }

        // undo the nudge so the tuner starts where it was put; after a flip, +1 now moves the
        // robot the way it didn't go, which is back
        nudge("direction check: back", axis, wentRight ? -1 : 1, Math.abs(moved));
        return flipped;
    }

    /** Drives one axis at NUDGE_POWER (direction +1 or -1) for NUDGE_SECONDS, then lets it settle. */
    /**
     * Drives one axis at NUDGE_POWER (direction +1 or -1) until the localizer sees `target`
     * (inches, or radians for TURN) of movement either way, or NUDGE_SECONDS pass; then settles.
     */
    private void nudge(String status, Axis axis, double direction, double target) {
        double p = NUDGE_POWER * direction;
        PoseVelocity2d powers = axis == Axis.FORWARD ? new PoseVelocity2d(new Vector2d(p, 0), 0)
                : axis == Axis.STRAFE ? new PoseVelocity2d(new Vector2d(0, p), 0)
                : new PoseVelocity2d(new Vector2d(0, 0), p);
        Pose2d from = drive.getPose();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < NUDGE_SECONDS
                && Math.abs(movedAlong(axis, from, drive.getPose())) < target) {
            drive.setPowers(powers);
            drive.updatePoseEstimate();
            drive.reportIdle(status);
            telemetry.addData("Status", status);
            telemetry.update();
        }
        drive.stop();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 0.6) {
            drive.updatePoseEstimate();
            drive.reportIdle(status);
        }
    }

    /** How far the robot moved along the axis in its own frame: inches, or radians for TURN. */
    private static double movedAlong(Axis axis, Pose2d before, Pose2d after) {
        double dx = after.position.x - before.position.x;
        double dy = after.position.y - before.position.y;
        double h = before.heading.toDouble();
        switch (axis) {
            case FORWARD:
                return dx * Math.cos(h) + dy * Math.sin(h);
            case STRAFE:
                return -dx * Math.sin(h) + dy * Math.cos(h);
            default:
                return after.heading.minus(before.heading);
        }
    }

    /** Waits for gamepad 1: A = yes, B = no. Waits for both to be released first. */
    private boolean ask(String question) {
        while (opModeIsActive() && (gamepad1.a || gamepad1.b)) {
            idleWithQuestion(question);
        }
        while (opModeIsActive()) {
            if (gamepad1.a) {
                return true;
            }
            if (gamepad1.b) {
                return false;
            }
            idleWithQuestion(question);
        }
        return false;
    }

    private void idleWithQuestion(String question) {
        drive.stop();
        drive.updatePoseEstimate();
        drive.reportIdle("waiting for the driver: " + question);
        telemetry.addLine(question);
        telemetry.addLine("Gamepad 1: A = yes, B = no");
        for (String line : directionLog) {
            telemetry.addLine(line);
        }
        telemetry.update();
    }

    private static void flipSign(Axis axis) {
        switch (axis) {
            case FORWARD:
                PurePursuitConfig.FORWARD_SIGN = -PurePursuitConfig.FORWARD_SIGN;
                break;
            case STRAFE:
                PurePursuitConfig.STRAFE_SIGN = -PurePursuitConfig.STRAFE_SIGN;
                break;
            default:
                PurePursuitConfig.TURN_SIGN = -PurePursuitConfig.TURN_SIGN;
                break;
        }
    }
}
