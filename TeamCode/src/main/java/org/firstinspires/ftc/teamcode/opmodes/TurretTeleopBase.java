package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.mechanism.mechanismTest.LimelightDriverStationStream;
import org.firstinspires.ftc.teamcode.mechanism.mechanismTest.LimelightStreamRelay;
import org.firstinspires.ftc.teamcode.purepursuit.ftc.PoseStorage;
import org.firstinspires.ftc.teamcode.purepursuit.ftc.PurePursuitDrive;

import java.util.Arrays;
import java.util.List;

/**
 * Mecanum TeleOp with a turret that aims itself at the hive from the Pinpoint pose, a flywheel
 * whose speed follows the distance to the hive, intake and transfer. The Red and Blue OpModes
 * only pick the alliance.
 *
 * Driver 1 (gamepad1): drives like LimelightTelop (MecanumTeleopDrive): right stick drives and
 *   strafes, left stick turns, hold RB for slow mode,
 *   BACK = look for an AprilTag again and correct the position.
 * Driver 2 (gamepad2): LT / RT = aim at the hive side on the driver's left / right,
 *   LB / RB = turn the turret left / right by hand (auto-aim resumes on release),
 *   Y = flywheel on, A = feed, B = intake in, X = intake out, dpad up / down = flywheel trim.
 *
 * Start every match with the turret facing the robot's front: its encoder zeroes on init.
 * Every mechanism and sensor is optional (tryGet), so a part missing from the config is skipped
 * and shown on telemetry instead of crashing. Nothing moves until PLAY.
 */
@Config
public abstract class TurretTeleopBase extends OpMode {
    // ---- Drive ----
    public static double SLOW_MODE_SCALE = 0.4;

    // ---- Turret (goBILDA 5203 60 RPM, 64T pinion on a 176T turret ring) ----
    /** Encoder ticks per output turn of the 60 RPM Yellow Jacket (99.5:1). */
    public static double TURRET_MOTOR_TICKS_PER_REV = 2786.2;
    public static double TURRET_PINION_TEETH = 64;
    public static double TURRET_RING_TEETH = 176;
    /** The wires allow 180 deg each way from forward; this keeps a 10 deg safety margin. */
    public static double TURRET_LIMIT_DEG = 170;
    public static double TURRET_POWER = 0.8;
    public static double TURRET_MANUAL_DEG_PER_SEC = 90;
    /** Flip if LB turns the turret right instead of left. */
    public static boolean TURRET_MOTOR_REVERSED = false;
    /** Turret center relative to the drivetrain center, inches (+x forward, +y left). */
    public static double TURRET_OFFSET_X = -1.0;
    public static double TURRET_OFFSET_Y = 0.0;

    // ---- Hive aim points (field inches), on the tested shooting line y = +-11 ----
    public static double HIVE_SIDE_X = 25.5;
    public static double HIVE_Y = 11;

    // ---- Flywheel ----
    /**
     * Distance from the turret to the aim point (in) and the flywheel speed for it (ticks/s).
     * 19.5 in is the tested shooting spot (x = +-45). 1800 ticks/s is the estimate for the old
     * 0.70 power shot; the rest scale with the square root of distance. Tune from real shots.
     */
    static final double[] FLYWHEEL_DISTANCES = {12, 19.5, 30, 42, 54, 66, 80};
    static final double[] FLYWHEEL_VELOCITIES = {1410, 1800, 2230, 2640, 2700, 2700, 2700};
    public static double FLYWHEEL_TRIM_STEP = 25;
    /** Feed only once the flywheel is this close to its target speed. */
    public static double FLYWHEEL_READY_FRACTION = 0.92;
    /** Used if the flywheel encoder reads nothing, so the flywheel still spins. */
    public static double FLYWHEEL_FALLBACK_POWER = 0.70;

    // ---- Intake / transfer ----
    public static double INTAKE_POWER = 1.0;
    public static double TRANSFER_POWER = 1.0;

    // ---- Limelight position correction ----
    /** True when the Limelight rides on the turret. Its camera pose must then be set relative
     *  to the turret's center of rotation in the Limelight web page. */
    public static boolean LIMELIGHT_ON_TURRET = true;
    public static double LIMELIGHT_WINDOW_SECONDS = 3;
    public static int LIMELIGHT_SAMPLES = 5;
    /** Ignore a Limelight fix that disagrees with the auto's pose by more than this. */
    public static double LIMELIGHT_MAX_CORRECTION_IN = 24;
    /** Skip a Limelight result older than this; the robot may have moved since it was taken. */
    public static long LIMELIGHT_MAX_STALENESS_MS = 100;

    // ---- Limelight video (FieldViewer Live, Dashboard, Driver Station Camera Stream) ----
    /** The Limelight's MJPEG server, reachable only from the Control Hub over USB. */
    private static final String LIMELIGHT_HOST = "172.29.0.1";
    private static final int LIMELIGHT_STREAM_PORT = 5800;
    /** Robot Wi-Fi port FieldViewer reads the video from (WebServer.LIMELIGHT_RELAY_PORT). */
    private static final int LIMELIGHT_RELAY_PORT = 11117;
    public static int DASHBOARD_CAMERA_FPS = 5;

    private static final double FIELD_HALF = 72;

    /** True for the red alliance OpMode. */
    protected abstract boolean isRed();

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx intake, flywheel, turret;
    private CRServo transfer;
    private Limelight3A limelight;
    private LimelightStreamRelay streamRelay;
    private LimelightDriverStationStream cameraStream;
    private PinpointLocalizer localizer;
    private PurePursuitDrive viewer;

    private String poseSource = "unknown";
    private boolean poseKnown;
    private boolean leftSide = true;
    private double manualTurretDeg;
    private double flywheelTrim;
    private boolean lastDpadUp, lastDpadDown;
    private boolean flywheelEncoderDead;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime flywheelOnTimer = new ElapsedTime();
    private final ElapsedTime limelightTimer = new ElapsedTime();
    private boolean limelightSearching;
    private int llCount;
    private double llSumX, llSumY, llSumSin, llSumCos;
    /** Limelight timestamp of the last frame averaged, so one frame isn't counted twice. */
    private double lastLimelightFrame = Double.NaN;
    private String limelightStatus = "not connected";

    @Override
    public void init() {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        MecanumTeleopDrive.setDirections(frontLeft, frontRight, backLeft, backRight);
        for (DcMotorEx motor : driveMotors()) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        intake = hardwareMap.tryGet(DcMotorEx.class, "IntakeMotor");
        if (intake != null) {
            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        flywheel = hardwareMap.tryGet(DcMotorEx.class, "FlywheelMotor");
        if (flywheel != null) {
            flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        transfer = hardwareMap.tryGet(CRServo.class, "transferServo");

        turret = hardwareMap.tryGet(DcMotorEx.class, "TurretMotor");
        if (turret != null) {
            turret.setDirection(TURRET_MOTOR_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Zero here: the turret must face the robot's front at init.
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
        }

        Pose2d autoPose = PoseStorage.take();
        try {
            localizer = new PinpointLocalizer(hardwareMap, MecanumDrive.PARAMS.inPerTick,
                    autoPose != null ? autoPose : new Pose2d(0, 0, 0),
                    com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection.FORWARD);
            if (autoPose != null) {
                poseKnown = true;
                poseSource = "from auto";
            }
            viewer = new PurePursuitDrive(viewerHardware(), true);
            viewer.setRouteName("TeleOp " + (isRed() ? "RED" : "BLUE"));
        } catch (RuntimeException e) {
            RobotLog.ee("TurretTeleop", e, "Pinpoint not available");
            localizer = null;
            poseSource = "no Pinpoint";
        }

        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(isRed() ? 1 : 0);
            limelight.start();
            limelightStatus = "waiting for PLAY";
            startCameraStream();
        }

        telemetry.addData("Status", "Initialized " + (isRed() ? "RED" : "BLUE"));
        telemetry.addData("Turret", turret != null ? "found, zeroed (must face front)" : "not connected (TurretMotor)");
        telemetry.addData("Flywheel", flywheel != null ? "found" : "NOT FOUND (FlywheelMotor)");
        telemetry.addData("Intake", intake != null ? "found" : "NOT FOUND (IntakeMotor)");
        telemetry.addData("Transfer", transfer != null ? "found" : "not connected (transferServo)");
        telemetry.addData("Pinpoint", localizer != null ? "found" : "NOT FOUND (pinpoint)");
        telemetry.addData("Limelight", limelight != null ? "found" : "not connected (limelight)");
        if (streamRelay != null) {
            telemetry.addData("Limelight video", "%s (FieldViewer Live, 192.168.43.1:8080/dash)",
                    streamRelay.getStatus());
        }
        telemetry.addData("Position", poseSource);
    }

    @Override
    public void init_loop() {
        if (localizer != null) {
            localizer.update();
            viewer.reportIdle("waiting for start");
        }
    }

    @Override
    public void start() {
        if (turret != null) {
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(TURRET_POWER);
        }
        startLimelightSearch();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        if (localizer != null) {
            viewer.updatePoseEstimate();
        }
        if (gamepad1.back && !limelightSearching) {
            startLimelightSearch();
        }
        updateLimelight();

        drive();

        if (gamepad2.left_trigger > 0.5) leftSide = true;
        if (gamepad2.right_trigger > 0.5) leftSide = false;

        Vector2d target = hiveTarget();
        Vector2d turretPos = turretCenter();
        double distance = poseKnown && turretPos != null
                ? target.minus(turretPos).norm() : FLYWHEEL_DISTANCES[1];

        updateTurret(dt, target, turretPos);
        boolean ready = updateFlywheel(distance);
        updateIntakeAndTransfer(ready);

        if (localizer != null) {
            viewer.reportIdle("teleop");
        }
        showTelemetry(distance);
    }

    @Override
    public void stop() {
        for (DcMotorEx motor : driveMotors()) motor.setPower(0);
        if (intake != null) intake.setPower(0);
        if (flywheel != null) flywheel.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (turret != null) turret.setPower(0);
        stopCameraStream();
        if (limelight != null) limelight.stop();
    }

    // ---------------------------------------------------------------- Limelight video

    /**
     * Relays the Limelight video onto the robot Wi-Fi for FieldViewer and feeds frames to FTC
     * Dashboard and the Driver Station Camera Stream. Video only; aiming doesn't depend on it.
     */
    private void startCameraStream() {
        streamRelay = new LimelightStreamRelay(LIMELIGHT_HOST, LIMELIGHT_STREAM_PORT, LIMELIGHT_RELAY_PORT);
        streamRelay.start();
        cameraStream = new LimelightDriverStationStream(LIMELIGHT_HOST, LIMELIGHT_STREAM_PORT);
        CameraStreamServer.getInstance().setSource(cameraStream);
        FtcDashboard.getInstance().startCameraStream(cameraStream, DASHBOARD_CAMERA_FPS);
    }

    /** Frees relay port 11117 so the next OpMode can open it. */
    private void stopCameraStream() {
        if (cameraStream != null) {
            FtcDashboard.getInstance().stopCameraStream();
            CameraStreamServer.getInstance().setSource(null);
            cameraStream.stop();
            cameraStream = null;
        }
        if (streamRelay != null) {
            streamRelay.stop();
            streamRelay = null;
        }
    }

    // ---------------------------------------------------------------- drive

    /** Robot-centric mecanum drive, the same as LimelightTelop. */
    private void drive() {
        MecanumTeleopDrive.drive(gamepad1, gamepad1.right_bumper ? SLOW_MODE_SCALE : 1.0,
                frontLeft, frontRight, backLeft, backRight);
    }

    /** Forward, strafe right, turn clockwise; scaled so no wheel exceeds 1. */
    private void setMecanumPowers(double forward, double strafe, double turn) {
        MecanumTeleopDrive.setPowers(forward, strafe, turn, frontLeft, frontRight, backLeft, backRight);
    }

    private List<DcMotorEx> driveMotors() {
        return Arrays.asList(frontLeft, frontRight, backLeft, backRight);
    }

    // ---------------------------------------------------------------- turret

    /**
     * The hive side to aim at. Blue LT is the side the blue starter auto shoots (x < 0); red is
     * the same turned 180 degrees about the field center.
     */
    private Vector2d hiveTarget() {
        double sign = isRed() ? -1 : 1;
        double x = (leftSide ? -HIVE_SIDE_X : HIVE_SIDE_X) * sign;
        return new Vector2d(x, HIVE_Y * sign);
    }

    private Vector2d turretCenter() {
        if (localizer == null) return null;
        Pose2d pose = localizer.getPose();
        return pose.position.plus(pose.heading.times(new Vector2d(TURRET_OFFSET_X, TURRET_OFFSET_Y)));
    }

    private double ticksPerTurretDeg() {
        return TURRET_MOTOR_TICKS_PER_REV * (TURRET_RING_TEETH / TURRET_PINION_TEETH) / 360.0;
    }

    private double turretAngleDeg() {
        return turret == null ? 0 : turret.getCurrentPosition() / ticksPerTurretDeg();
    }

    private void updateTurret(double dt, Vector2d target, Vector2d turretPos) {
        if (turret == null) return;

        boolean manual = gamepad2.left_bumper || gamepad2.right_bumper;
        double goalDeg;
        if (manual) {
            if (gamepad2.left_bumper) manualTurretDeg += TURRET_MANUAL_DEG_PER_SEC * dt;
            if (gamepad2.right_bumper) manualTurretDeg -= TURRET_MANUAL_DEG_PER_SEC * dt;
            goalDeg = manualTurretDeg;
        } else if (poseKnown && turretPos != null) {
            double fieldAngle = Math.atan2(target.y - turretPos.y, target.x - turretPos.x);
            double robotHeading = localizer.getPose().heading.toDouble();
            // The range is one turn centered on forward, so the wrapped angle is the only way there.
            goalDeg = Math.toDegrees(Rotation2d.exp(fieldAngle - robotHeading).toDouble());
            manualTurretDeg = goalDeg;
        } else {
            goalDeg = manualTurretDeg; // no position yet: hold where the driver left it
        }

        goalDeg = Range.clip(goalDeg, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
        manualTurretDeg = Range.clip(manualTurretDeg, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
        turret.setTargetPosition((int) Math.round(goalDeg * ticksPerTurretDeg()));
        turret.setPower(TURRET_POWER);
    }

    // ---------------------------------------------------------------- flywheel / intake

    private double flywheelTarget(double distance) {
        double[] d = FLYWHEEL_DISTANCES;
        double[] v = FLYWHEEL_VELOCITIES;
        int n = Math.min(d.length, v.length);
        double base;
        if (distance <= d[0]) {
            base = v[0];
        } else if (distance >= d[n - 1]) {
            base = v[n - 1];
        } else {
            int i = 1;
            while (distance > d[i]) i++;
            double t = (distance - d[i - 1]) / (d[i] - d[i - 1]);
            base = v[i - 1] + t * (v[i] - v[i - 1]);
        }
        return base + flywheelTrim;
    }

    /** Returns true when the flywheel is up to speed for a shot. */
    private boolean updateFlywheel(double distance) {
        if (gamepad2.dpad_up && !lastDpadUp) flywheelTrim += FLYWHEEL_TRIM_STEP;
        if (gamepad2.dpad_down && !lastDpadDown) flywheelTrim -= FLYWHEEL_TRIM_STEP;
        lastDpadUp = gamepad2.dpad_up;
        lastDpadDown = gamepad2.dpad_down;

        if (flywheel == null) return false;
        if (!gamepad2.y) {
            flywheel.setPower(0);
            flywheelOnTimer.reset();
            return false;
        }

        double velocity = flywheel.getVelocity();
        if (!flywheelEncoderDead && flywheelOnTimer.seconds() > 1.5 && Math.abs(velocity) < 50) {
            // Asking for speed but reading none: the encoder cable is probably unplugged.
            flywheelEncoderDead = true;
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (flywheelEncoderDead) {
            flywheel.setPower(FLYWHEEL_FALLBACK_POWER);
            return flywheelOnTimer.seconds() > 1.5;
        }
        double target = flywheelTarget(distance);
        flywheel.setVelocity(target);
        return velocity >= target * FLYWHEEL_READY_FRACTION;
    }

    private void updateIntakeAndTransfer(boolean flywheelReady) {
        boolean feeding = gamepad2.a && flywheelReady;
        double intakePower = 0;
        if (gamepad2.x) {
            intakePower = -INTAKE_POWER;
        } else if (feeding || gamepad2.b) {
            // The intake motor also drives the transfer, so it runs while feeding too.
            intakePower = INTAKE_POWER;
        }
        if (intake != null) intake.setPower(intakePower);
        if (transfer != null) transfer.setPower(feeding ? TRANSFER_POWER : 0);
    }

    // ---------------------------------------------------------------- Limelight

    private void startLimelightSearch() {
        if (limelight == null || localizer == null) return;
        limelightSearching = true;
        llCount = 0;
        llSumX = llSumY = llSumSin = llSumCos = 0;
        limelightTimer.reset();
        limelightStatus = "looking for a tag";
    }

    /**
     * For the first few seconds after PLAY (or after BACK), averages Limelight AprilTag poses
     * and moves the odometry there. With a pose from the auto it only corrects x/y and keeps the
     * Pinpoint heading; without one it also takes the heading.
     */
    private void updateLimelight() {
        if (!limelightSearching) return;
        if (limelightTimer.seconds() > LIMELIGHT_WINDOW_SECONDS) {
            limelightSearching = false;
            if (llCount == 0) limelightStatus = "no tag seen";
            return;
        }

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getFiducialResults().isEmpty()) return;
        // The loop runs faster than the camera, so the same frame comes back several times.
        if (result.getTimestamp() == lastLimelightFrame) return;
        if (result.getStaleness() > LIMELIGHT_MAX_STALENESS_MS) return;
        lastLimelightFrame = result.getTimestamp();
        Pose3D botpose = result.getBotpose();
        if (botpose == null) return;
        Position p = botpose.getPosition();
        double x = p.unit.toInches(p.x);
        double y = p.unit.toInches(p.y);
        if (Math.abs(x) > FIELD_HALF || Math.abs(y) > FIELD_HALF || (x == 0 && y == 0)) return;

        double yaw = botpose.getOrientation().getYaw(AngleUnit.RADIANS);
        llSumX += x;
        llSumY += y;
        llSumSin += Math.sin(yaw);
        llSumCos += Math.cos(yaw);
        llCount++;
        if (llCount < LIMELIGHT_SAMPLES) return;

        limelightSearching = false;
        Vector2d seen = new Vector2d(llSumX / llCount, llSumY / llCount);
        double seenYaw = Math.atan2(llSumSin, llSumCos);
        Pose2d current = localizer.getPose();

        double heading;
        if (poseKnown) {
            heading = current.heading.toDouble();
        } else {
            heading = LIMELIGHT_ON_TURRET ? seenYaw - Math.toRadians(turretAngleDeg()) : seenYaw;
        }
        Rotation2d rotation = Rotation2d.exp(heading);
        // On the turret the Limelight reports the turret's center, not the robot's.
        Vector2d robot = LIMELIGHT_ON_TURRET
                ? seen.minus(rotation.times(new Vector2d(TURRET_OFFSET_X, TURRET_OFFSET_Y)))
                : seen;

        double correction = robot.minus(current.position).norm();
        if (poseKnown && correction > LIMELIGHT_MAX_CORRECTION_IN) {
            limelightStatus = String.format("ignored, %.0f in from odometry", correction);
            return;
        }
        localizer.setPose(new Pose2d(robot, rotation));
        limelightStatus = String.format("corrected %.1f in", poseKnown ? correction : 0.0);
        poseSource = poseKnown ? poseSource + " + Limelight" : "Limelight";
        poseKnown = true;
    }

    // ---------------------------------------------------------------- telemetry / viewer

    private void showTelemetry(double distance) {
        telemetry.addData("Alliance / side", "%s / %s", isRed() ? "RED" : "BLUE",
                leftSide ? "LEFT (LT)" : "RIGHT (RT)");
        if (localizer != null) {
            Pose2d pose = localizer.getPose();
            telemetry.addData("Position", "%s (%.1f, %.1f) %.0f deg", poseKnown ? poseSource : "UNKNOWN",
                    pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
        } else {
            telemetry.addData("Position", "no Pinpoint, auto-aim off");
        }
        if (!poseKnown) {
            telemetry.addLine("Position unknown: run an auto first or let the Limelight see a tag (BACK)");
        }
        telemetry.addData("Limelight", limelightStatus);
        if (turret != null) {
            boolean manual = gamepad2.left_bumper || gamepad2.right_bumper;
            telemetry.addData("Turret", "%s  angle %.1f deg, target %.1f deg",
                    manual ? "MANUAL" : poseKnown ? "auto-aim" : "holding",
                    turretAngleDeg(), turret.getTargetPosition() / ticksPerTurretDeg());
        } else {
            telemetry.addData("Turret", "not connected");
        }
        telemetry.addData("Distance to hive", poseKnown ? String.format("%.1f in", distance) : "unknown (using 19.5 in)");
        if (flywheel != null) {
            telemetry.addData("Flywheel", "%s  target %.0f, actual %.0f ticks/s, trim %+.0f",
                    gamepad2.y ? "ON" : "off", flywheelTarget(distance), flywheel.getVelocity(), flywheelTrim);
            if (flywheelEncoderDead) {
                telemetry.addLine("Flywheel encoder reads 0: running at fixed power. Check its encoder cable.");
            }
        } else {
            telemetry.addData("Flywheel", "not connected");
        }
        telemetry.addData("Transfer", transfer == null ? "not connected" : gamepad2.a ? "feeding" : "off");
        telemetry.addData("Slow mode", gamepad1.right_bumper ? "ON" : "off");
    }

    /** Lets PurePursuitDrive stream this TeleOp's pose to the FieldViewer. */
    private PurePursuitDrive.Hardware viewerHardware() {
        return new PurePursuitDrive.Hardware() {
            @Override
            public PoseVelocity2d updatePoseEstimate() {
                return localizer.update();
            }

            @Override
            public Pose2d getPose() {
                return localizer.getPose();
            }

            @Override
            public void setPose(Pose2d pose) {
                localizer.setPose(pose);
            }

            @Override
            public void setDrivePowers(PoseVelocity2d powers) {
                // Road Runner powers are x forward, y left, counter-clockwise turn.
                setMecanumPowers(powers.linearVel.x, -powers.linearVel.y, -powers.angVel);
            }

            @Override
            public List<DcMotorEx> driveMotors() {
                return TurretTeleopBase.this.driveMotors();
            }
        };
    }
}
