package org.firstinspires.ftc.teamcode.purepursuitautos;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.mechanism.Turret;
import org.firstinspires.ftc.teamcode.purepursuit.MechanismBindings;
import org.firstinspires.ftc.teamcode.purepursuit.PurePursuitPath;
import org.firstinspires.ftc.teamcode.purepursuit.Route;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;

/**
 * "Risha's Auto", made in the FieldViewer path editor. Paste this into a new
 * file named PPRishaSAuto.java in TeamCode/.../purepursuitautos; no other file needs to change.
 *
 * Mechanism power and the launcher's wind-up are below, editable live in FTC Dashboard or from
 * the FieldViewer's Mechanisms card (with "Send live to robot" on). A mechanism whose motor
 * isn't in the robot config is skipped: its steps just wait, so the OpMode still runs.
 */
@Config
@Autonomous(name = "PP Risha's Auto", group = "Pure Pursuit")
public class PPTestMech2Tip extends PurePursuitAutoBase {
    /** Intake power: intake steps spin like B in the TeleOp, outtake steps like X. */
    public static double INTAKE_POWER = 0.8;
    public static double LAUNCHER_POWER = 0.6;
    /** A launcher step that winds up shoots once the launcher has spun this long. */
    public static double LAUNCHER_WIND_UP_SECONDS = 1.5;
    /** Placeholder: 0 keeps the turret still, so turret steps just wait. */
    public static double TURRET_POWER = -0.25;

    /** UDP port the FieldViewer sends mechanism settings to when "Send live to robot" is on. */
    private static final int LIVE_PORT = 11118;

    public static final Route ROUTE = Route.builder(
                    "Risha's Auto", Route.Alliance.NONE, new Pose2d(-72, 12, Math.toRadians(0)))
            .description("Built in the FieldViewer")
            .parallelMarker("launcher 1 wind-up", 0)
            .follow(PurePursuitPath.builder().name("risha's auto")
                    .to(-48, 12)
                    .build())
            .marker("launcher 1", 2)
            .follow(PurePursuitPath.builder().name("risha's auto 2")
                    .to(-36, 34)
                    .to(-24, 56)
                    .linearHeading(Math.toRadians(0), Math.toRadians(90))
                    .build())
            .marker("intake 1 (in)", 2)
            .parallelMarker("launcher 2 wind-up", 0)
            .follow(PurePursuitPath.builder().name("risha's auto 3")
                    .to(-12, 54)
                    .to(0, 52)
                    .to(12, 50)
                    .to(24, 48)
                    .to(33, 42)
                    .to(42, 36)
                    .to(42, 24)
                    .to(42, 12)
                    .linearHeading(Math.toRadians(90), Math.toRadians(180))
                    .build())
            .marker("launcher 2", 2)
            .follow(PurePursuitPath.builder().name("risha's auto 4")
                    .to(42, 60)
                    .fixedHeading(Math.toRadians(180))
                    .build())
            .build();

    private DcMotorEx intake, launcher;
    private Turret turret;
    /** When the launcher started spinning for a wind-up, or -1. */
    private long windUpStart = -1;
    private volatile boolean listening;

    @Override
    protected Route route() {
        return ROUTE;
    }

    @Override
    protected void initMechanisms() {
        // the names already used in the robot code; whichever is in the config is used
        intake = find("intake", "IntakeMotor");
        if (intake != null) {
            // same direction as the TeleOp: + intakes (B), - outtakes (X)
            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        launcher = find("launcher", "FlywheelMotor");
        if (launcher != null) {
            launcher.setDirection(DcMotorSimple.Direction.FORWARD);
            launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (hardwareMap.tryGet(DcMotor.class, "turret") != null) {
            turret = new Turret(hardwareMap);
        }
        note("Intake", intake);
        note("Launcher", launcher);
        if (turret == null) {
            telemetry.log().add("Turret not connected: its steps just wait");
        }
        startLiveListener();
    }

    @Override
    protected MechanismBindings<Action> mechanisms() {
        return new MechanismBindings<Action>()
                .register("launcher 1 wind-up", this::windUp)
                .register("launcher 1", () -> shoot(2))
                .register("intake 1 (in)", () -> runIntake(1, 2))
                .register("launcher 2 wind-up", this::windUp)
                .register("launcher 2", () -> shoot(2));
    }

    @Override
    protected void stopMechanisms() {
        listening = false;
        if (intake != null) intake.setPower(0);
        if (launcher != null) launcher.setPower(0);
        if (turret != null) turret.setPower(0);
    }

    // ---- mechanism steps ----------------------------------------------------------------

    /** Runs the intake for a while: direction 1 intakes (B in the TeleOp), -1 outtakes (X). */
    private Action runIntake(final int direction, final double seconds) {
        return new Timed(seconds) {
            @Override void start() { if (intake != null) intake.setPower(direction * INTAKE_POWER); }
            @Override void end() { if (intake != null) intake.setPower(0); }
        };
    }

    /** Starts the launcher spinning during the drive to a shot; the shot waits for the rest. */
    private Action windUp() {
        return packet -> {
            if (launcher != null) launcher.setPower(-LAUNCHER_POWER);
            windUpStart = System.nanoTime();
            return false;
        };
    }

    /** Shoots for a while; after a wind-up, first waits until the launcher has spun long enough. */
    private Action shoot(final double seconds) {
        return new Action() {
            private Timed shot;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (shot == null) {
                    if (windUpStart >= 0 && (System.nanoTime() - windUpStart) / 1e9 < LAUNCHER_WIND_UP_SECONDS) {
                        packet.put("launcher", "winding up");
                        return true;
                    }
                    shot = new Timed(seconds) {
                        @Override void start() { if (launcher != null) launcher.setPower(-LAUNCHER_POWER); }
                        @Override void end() {
                            if (launcher != null) launcher.setPower(0);
                            windUpStart = -1;
                        }
                    };
                }
                return shot.run(packet);
            }
        };
    }

    /** Turret placeholder: runs at TURRET_POWER (0 for now) for a while. */
    private Action runTurret(final double seconds) {
        return new Timed(seconds) {
            @Override void start() { if (turret != null) turret.setPower(TURRET_POWER); }
            @Override void end() { if (turret != null) turret.setPower(0); }
        };
    }

    /** Calls start(), waits, then calls end(). */
    private abstract static class Timed implements Action {
        private final double seconds;
        private long startedAt = -1;

        Timed(double seconds) {
            this.seconds = seconds;
        }

        abstract void start();

        abstract void end();

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startedAt < 0) {
                startedAt = System.nanoTime();
                start();
            }
            if ((System.nanoTime() - startedAt) / 1e9 < seconds) {
                return true;
            }
            end();
            return false;
        }
    }

    // ---- hardware -----------------------------------------------------------------------

    /** The first of these motor names that is in the robot config, or null. */
    private DcMotorEx find(String... names) {
        for (String name : names) {
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
            if (motor != null) {
                return motor;
            }
        }
        return null;
    }

    private void note(String what, DcMotorEx motor) {
        if (motor == null) {
            telemetry.log().add(what + " not connected: its steps just wait");
        }
    }

    // ---- live settings from the FieldViewer ---------------------------------------------

    /**
     * Listens for "FIELDVIEWER_MECH key=value;..." from the FieldViewer while this OpMode runs.
     * Nothing is sent unless "Send live to robot" is on in its Mechanisms card.
     */
    private void startLiveListener() {
        listening = true;
        Thread thread = new Thread(() -> {
            try (DatagramSocket socket = new DatagramSocket(null)) {
                socket.setReuseAddress(true);
                socket.bind(new InetSocketAddress(LIVE_PORT));
                socket.setSoTimeout(250);
                byte[] buffer = new byte[512];
                while (listening && !isStopRequested()) {
                    DatagramPacket packet = new DatagramPacket(buffer, buffer.length);
                    try {
                        socket.receive(packet);
                    } catch (SocketTimeoutException e) {
                        continue;
                    }
                    apply(new String(packet.getData(), 0, packet.getLength(), StandardCharsets.UTF_8));
                }
            } catch (Exception e) {
                RobotLog.ww("PPRishaSAuto", "live mechanism settings off: %s", e);
            }
        }, "PPRishaSAuto live settings");
        thread.setDaemon(true);
        thread.start();
    }

    private static void apply(String message) {
        if (!message.startsWith("FIELDVIEWER_MECH ")) {
            return;
        }
        for (String pair : message.substring("FIELDVIEWER_MECH ".length()).split(";")) {
            String[] kv = pair.split("=");
            if (kv.length != 2) {
                continue;
            }
            try {
                double value = Double.parseDouble(kv[1].trim());
                switch (kv[0].trim()) {
                    case "intakePower": INTAKE_POWER = value; break;
                    case "launcherPower": LAUNCHER_POWER = value; break;
                    case "windUpSeconds": LAUNCHER_WIND_UP_SECONDS = value; break;
                    case "turretPower": TURRET_POWER = value; break;
                    default: break;
                }
            } catch (NumberFormatException ignored) {
                // a garbled packet just changes nothing
            }
        }
    }
}
