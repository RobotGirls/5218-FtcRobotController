package org.firstinspires.ftc.teamcode.biobuzzautos;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;


import org.firstinspires.ftc.teamcode.mechanism.Turret;
import org.firstinspires.ftc.teamcode.purepursuit.MechanismBindings;
import org.firstinspires.ftc.teamcode.purepursuit.PurePursuitPath;
import org.firstinspires.ftc.teamcode.purepursuit.Route;
import org.firstinspires.ftc.teamcode.purepursuitautos.PurePursuitAutoBase;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;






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
import org.firstinspires.ftc.teamcode.purepursuitautos.PurePursuitAutoBase;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;

/**
 * Runs BioBuzzRoutes.LM2_BLUE_STANDARD_MECH with pure pursuit. At each "shoot" marker it spins up
 * the FlywheelMotor and feeds with the IntakeMotor; at each "intake" marker it runs the intake
 * while driving to pick up.
 *
 * The flywheel is optional: if "FlywheelMotor" isn't in the robot config, shoot steps skip the
 * spin-up and just feed, so the auto still runs before the flywheel is on the robot.
 */
@Config
@Autonomous(name = "LM2: Blue Short Autohola", group = "Biobuzz Autos")
public class lm2BlueShortAuto extends PurePursuitAutoBase {
    // same numbers as integrateMechAuto / the TeleOp

    /** Intake power: intake steps spin like B in the TeleOp, outtake steps like X. */
    public static double INTAKE_POWER = 1.0;
    public static double LAUNCHER_VELOCITY = 1000;
    /** A launcher step that winds up shoots once the launcher has spun this long. */
    public static double LAUNCHER_WIND_UP_SECONDS = 1.5;
    /** Placeholder: 0 keeps the turret still, so turret steps just wait. */
    public static double TURRET_POWER = 0;

    /** UDP port the FieldViewer sends mechanism settings to when "Send live to robot" is on. */
    private static final int LIVE_PORT = 11118;

    public static double SPEED_TOLERANCE = 0.05;   // ready when within 5% of target
    public static double SPINUP_TIMEOUT = 3;       // stop waiting after this many seconds

    public static final Route ROUTE = Route.builder(
                    "My Route", Route.Alliance.NONE, new Pose2d(-63, 12, Math.toRadians(0)))
            .description("Built in the FieldViewer")
            .follow(PurePursuitPath.builder().name("my route")
                    .to(-63, 12)
                    .build())
            .parallelMarker("launcher 1", 6)
            .marker("intake 1 (in)", 3)
            .follow(PurePursuitPath.builder().name("my route 2")
                    .to(-40, 48)
                    .to(24, 55)
                    .build())
            .build();

    private DcMotorEx intake, launcher;
    private Turret turret;
    /** When the launcher started spinning for a wind-up, or -1. */

    private volatile boolean listening;

    @Override
    protected Route route() {
        return ROUTE;
    }

    public static double FEED_SECONDS = 0.3;   // tune: just long enough for one ball

    private boolean launcherAtSpeed() {
        return launcher == null
                || Math.abs(launcher.getVelocity() - LAUNCHER_VELOCITY)
                <= LAUNCHER_VELOCITY * SPEED_TOLERANCE;
    }

    private Action feed(final int balls) {
        return new Action() {
            private int fed = 0;
            private boolean feeding = false;
            private long since = -1;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (intake == null) return false;
                long now = System.nanoTime();
                if (since < 0) since = now;
                double t = (now - since) / 1e9;
                if (launcher != null) packet.put("launcher velocity", launcher.getVelocity());

                if (!feeding && (launcherAtSpeed() || t > SPINUP_TIMEOUT)) {
                    intake.setPower(INTAKE_POWER);
                    feeding = true;
                    since = now;
                } else if (feeding && t > FEED_SECONDS) {
                    intake.setPower(0);
                    feeding = false;
                    since = now;
                    fed++;
                }
                return fed < balls;
            }
        };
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
            launcher.setDirection(DcMotorSimple.Direction.REVERSE);
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launcher.setVelocityPIDFCoefficients(250,0,0,11.3);
            launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        }
        if (hardwareMap.tryGet(DcMotor.class, "turret") != null) {
            turret = new Turret(hardwareMap);
            DcMotorEx turretMotor = hardwareMap.tryGet(DcMotorEx.class, "turret");
            if (turretMotor != null) {
                turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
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
        //        .register("launcher 1", () -> shoot(5))
                .register("launcher 1", () -> shoot(8))
                .register("intake 1 (in)", () -> feed(4))
                .register("turret 1", () -> runTurret(1))
                .register("intake 2 (in)", () -> runIntake(1, 2))
                .register("launcher 2", () -> shoot(2))
                .register("intake 3 (in)", () -> runIntake(1, 2));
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
        return new org.firstinspires.ftc.teamcode.biobuzzautos.lm2BlueShortAuto.Timed(seconds) {
            @Override void start() { if (intake != null) intake.setPower(direction * INTAKE_POWER); }
            @Override void end() { if (intake != null) intake.setPower(0); }
        };
    }

    /** Starts the launcher spinning during the drive to a shot; the shot waits for the rest. */


    /** Shoots for a while; after a wind-up, first waits until the launcher has spun long enough. */
    private Action shoot(final double seconds) {
        return new Action() {
            //private org.firstinspires.ftc.teamcode.biobuzzautos.lm2BlueShortAuto.Timed shot;
            private Timed shot;
            private long spinStart = -1;






            @Override
            public boolean run(TelemetryPacket packet) {


                if (shot == null) {
                    if (launcher != null) launcher.setVelocity(LAUNCHER_VELOCITY);
                    if (spinStart < 0) spinStart = System.nanoTime();

                //    boolean atSpeed = launcher == null
                //            || launcher.getVelocity() >= LAUNCHER_VELOCITY * 0.95;
                    boolean timedOut = (System.nanoTime() - spinStart) / 1e9 > SPINUP_TIMEOUT;
                    packet.put("launcher velocity", launcher != null ? launcher.getVelocity() : 0);
                    packet.put("launcher target", LAUNCHER_VELOCITY);

                    if (!launcherAtSpeed() && !timedOut) {
                        //packet.put("launcher", "spinning up");
                        return true;
                    }
//                    shot = new org.firstinspires.ftc.teamcode.biobuzzautos.lm2BlueShortAuto.Timed(seconds) {
//                        @Override void start() { }
//                        @Override void end() { if (launcher != null) launcher.setPower(0); }
//                    };
                    shot = new Timed(seconds) {
                        @Override void start() {}
                        @Override void end(){ if (launcher != null) launcher.setPower(0);}
                    };
                }
                return shot.run(packet);
            }
        };
    }

    /** Turret placeholder: runs at TURRET_POWER (0 for now) for a while. */
    private Action runTurret(final double seconds) {
        return new org.firstinspires.ftc.teamcode.biobuzzautos.lm2BlueShortAuto.Timed(seconds) {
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
                RobotLog.ww("PPLM2", "live mechanism settings off: %s", e);
            }
        }, "PPLM2BlueShortAutoCopy live settings");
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
                    case "launcherPower": LAUNCHER_VELOCITY = value; break;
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