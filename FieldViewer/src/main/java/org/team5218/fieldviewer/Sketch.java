package org.team5218.fieldviewer;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.purepursuit.PurePursuitPath;
import org.firstinspires.ftc.teamcode.purepursuit.Route;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * A path built in the FieldViewer's path editor. The first point is the start, the rest are
 * waypoints. Points can turn the robot while it drives to them and run mechanisms there.
 *
 * It is simulated like any other route and copied out as one complete OpMode file to paste
 * into a new file in TeamCode, so no existing robot file has to change. Wherever a point turns
 * or runs a mechanism the path is split into steps there, the way the routes in BioBuzzRoutes
 * are written: drive, mechanisms, drive, and so on.
 */
final class Sketch {
    enum Kind { INTAKE, LAUNCHER, TURRET }

    /** A mechanism run at a point. */
    static final class Mech {
        final Kind kind;
        /** True: the robot stops here while it runs. False: it runs during the drive to the next point. */
        final boolean stop;
        final double seconds;
        /** Intake only: spin the outtake way (like X in the TeleOp) instead of intaking (like B). */
        final boolean out;
        /** Launcher only: start spinning during the drive to this point. */
        final boolean windUp;
        /** Launcher only: how long it spins before this step shoots. */
        final double windUpSeconds;

        Mech(Kind kind, boolean stop, double seconds, boolean out, boolean windUp, double windUpSeconds) {
            this.kind = kind;
            this.stop = stop;
            this.seconds = Math.max(0, seconds);
            this.out = out;
            this.windUp = windUp;
            this.windUpSeconds = Math.max(0, windUpSeconds);
        }
    }

    /** One waypoint; speed / lookahead override the path's defaults for the segment ending here. */
    static final class Point {
        final double x, y;
        final Double speed, lookahead;
        /** Field heading (rad) to turn to while driving to this point, or null. Mecanum only. */
        final Double turnTo;
        final List<Mech> mechs;

        Point(double x, double y, Double speed, Double lookahead, Double turnTo, List<Mech> mechs) {
            this.x = x;
            this.y = y;
            this.speed = speed;
            this.lookahead = lookahead;
            this.turnTo = turnTo;
            this.mechs = mechs == null ? Collections.<Mech>emptyList() : mechs;
        }

        /** Points that turn or run something end a step of their own. */
        boolean splits() {
            return turnTo != null || !mechs.isEmpty();
        }
    }

    /** Mechanism power from the Mechanisms tab; these go at the top of the generated file. */
    static final class Settings {
        double intakePower = 0.8;
        double launcherPower = 0.6;
        double windUpSeconds = 1.5;
        double turretPower = 0;
    }

    final List<Point> points = new ArrayList<>();
    final Settings settings = new Settings();
    String name = "";
    boolean reversed;
    double moveSpeed = 0.6;
    double followDistance = 16;
    /** Field headings in radians; null means "not set". */
    Double startHeading, endHeading, fixedHeading;

    void add(double x, double y, Double speed, Double lookahead) {
        add(x, y, speed, lookahead, null, null);
    }

    void add(double x, double y, Double speed, Double lookahead, Double turnTo, List<Mech> mechs) {
        points.add(new Point(x, y, speed, lookahead, turnTo, mechs));
    }

    boolean isUsable() {
        return points.size() >= 2;
    }

    /** The chosen start heading, or facing the first waypoint (away from it when reversed). */
    double startHeading() {
        if (startHeading != null) {
            return startHeading;
        }
        Point a = points.get(0), b = points.get(1);
        double heading = Math.atan2(b.y - a.y, b.x - a.x) + (reversed ? Math.PI : 0);
        return wrap(heading);
    }

    private String displayName() {
        return name == null || name.trim().isEmpty() ? "My Route" : name.trim();
    }

    // ---- the steps, shared by the simulation and the Java -----------------------------------

    /** One drive step: the points it goes through and how it holds its heading. */
    private static final class Leg {
        final List<Point> points = new ArrayList<>();
        /** Turn from linearFrom to heading while driving (linearHeading). */
        Double linearFrom;
        /** Hold this heading (fixedHeading), or the end of the turn when linearFrom is set. */
        Double heading;
        Double endHeading;
    }

    /** One mechanism step. */
    private static final class Mark {
        final String name;
        final double seconds;
        final boolean parallel;
        /** The Supplier the generated OpMode registers for this marker. */
        final String binding;

        Mark(String name, double seconds, boolean parallel, String binding) {
            this.name = name;
            this.seconds = seconds;
            this.parallel = parallel;
            this.binding = binding;
        }
    }

    /** Legs and Marks in route order. */
    private List<Object> steps() {
        List<Object> steps = new ArrayList<>();
        int[] counts = new int[Kind.values().length];

        boolean holding = fixedHeading != null;
        double heading = holding ? fixedHeading : startHeading();

        // mechanisms at the start run before the robot moves
        addMarks(steps, points.get(0), counts, true);

        Leg leg = new Leg();
        for (int i = 1; i < points.size(); i++) {
            Point p = points.get(i);
            leg.points.add(p);
            boolean last = i == points.size() - 1;
            if (!p.splits() && !last) {
                continue;
            }
            if (p.turnTo != null) {
                leg.linearFrom = heading;
                leg.heading = p.turnTo;
                heading = p.turnTo;
                holding = true;
            } else if (holding) {
                leg.heading = heading;
            } else {
                // facing along the path: it ends facing the way its last segment goes
                Point a = leg.points.size() >= 2 ? leg.points.get(leg.points.size() - 2) : previous(i, leg);
                heading = wrap(Math.atan2(p.y - a.y, p.x - a.x) + (reversed ? Math.PI : 0));
            }
            if (last) {
                leg.endHeading = endHeading;
            }
            // a launcher that winds up starts during the drive to its point
            for (Mech m : p.mechs) {
                if (m.kind == Kind.LAUNCHER && m.windUp) {
                    int n = counts[Kind.LAUNCHER.ordinal()] + 1;
                    steps.add(new Mark("launcher " + n + " wind-up", 0, true, "this::windUp"));
                }
            }
            steps.add(leg);
            addMarks(steps, p, counts, false);
            leg = new Leg();
        }
        return steps;
    }

    /** The point the current leg starts from. */
    private Point previous(int index, Leg leg) {
        return points.get(index - leg.points.size());
    }

    /**
     * Mechanisms at one point. The ones the robot stops for run together: all but the longest
     * start as parallel markers so the stop lasts as long as the longest one. The ones that run
     * while driving start as parallel markers just before the next drive.
     */
    private void addMarks(List<Object> steps, Point p, int[] counts, boolean atStart) {
        List<Mark> stops = new ArrayList<>();
        List<Mark> drives = new ArrayList<>();
        for (Mech m : p.mechs) {
            int n = ++counts[m.kind.ordinal()];
            Mark mark;
            switch (m.kind) {
                case INTAKE:
                    mark = new Mark("intake " + n + (m.out ? " (out)" : " (in)"), m.seconds, !m.stop,
                            "() -> runIntake(" + (m.out ? "-1" : "1") + ", " + num(m.seconds) + ")");
                    break;
                case LAUNCHER:
                    if (m.windUp && atStart) {
                        // nothing to drive during, so it winds up here first
                        steps.add(new Mark("launcher " + n + " wind-up", 0, true, "this::windUp"));
                    }
                    double estimate = m.seconds + (m.windUp && atStart ? m.windUpSeconds : 0);
                    mark = new Mark("launcher " + n, estimate, !m.stop,
                            "() -> shoot(" + num(m.seconds) + ", " + num(m.windUp ? m.windUpSeconds : 0) + ")");
                    break;
                default:
                    mark = new Mark("turret " + n, m.seconds, !m.stop, "() -> runTurret(" + num(m.seconds) + ")");
                    break;
            }
            (m.stop ? stops : drives).add(mark);
        }
        if (!stops.isEmpty()) {
            Mark longest = stops.get(0);
            for (Mark m : stops) {
                if (m.seconds > longest.seconds) {
                    longest = m;
                }
            }
            for (Mark m : stops) {
                if (m != longest) {
                    steps.add(new Mark(m.name, m.seconds, true, m.binding));
                }
            }
            steps.add(new Mark(longest.name, longest.seconds, false, longest.binding));
        }
        for (Mark m : drives) {
            steps.add(new Mark(m.name, m.seconds, true, m.binding));
        }
    }

    private PurePursuitPath buildLeg(Leg leg, int number) {
        PurePursuitPath.Builder path = PurePursuitPath.builder().name(legName(number));
        for (Point p : leg.points) {
            path.moveSpeed(p.speed != null ? p.speed : moveSpeed)
                    .followDistance(p.lookahead != null ? p.lookahead : followDistance)
                    .to(p.x, p.y);
        }
        if (reversed) {
            path.reversed();
        }
        if (leg.linearFrom != null) {
            path.linearHeading(leg.linearFrom, leg.heading);
        } else if (leg.heading != null) {
            path.fixedHeading(leg.heading);
        }
        if (leg.endHeading != null) {
            path.endHeading(leg.endHeading);
        }
        return path.build();
    }

    private String legName(int number) {
        String base = displayName().toLowerCase(Locale.US);
        return number == 1 ? base : base + " " + number;
    }

    Route toRoute() {
        Point start = points.get(0);
        Route.Builder route = Route.builder("Sketch", Route.Alliance.NONE, new Pose2d(start.x, start.y, startHeading()))
                .description("Built in the FieldViewer");
        int legs = 0;
        for (Object step : steps()) {
            if (step instanceof Leg) {
                route.follow(buildLeg((Leg) step, ++legs));
            } else {
                Mark m = (Mark) step;
                if (m.parallel) {
                    route.parallelMarker(m.name, m.seconds);
                } else {
                    route.marker(m.name, m.seconds);
                }
            }
        }
        return route.build();
    }

    // ---- Java ---------------------------------------------------------------------------------

    /** A Java class name for the OpMode: "PP" + the route name in CamelCase. */
    String className() {
        StringBuilder sb = new StringBuilder("PP");
        for (String word : displayName().split("[^A-Za-z0-9]+")) {
            if (!word.isEmpty()) {
                sb.append(Character.toUpperCase(word.charAt(0))).append(word.substring(1));
            }
        }
        return sb.toString();
    }

    /** The route's steps as Route.builder Java, indented for the generated file. */
    private String routeJava(List<Object> steps) {
        Point start = points.get(0);
        String i1 = "            ";
        String i2 = "                    ";
        StringBuilder sb = new StringBuilder();
        sb.append("    public static final Route ROUTE = Route.builder(\n")
                .append("                    \"").append(quote(displayName())).append("\", Route.Alliance.NONE, new Pose2d(")
                .append(num(start.x)).append(", ").append(num(start.y)).append(", Math.toRadians(")
                .append(num(Math.toDegrees(startHeading()))).append(")))\n")
                .append(i1).append(".description(\"Built in the FieldViewer\")\n");
        int legs = 0;
        for (Object step : steps) {
            if (step instanceof Leg) {
                Leg leg = (Leg) step;
                sb.append(i1).append(".follow(PurePursuitPath.builder().name(\"").append(quote(legName(++legs))).append("\")\n");
                // only write a setting when it changes, like you would by hand
                double speed = 0.6, lookahead = 16;
                for (Point p : leg.points) {
                    double wantSpeed = p.speed != null ? p.speed : moveSpeed;
                    double wantLookahead = p.lookahead != null ? p.lookahead : followDistance;
                    if (Math.abs(wantSpeed - speed) > 1e-9) {
                        sb.append(i2).append(".moveSpeed(").append(num(wantSpeed)).append(")\n");
                        speed = wantSpeed;
                    }
                    if (Math.abs(wantLookahead - lookahead) > 1e-9) {
                        sb.append(i2).append(".followDistance(").append(num(wantLookahead)).append(")\n");
                        lookahead = wantLookahead;
                    }
                    sb.append(i2).append(".to(").append(num(p.x)).append(", ").append(num(p.y)).append(")\n");
                }
                if (reversed) {
                    sb.append(i2).append(".reversed()\n");
                }
                if (leg.linearFrom != null) {
                    sb.append(i2).append(".linearHeading(Math.toRadians(").append(num(Math.toDegrees(leg.linearFrom)))
                            .append("), Math.toRadians(").append(num(Math.toDegrees(leg.heading))).append("))\n");
                } else if (leg.heading != null) {
                    sb.append(i2).append(".fixedHeading(Math.toRadians(").append(num(Math.toDegrees(leg.heading))).append("))\n");
                }
                if (leg.endHeading != null) {
                    sb.append(i2).append(".endHeading(Math.toRadians(").append(num(Math.toDegrees(leg.endHeading))).append("))\n");
                }
                sb.append(i2).append(".build())\n");
            } else {
                Mark m = (Mark) step;
                sb.append(i1).append(m.parallel ? ".parallelMarker(\"" : ".marker(\"").append(quote(m.name))
                        .append("\", ").append(num(m.seconds)).append(")\n");
            }
        }
        sb.append(i1).append(".build();\n");
        return sb.toString();
    }

    /**
     * One complete OpMode file: the route, the mechanism settings (live editable in FTC
     * Dashboard), and what each marker does. Paste it into a new file in TeamCode.
     */
    String toJava() {
        List<Object> steps = steps();
        List<Mark> marks = new ArrayList<>();
        List<String> seen = new ArrayList<>();
        for (Object step : steps) {
            if (step instanceof Mark && !seen.contains(((Mark) step).name)) {
                marks.add((Mark) step);
                seen.add(((Mark) step).name);
            }
        }
        String cls = className();
        StringBuilder sb = new StringBuilder();
        sb.append("package org.firstinspires.ftc.teamcode.purepursuitautos;\n\n")
                .append("import com.acmerobotics.dashboard.config.Config;\n")
                .append("import com.acmerobotics.dashboard.telemetry.TelemetryPacket;\n")
                .append("import com.acmerobotics.roadrunner.Action;\n")
                .append("import com.acmerobotics.roadrunner.Pose2d;\n")
                .append("import com.qualcomm.robotcore.eventloop.opmode.Autonomous;\n")
                .append("import com.qualcomm.robotcore.hardware.DcMotor;\n")
                .append("import com.qualcomm.robotcore.hardware.DcMotorEx;\n")
                .append("import com.qualcomm.robotcore.hardware.DcMotorSimple;\n")
                .append("import com.qualcomm.robotcore.util.RobotLog;\n\n")
                .append("import org.firstinspires.ftc.teamcode.mechanism.Turret;\n")
                .append("import org.firstinspires.ftc.teamcode.purepursuit.MechanismBindings;\n")
                .append("import org.firstinspires.ftc.teamcode.purepursuit.PurePursuitPath;\n")
                .append("import org.firstinspires.ftc.teamcode.purepursuit.Route;\n\n")
                .append("import java.net.DatagramPacket;\n")
                .append("import java.net.DatagramSocket;\n")
                .append("import java.net.InetSocketAddress;\n")
                .append("import java.net.SocketTimeoutException;\n")
                .append("import java.nio.charset.StandardCharsets;\n\n")
                .append("/**\n")
                .append(" * \"").append(quote(displayName())).append("\", made in the FieldViewer path editor. Paste this into a new\n")
                .append(" * file named ").append(cls).append(".java in TeamCode/.../purepursuitautos; no other file needs to change.\n")
                .append(" *\n")
                .append(" * Mechanism power is below, editable live in FTC Dashboard or from the FieldViewer's Mechanisms\n")
                .append(" * card (with \"Send live to robot\" on). Each launcher step's shoot and wind-up times are in\n")
                .append(" * mechanisms(). A mechanism whose motor isn't in the robot config is skipped: its steps just\n")
                .append(" * wait, so the OpMode still runs.\n")
                .append(" */\n")
                .append("@Config\n")
                .append("@Autonomous(name = \"PP ").append(quote(displayName())).append("\", group = \"Pure Pursuit\")\n")
                .append("public class ").append(cls).append(" extends PurePursuitAutoBase {\n")
                .append("    /** Intake power: intake steps spin like B in the TeleOp, outtake steps like X. */\n")
                .append("    public static double INTAKE_POWER = ").append(num(settings.intakePower)).append(";\n")
                .append("    public static double LAUNCHER_POWER = ").append(num(settings.launcherPower)).append(";\n")
                .append("    /** Placeholder: 0 keeps the turret still, so turret steps just wait. */\n")
                .append("    public static double TURRET_POWER = ").append(num(settings.turretPower)).append(";\n\n")
                .append("    /** UDP port the FieldViewer sends mechanism settings to when \"Send live to robot\" is on. */\n")
                .append("    private static final int LIVE_PORT = 11118;\n\n")
                .append(routeJava(steps)).append("\n")
                .append("    private DcMotorEx intake, launcher;\n")
                .append("    private Turret turret;\n")
                .append("    /** When the launcher started spinning for a wind-up, or -1. */\n")
                .append("    private long windUpStart = -1;\n")
                .append("    private volatile boolean listening;\n\n")
                .append("    @Override\n")
                .append("    protected Route route() {\n")
                .append("        return ROUTE;\n")
                .append("    }\n\n")
                .append("    @Override\n")
                .append("    protected void initMechanisms() {\n")
                .append("        // the names already used in the robot code; whichever is in the config is used\n")
                .append("        intake = find(\"intake\", \"IntakeMotor\");\n")
                .append("        if (intake != null) {\n")
                .append("            // same direction as the TeleOp: + intakes (B), - outtakes (X)\n")
                .append("            intake.setDirection(DcMotorSimple.Direction.REVERSE);\n")
                .append("            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);\n")
                .append("        }\n")
                .append("        launcher = find(\"launcher\", \"FlywheelMotor\");\n")
                .append("        if (launcher != null) {\n")
                .append("            launcher.setDirection(DcMotorSimple.Direction.FORWARD);\n")
                .append("            launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);\n")
                .append("        }\n")
                .append("        if (hardwareMap.tryGet(DcMotor.class, \"turret\") != null) {\n")
                .append("            turret = new Turret(hardwareMap);\n")
                .append("        }\n")
                .append("        note(\"Intake\", intake);\n")
                .append("        note(\"Launcher\", launcher);\n")
                .append("        if (turret == null) {\n")
                .append("            telemetry.log().add(\"Turret not connected: its steps just wait\");\n")
                .append("        }\n")
                .append("        startLiveListener();\n")
                .append("    }\n\n")
                .append("    @Override\n")
                .append("    protected MechanismBindings<Action> mechanisms() {\n")
                .append("        return new MechanismBindings<Action>()");
        for (Mark m : marks) {
            sb.append("\n                .register(\"").append(quote(m.name)).append("\", ").append(m.binding).append(")");
        }
        sb.append(";\n")
                .append("    }\n\n")
                .append("    @Override\n")
                .append("    protected void stopMechanisms() {\n")
                .append("        listening = false;\n")
                .append("        if (intake != null) intake.setPower(0);\n")
                .append("        if (launcher != null) launcher.setPower(0);\n")
                .append("        if (turret != null) turret.setPower(0);\n")
                .append("    }\n\n")
                .append("    // ---- mechanism steps ----------------------------------------------------------------\n\n")
                .append("    /** Runs the intake for a while: direction 1 intakes (B in the TeleOp), -1 outtakes (X). */\n")
                .append("    private Action runIntake(final int direction, final double seconds) {\n")
                .append("        return new Timed(seconds) {\n")
                .append("            @Override void start() { if (intake != null) intake.setPower(direction * INTAKE_POWER); }\n")
                .append("            @Override void end() { if (intake != null) intake.setPower(0); }\n")
                .append("        };\n")
                .append("    }\n\n")
                .append("    /** Starts the launcher spinning during the drive to a shot; the shot waits for the rest. */\n")
                .append("    private Action windUp() {\n")
                .append("        return packet -> {\n")
                .append("            if (launcher != null) launcher.setPower(-LAUNCHER_POWER);\n")
                .append("            windUpStart = System.nanoTime();\n")
                .append("            return false;\n")
                .append("        };\n")
                .append("    }\n\n")
                .append("    /**\n")
                .append("     * Shoots for a while. After a wind-up, first waits until the launcher has spun windUpSeconds\n")
                .append("     * (0 for a step without wind-up).\n")
                .append("     */\n")
                .append("    private Action shoot(final double seconds, final double windUpSeconds) {\n")
                .append("        return new Action() {\n")
                .append("            private Timed shot;\n\n")
                .append("            @Override\n")
                .append("            public boolean run(TelemetryPacket packet) {\n")
                .append("                if (shot == null) {\n")
                .append("                    if (windUpStart >= 0 && (System.nanoTime() - windUpStart) / 1e9 < windUpSeconds) {\n")
                .append("                        packet.put(\"launcher\", \"winding up\");\n")
                .append("                        return true;\n")
                .append("                    }\n")
                .append("                    shot = new Timed(seconds) {\n")
                .append("                        @Override void start() { if (launcher != null) launcher.setPower(-LAUNCHER_POWER); }\n")
                .append("                        @Override void end() {\n")
                .append("                            if (launcher != null) launcher.setPower(0);\n")
                .append("                            windUpStart = -1;\n")
                .append("                        }\n")
                .append("                    };\n")
                .append("                }\n")
                .append("                return shot.run(packet);\n")
                .append("            }\n")
                .append("        };\n")
                .append("    }\n\n")
                .append("    /** Turret placeholder: runs at TURRET_POWER (0 for now) for a while. */\n")
                .append("    private Action runTurret(final double seconds) {\n")
                .append("        return new Timed(seconds) {\n")
                .append("            @Override void start() { if (turret != null) turret.setPower(TURRET_POWER); }\n")
                .append("            @Override void end() { if (turret != null) turret.setPower(0); }\n")
                .append("        };\n")
                .append("    }\n\n")
                .append("    /** Calls start(), waits, then calls end(). */\n")
                .append("    private abstract static class Timed implements Action {\n")
                .append("        private final double seconds;\n")
                .append("        private long startedAt = -1;\n\n")
                .append("        Timed(double seconds) {\n")
                .append("            this.seconds = seconds;\n")
                .append("        }\n\n")
                .append("        abstract void start();\n\n")
                .append("        abstract void end();\n\n")
                .append("        @Override\n")
                .append("        public boolean run(TelemetryPacket packet) {\n")
                .append("            if (startedAt < 0) {\n")
                .append("                startedAt = System.nanoTime();\n")
                .append("                start();\n")
                .append("            }\n")
                .append("            if ((System.nanoTime() - startedAt) / 1e9 < seconds) {\n")
                .append("                return true;\n")
                .append("            }\n")
                .append("            end();\n")
                .append("            return false;\n")
                .append("        }\n")
                .append("    }\n\n")
                .append("    // ---- hardware -----------------------------------------------------------------------\n\n")
                .append("    /** The first of these motor names that is in the robot config, or null. */\n")
                .append("    private DcMotorEx find(String... names) {\n")
                .append("        for (String name : names) {\n")
                .append("            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);\n")
                .append("            if (motor != null) {\n")
                .append("                return motor;\n")
                .append("            }\n")
                .append("        }\n")
                .append("        return null;\n")
                .append("    }\n\n")
                .append("    private void note(String what, DcMotorEx motor) {\n")
                .append("        if (motor == null) {\n")
                .append("            telemetry.log().add(what + \" not connected: its steps just wait\");\n")
                .append("        }\n")
                .append("    }\n\n")
                .append("    // ---- live settings from the FieldViewer ---------------------------------------------\n\n")
                .append("    /**\n")
                .append("     * Listens for \"FIELDVIEWER_MECH key=value;...\" from the FieldViewer while this OpMode runs.\n")
                .append("     * Nothing is sent unless \"Send live to robot\" is on in its Mechanisms card.\n")
                .append("     */\n")
                .append("    private void startLiveListener() {\n")
                .append("        listening = true;\n")
                .append("        Thread thread = new Thread(() -> {\n")
                .append("            try (DatagramSocket socket = new DatagramSocket(null)) {\n")
                .append("                socket.setReuseAddress(true);\n")
                .append("                socket.bind(new InetSocketAddress(LIVE_PORT));\n")
                .append("                socket.setSoTimeout(250);\n")
                .append("                byte[] buffer = new byte[512];\n")
                .append("                while (listening && !isStopRequested()) {\n")
                .append("                    DatagramPacket packet = new DatagramPacket(buffer, buffer.length);\n")
                .append("                    try {\n")
                .append("                        socket.receive(packet);\n")
                .append("                    } catch (SocketTimeoutException e) {\n")
                .append("                        continue;\n")
                .append("                    }\n")
                .append("                    apply(new String(packet.getData(), 0, packet.getLength(), StandardCharsets.UTF_8));\n")
                .append("                }\n")
                .append("            } catch (Exception e) {\n")
                .append("                RobotLog.ww(\"").append(cls).append("\", \"live mechanism settings off: %s\", e);\n")
                .append("            }\n")
                .append("        }, \"").append(cls).append(" live settings\");\n")
                .append("        thread.setDaemon(true);\n")
                .append("        thread.start();\n")
                .append("    }\n\n")
                .append("    private static void apply(String message) {\n")
                .append("        if (!message.startsWith(\"FIELDVIEWER_MECH \")) {\n")
                .append("            return;\n")
                .append("        }\n")
                .append("        for (String pair : message.substring(\"FIELDVIEWER_MECH \".length()).split(\";\")) {\n")
                .append("            String[] kv = pair.split(\"=\");\n")
                .append("            if (kv.length != 2) {\n")
                .append("                continue;\n")
                .append("            }\n")
                .append("            try {\n")
                .append("                double value = Double.parseDouble(kv[1].trim());\n")
                .append("                switch (kv[0].trim()) {\n")
                .append("                    case \"intakePower\": INTAKE_POWER = value; break;\n")
                .append("                    case \"launcherPower\": LAUNCHER_POWER = value; break;\n")
                .append("                    case \"turretPower\": TURRET_POWER = value; break;\n")
                .append("                    default: break;\n")
                .append("                }\n")
                .append("            } catch (NumberFormatException ignored) {\n")
                .append("                // a garbled packet just changes nothing\n")
                .append("            }\n")
                .append("        }\n")
                .append("    }\n")
                .append("}\n");
        return sb.toString();
    }

    private static String quote(String s) {
        return s.replace("\\", "").replace("\"", "'");
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    /** Up to two decimals, no trailing zeros: 90, 0.65, 12.5 (89.99999 from degree math prints 90). */
    private static String num(double value) {
        double rounded = Math.round(value * 100) / 100.0;
        if (rounded == Math.rint(rounded)) {
            return String.valueOf((long) rounded);
        }
        return String.format(Locale.US, "%.2f", rounded).replaceAll("0+$", "");
    }
}
