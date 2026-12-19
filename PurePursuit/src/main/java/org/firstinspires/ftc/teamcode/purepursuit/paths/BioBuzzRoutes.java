package org.firstinspires.ftc.teamcode.purepursuit.paths;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.purepursuit.PurePursuitPath;
import org.firstinspires.ftc.teamcode.purepursuit.Route;
import org.firstinspires.ftc.teamcode.purepursuit.Route.Alliance;

/**
 * BioBuzz autonomous routes. These are the same start poses and moves as the Road Runner autos
 * in teamcode/biobuzzautos (tested on the starter bot), rewritten as pure pursuit paths.
 *
 * Those autos drive a tank drive with heading 0, so a lineToX towards -x was really driving
 * backwards; those legs use .reversed() here so the robot doesn't spin around first.
 */
public final class BioBuzzRoutes {
    private BioBuzzRoutes() {}

    /** Marker name the shooter auto maps to its launch Action. */
    public static final String SHOOT = "shoot";
    /** Marker name the mecanum autos map to running the intake while they drive. */
    public static final String INTAKE = "intake";
    /** Marker name the starter bot autos map to spinning the launcher up while they drive. */
    public static final String SPIN_UP = "spinUp";


    public static final Route BLUE_GARDEN_PARK = Route.builder(
                    "BLUE Garden Park", Alliance.BLUE, new Pose2d(-66, 34, 0))
            .description("Drive above the center structure, then back into the blue zone.")
            .follow(PurePursuitPath.builder().name("across the field")
                    .to(24, 43)
                    .build())
            .follow(PurePursuitPath.builder().name("back into zone")
                    .moveSpeed(0.5)
                    .to(24, 60)
                    .reversed()
                    .build())
            .build();

    public static final Route BLUE_CORNER_PARK = Route.builder(
                    "BLUE Corner Park", Alliance.BLUE, new Pose2d(66, 60, 0))
            .description("Back out of the corner into the blue zone.")
            .follow(PurePursuitPath.builder().name("to park")
                    .to(48, 60)
                    .reversed()
                    .build())
            .build();



    public static final Route RED_FLOWER_PARK = Route.builder(
                    "RED Flower Park", Alliance.RED, new Pose2d(10, -60, 0))
            .description("Back up along the red wall into the red zone.")
            .follow(PurePursuitPath.builder().name("to park")
                    .to(-12,-51)
                    .to(-12, -57)
                    .reversed()
                    .build())
            .build();

    public static final Route RED_GARDEN_PARK = Route.builder(
                    "RED Garden Park", Alliance.RED, new Pose2d(66, -34, 0))
            .description("Back up below the center structure, then drive into the red zone.")
            .follow(PurePursuitPath.builder().name("across the field")
                    .to(-36, -36)
                    .reversed()
                    .build())
            .follow(PurePursuitPath.builder().name("into zone")
                    .moveSpeed(0.5)
                    .to(-27, -54)
                    .build())
            .build();

    public static final Route RED_CORNER_PARK = Route.builder(
                    "RED Corner Park", Alliance.RED, new Pose2d(-60, -66, 0))
            .description("Drive out of the corner into the red zone.")
            .follow(PurePursuitPath.builder().name("to park")
                    .to(-46, -66)
                    .build())
            .build();

    public static final Route BLUE_GARDEN_SHOOTER = Route.builder(
                    "BLUE Garden Park + Shooter", Alliance.BLUE, new Pose2d(-66, 34, 0))
            .description("BLUE Garden Park, then spin up the launcher and feed artifacts.")
            .follow(PurePursuitPath.builder().name("across the field")
                    .to(34, 34)
                    .build())
            .follow(PurePursuitPath.builder().name("back into zone")
                    .moveSpeed(0.5)
                    .to(34, 60)
                    .reversed()
                    .build())
            .marker(SHOOT, 3.5)
            .build();

    /** Drive and turn power for the starter bot autos (1 is full power; paths default to 0.6). */
    public static final double STARTERBOT_SPEED = 1.0;
    /** Feeding time in blue/redStarterBotShootAuto; the launcher is already spun up on arrival. */
    private static final double STARTERBOT_SHOOT_SECONDS = 4;

    /**
     * Starter bot (tank), kept on the blue (upper) half the whole time. The hive is tipped so its
     * left side is the one to shoot into. The launcher is on the drive's back, so the robot starts
     * against the left wall with its back to the hive (heading 180) and no turn at the start.
     *
     * The shooting spot (x = -45, y = 11, back straight at the hive) is the tested distance:
     * 19.5 in from the structure's side to the robot center. 5 in closer hit the hive's bottom.
     *
     * After shooting it backs over the top of the structure (y = 44 clears its y = 25.5 edge by
     * more than half the robot) and up into the blue zone, ending at y = 54 so it stays well
     * clear of the wall (y = 61 touched it, 57.5 was still too close).
     */
    public static final Route BLUE_STARTERBOT_SHOOT = Route.builder(
                    "BLUE StarterBot Shoot", Alliance.BLUE, new Pose2d(-63, 11, Math.toRadians(180)))
            .description("Back straight to the left side of the blue hive, shoot, then park in the blue zone; never leaves the blue half.")
            .parallelMarker(SPIN_UP, 0)
            .follow(starterBotPath("to the hive").to(-45, 11)
                    .reversed()
                    .endHeading(Math.toRadians(180)).build())
            .marker(SHOOT, STARTERBOT_SHOOT_SECONDS)
            .follow(starterBotPath("back to park").to(-38, 40).to(0, 44).to(40, 44).to(40, 54)
                    .reversed().build())
            .build();

    /**
     * RED_STARTERBOT_SHOOT is BLUE turned 180 degrees about the field center (the field is point
     * symmetric, not mirrored), so it stays on the red (lower) half: start against the right wall
     * with its back to the red hive, shoot into its right side from the same tested distance, then
     * back under the structure into the red zone.
     */
    public static final Route RED_STARTERBOT_SHOOT = Route.builder(
                    "RED StarterBot Shoot", Alliance.RED, new Pose2d(63, -11, Math.toRadians(0)))
            .description("Back straight to the right side of the red hive, shoot, then park in the red zone; never leaves the red half.")
            .parallelMarker(SPIN_UP, 0)
            .follow(starterBotPath("to the hive").to(45, -11)
                    .reversed()
                    .endHeading(Math.toRadians(0)).build())
            .marker(SHOOT, STARTERBOT_SHOOT_SECONDS)
            .follow(starterBotPath("back to park").to(38, -40).to(0, -44).to(-40, -44).to(-40, -54)
                    .reversed().build())
            .build();

    /** A starter bot path builder at full drive and turn speed. */
    private static PurePursuitPath.Builder starterBotPath(String name) {
        return PurePursuitPath.builder().name(name)
                .moveSpeed(STARTERBOT_SPEED)
                .turnSpeed(STARTERBOT_SPEED);
    }

    // Mecanum autos from issue-30-autonomousBiobuzz (biobuzzautos/*Mech*Auto), written to drive
    // like the MeepMeep preview: every leg starts where the last one ended. strafeToLinearHeading
    // turns evenly along the leg, strafeTo keeps the heading, turn() turns by an amount the same
    // way Road Runner does, and the intake runs alongside the pickup leg like the ParallelAction.

    public static final Route BLUE_MECH_SHORT_TEST = Route.builder(
                    "BLUE Mech Short Test", Alliance.BLUE, new Pose2d(-10, 60, 0))
            .description("Shoot, pick up at the far wall, shoot again, then leave the zone.")
            .waitSeconds(2)
            .follow(strafeToLinearHeading("to shoot", -48, 12, 0, 0))
            .waitSeconds(3)
            .marker(SHOOT, 2)
            .parallelMarker(INTAKE, 2)
            .follow(strafeToLinearHeading("to pickup", 55, 17, 0, 5))
            .follow(strafeToLinearHeading("into pickup", 60, 17, 5, 45))
            .waitSeconds(3)
            .follow(strafeToLinearHeading("to shoot 2", 35, 10, 45, 0))
            .waitSeconds(3)
            .marker(SHOOT, 2)
            .follow(strafeToLinearHeading("out of zone", 40, 56, 0, 0))
            .build();
    public static final Route BLUE_MECH_SHORT = Route.builder(
                    "BLUE Mech Short", Alliance.BLUE, new Pose2d(-10, 60,0))
            .description("Shoot and")
            .follow(strafeToLinearHeading("to shoot", -58, 12, 0, 0 ))
                    .marker(SHOOT, 3)
                    .follow(strafeToLinearHeading("to park", 48,12,0,0))
                    .follow(strafeToLinearHeading("to park", 60,17,0,0))
                    .follow(strafeToLinearHeading("to park", 44,60,0,0))

            .build();
    public static final Route BLUE_CORNER_MECH = Route.builder(
                    "LM2: Blue Cor. Mech", Alliance.NONE, new Pose2d(60, 63, 0))
            .description("to shoot")
            .follow(strafeToLinearHeading("to shoot", -48, 36,0,0))
            .follow(strafeToLinearHeading("to shoot", -48, 12,0,0))
            .follow(strafeToLinearHeading("turn to goal", -48, 12,0,0))
            .marker(SHOOT, 3)
            .description("to pick up from flower")
            .follow(strafeToLinearHeading("to pick up", 48, 9,0,-90))
            .follow(strafeToLinearHeading("to pick up", 55, 24,0,0))
            .waitSeconds(3)
            .description("to second shoot")
            .follow(strafeToLinearHeading("to pick up", 39, 12,0,0))
            .description("to park")
            .follow(strafeToLinearHeading("to park" ,40,9,40.9,180))
            .build();

    public static final Route LM2_BLUE_GARDEN_MECH = Route.builder(
                    "LM2: BLUE GARDEN MECH", Route.Alliance.NONE, new Pose2d(-63, 36, Math.toRadians(-90)))
            .description("Built in the FieldViewer")
            .follow(PurePursuitPath.builder().name("lm2: blue garden mech")
                    .to(-63, 8)
                    .to(-45, 8)
                    .build())
            .marker("launcher 1", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue garden mech 2")
                    .to(-45, 39)
                    .to(-63, 57)
                    .linearHeading(Math.toRadians(0), Math.toRadians(180))
                    .build())
            .marker("intake 1 (in)",2)
            .follow(PurePursuitPath.builder().name("lm2: blue garden mech 3")
                    .to(0, 48)
                    .to(48, 36)
                    .to(48, 12)
                    .fixedHeading(Math.toRadians(90))
                    .reversed()
                    .build())
            .marker("turret 1", 1)
            .marker("launcher 2", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue garden mech 4")
                    .to(60, 24)
                    .to(48, 12)
                    .reversed()
                    .fixedHeading(90)
                    .build())
            .marker("launcher 3", 3)
            .follow(PurePursuitPath.builder().name("lm2: blue garden mech 5")
                    .to(-24, 60)
                    .fixedHeading(Math.toRadians(90))
                    .build())
            .marker("intake 2 (in)", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue garden mech 6")
                    .to(24, 60)
                    .build())
            .build();
    public static final Route LM2BLUEGARDENSHORT = Route.builder(
                    "LM2: Blue Garden Short", Route.Alliance.NONE, new Pose2d(-12, 63, Math.toRadians(-128.8)))
            .description("Built in the FieldViewer")
            .follow(PurePursuitPath.builder().name("LM2: Blue Garden Short")
                    .to(-53, 12)
                    .fixedHeading(Math.toRadians(0))
                    .build())
            .parallelMarker("launcher 1", 3.5)
            .marker("intake 1 (in)", 3.5)
            .follow(PurePursuitPath.builder().name("LM2: Blue Garden Short")
                    .to(48, 12)
                    .to(48, 58)
                    .fixedHeading(Math.toRadians(0))
                    .build())
            .build();

    public static final Route LM2REDSHORT = Route.builder(
                    "LM2: Red Short", Route.Alliance.NONE, new Pose2d(63, -12, Math.toRadians(180)))
            .description("Built in the FieldViewer")
            .follow(PurePursuitPath.builder().name("my route")
                    .to(41, -12)
                    .build())
            .parallelMarker("intake 1 (in)", 3.5)
            .marker("launcher 1", 3.5)
            .follow(PurePursuitPath.builder().name("my route 2")
                    .to(48, 60)
                    .build())
            .build();


    public static final Route LM2BLUESHORT = Route.builder(
                    "LM2: BLUE SHORT", Route.Alliance.NONE, new Pose2d(-63, 12, Math.toRadians(0)))
            .description("Built in the FieldViewer")
            .follow(PurePursuitPath.builder().name("my route")
                    .to(-40, 12)
                    .build())
            .parallelMarker("launcher 1", 3)
            .marker("intake 1 (in)", 3)
            .follow(PurePursuitPath.builder().name("my route 2")
                    .to(-40, 48)
                    .to(24, 55)
                    .build())
            .build();




    public static final Route LM2_BLUE_STANDARD_MECH = Route.builder(
                    "LM2: Blue Standard Mech ", Route.Alliance.NONE, new Pose2d(-62, 12, Math.toRadians(0)))
            .description("Built in the FieldViewer")
            .follow(PurePursuitPath.builder().name("lm2: blue standard mech copy")
                    .to(-48, 12)
                    .reversed()
                    .fixedHeading(Math.toRadians(0))
                    .build())
            .marker("launcher 1", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue standard mech copy 2")
                    .to(-54, 34.5)
                  //  .linearHeading(Math.toRadians(0), Math.toRadians(180))
                 //   .reversed()
                    .to(-60,57)
                    .linearHeading(Math.toRadians(0), Math.toRadians(180))
                    .build())
            .marker("intake 1 (in)", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue standard mech copy 3")
                    .to(43, 40)
                    .to(36, 12)
                    .reversed()
                    .fixedHeading(Math.toRadians(180))
                    .build())
            .marker("turret 1", 1)
            .follow(PurePursuitPath.builder().name("lm2: blue standard mech copy 4")
                    .to(60, 19)
                    .reversed()
                    .linearHeading(Math.toRadians(180), Math.toRadians(45))
                    .build())
            .marker("intake 2 (in)", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue standard mech copy 5")
                    .to(43, 12)
                    .reversed()
                    .fixedHeading(Math.toRadians(45))
                    .build())
            .marker("launcher 2", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue standard mech copy 6")
                    .to(-21, 60)
                    .reversed()
                    .fixedHeading(Math.toRadians(45))
                    .build())
            .marker("intake 3 (in)", 2)
            .follow(PurePursuitPath.builder().name("lm2: blue standard mech copy 7")
                    .to(30, 60)
                    .reversed()
                    .fixedHeading(Math.toRadians(45))
                    .build())
            .build();
    public static final Route LM2_RED_STANDARD_MECH = Route.builder(
                    "LM2: Red Standard Mech", Alliance.NONE, new Pose2d(63, -12, Math.toRadians(180)))
            .description("to shoot preloaded")
                    .follow(strafeToLinearHeading("to shoot", 48, -12,0,180))
                    .marker(SHOOT,3)
            .description("to pick up from garden")
                    .follow(strafeToLinearHeading("to pick up", 63, -63,-80.5,0))
                    .waitSeconds(3)
                    .parallelMarker(INTAKE,2)
            .description("to shoot from garden")
                    .follow(strafeToLinearHeading("to shoot garden", -12, -48,0,0))
                    .follow(strafeToLinearHeading("to shoot garden", -48, -12,0,0))
                    .marker(SHOOT,3)
            .description("to collect from flower 1 and shoot")
                    .follow(strafeToLinearHeading("to pick up", -57, -24,0,180))
                    .waitSeconds(3)
                    .follow(strafeToLinearHeading("to pick up", -45, -12,0,0))
                    .marker(SHOOT, 3)
            .description("to collect from flower 2")
                    .follow(strafeToLinearHeading("to pick up", 20, -63,89.6,90))
            .description("to park")
                    .follow(strafeToLinearHeading("to park", -27, -63,0,0))
            .build();


    public static final Route RED_MECH_SHORT = Route.builder(
                    "RED Mech Short", Alliance.RED, new Pose2d(56, -34, 0))
            .description("Drive to shoot (launcher off for now), pick up, then park.")
            .waitSeconds(3)
            .follow(strafeToLinearHeading("to shoot", 38, -16, 0, 0))
            .waitSeconds(3)
            // launcher is commented out in the Road Runner version, so no SHOOT markers yet
            .parallelMarker(INTAKE, 2)
            .follow(strafeToLinearHeading("to pickup", -55, -20, 0, 0))
            .waitSeconds(3)
            .follow(strafeTo("to park", -34, -60, 0))
            .build();

    public static final Route BLUE_MECH_CORNER = Route.builder(
                    "BLUE Mech Corner", Alliance.BLUE, new Pose2d(56, 60, 0))
            .description("Along the blue wall to shoot, pick up, then shoot from the middle.")
            .waitSeconds(2)
            .follow(strafeToLinearHeading("to shoot", -52, 56, 0, 0))
            .turn(Math.toRadians(-90))
            .waitSeconds(3)
            .marker(SHOOT, 2)
            .parallelMarker(INTAKE, 2)
            .follow(strafeToLinearHeading("to pickup", -20, 56, -90, 0))
            .turn(Math.toRadians(90))
            .waitSeconds(3)
            .follow(strafeToLinearHeading("to shoot 2", 35, 10, 90, 0))
            .marker(SHOOT, 2)
            .build();

    public static final Route BLUE_MECH_FLOWER = Route.builder(
                    "BLUE Mech Flower", Alliance.BLUE, new Pose2d(0, 60, 0))
            .description("Shoot from the left, pick up by the wall, shoot from the right.")
            .waitSeconds(2)
            .follow(strafeToLinearHeading("to shoot", -52, 15, 0, 0))
            .waitSeconds(3)
            .marker(SHOOT, 2)
            .parallelMarker(INTAKE, 2)
            .follow(strafeTo("to pickup", -20, 56, 0))
            .turn(Math.toRadians(90))
            .waitSeconds(3)
            .follow(strafeToLinearHeading( "to shoot 2", 35, 60, 90, 0))
            .marker(SHOOT, 2)
            .build();

    // starts at (0, -60) like the MeepMeep preview; the OpMode on issue-30 says (0, 60)
    public static final Route RED_MECH_FLOWER = Route.builder(
                    "RED Mech Flower", Alliance.RED, new Pose2d(0, -60, 0))
            .description("Shoot from the right, pick up by the red wall, shoot from the left.")
            .waitSeconds(2)
            .follow(strafeToLinearHeading("to shoot", 45, -16, 0, 0))
            .turn(Math.toRadians(180))
            .waitSeconds(3)
            .marker(SHOOT, 2)
            .parallelMarker(INTAKE, 2)
            .follow(strafeTo("to pickup", 25, -56, 180))
            .turn(Math.toRadians(90))
            .waitSeconds(3)
            .follow(strafeToLinearHeading("to shoot 2", -35, -60, 270, 0))
            .marker(SHOOT, 2)
            .build();

    public static final Route RED_MECH_CORNER = Route.builder(
                    "RED Mech Corner", Alliance.RED, new Pose2d(-60, -60, 0))
            .description("Along the red wall, up to shoot, pick up, then shoot from the left.")
            .waitSeconds(2)
            .follow(strafeToLinearHeading("along the wall", 38, -52, 0, 0))
            .follow(strafeToLinearHeading("to shoot", 38, -15, 0, 180))
            .waitSeconds(3)
            .marker(SHOOT, 2)
            .parallelMarker(INTAKE, 2)
            .follow(strafeTo("to pickup", 20, -55, 180))
            .turn(Math.toRadians(90))
            .waitSeconds(3)
            .follow(strafeToLinearHeading("to shoot 2", -34, -56, 270, 0))
            .marker(SHOOT, 2)
            .build();

    /** Road Runner's strafeTo: drive straight to (x, y) keeping the heading (degrees). */
    private static PurePursuitPath strafeTo(String name, double x, double y, double headingDegrees) {
        return PurePursuitPath.builder().name(name)
                .to(x, y)
                .fixedHeading(Math.toRadians(headingDegrees))
                .build();
    }

    /** Road Runner's strafeToLinearHeading: turn evenly from one heading to another (degrees). */
    private static PurePursuitPath strafeToLinearHeading(String name, double x, double y,
                                                         double fromDegrees, double toDegrees) {
        return PurePursuitPath.builder().name(name)
                .to(x, y)
                .linearHeading(Math.toRadians(fromDegrees), Math.toRadians(toDegrees))
                .build();
    }

    public static final Route BLUE_GARDEN_PARK_COPY = Route.builder(
                    "BLUE Garden Park copy", Alliance.NONE, new Pose2d(-66, 34, Math.toRadians(0)))
            .follow(PurePursuitPath.builder().name("blue garden park copy")
                    .to(34, 34)
                    .moveSpeed(0.5)
                    .to(34, 60)
                    .build())
            .build();

    public static final Route BLUE_SHOOTER_STARTER_BOT_COPY = Route.builder(
                    "BLUE Shooter starter bot copy", Alliance.NONE, new Pose2d(-63, 12, Math.toRadians(180)))
            .follow(PurePursuitPath.builder().name("blue shooter starter bot copy")
                    .to(-39, 12)
                    .reversed()
                    .build())
            .marker(SHOOT, 3.5)
            .build();

    public static final Route BLUE_FLOWER_PARK = Route.builder(
                    "BLUE Flower Park", Alliance.NONE, new Pose2d(-10, 60, Math.toRadians(0)))
            .follow(PurePursuitPath.builder().name("blue flower park")
                    .to(2, 48)
                    .to(36, 56)
                    .build())
            .build();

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

}