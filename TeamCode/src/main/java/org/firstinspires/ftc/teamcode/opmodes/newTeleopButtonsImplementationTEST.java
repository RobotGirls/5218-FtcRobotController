package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.mechanism.Turret;
import org.firstinspires.ftc.teamcode.mechanism.mechanismTest.LimelightSensor;

/**
 * Mecanum TeleOp with intake, flywheel and a turret with Limelight auto-align.
 *
 * Driver 1 (gamepad1): drives like LimelightTelop (MecanumTeleopDrive): right stick drives and
 *   strafes, left stick turns, hold RB for slow mode.
 * Driver 2 (gamepad2):
 *   B = intake in (with gecko wheels), X = intake out (clears jams),
 *   left stick up = flywheel, right stick X = turret (manual),
 *   A = toggle Limelight auto-align (press once to turn on, again to turn off).
 *
 * Mechanisms are looked up with tryGet, so a part missing from the robot config is skipped
 * and shown on telemetry instead of crashing on init. The Limelight must be in the config.
 */
@TeleOp(name = "LM2CompTeleopBiobuzz isaiscool", group = "Competition")
public class newTeleopButtonsImplementationTEST extends OpMode {
    /** Drive speed while slow mode (gamepad1 RB) is held. */
    static final double SLOW_MODE_SCALE = 0.4;

    static final double INTAKE_POWER = 1.0;
    static final double GECKO_POWER = 0.5;

    static final double TURRET_POWER = 0.25;
    static final double FLYWHEEL_VELOCITY = 1000;   // ticks/s, tuned target

    /** Which alliance's tags the Limelight looks for. */
    private static final boolean IS_RED = true;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;

    private DcMotorEx intake;
    private DcMotorEx flywheel;
    private CRServo geckoLeft, geckoRight;

    private Turret turret;
    private LimelightSensor limelightSensor;

    // Limelight auto-align toggle (A on gamepad 2)
    private boolean autoAlign = false;
    private boolean lastA = false;

    @Override
    public void init() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        MecanumTeleopDrive.setDirections(frontLeft, frontRight, backLeft, backRight);

        for (DcMotorEx motor : new DcMotorEx[] {frontLeft, frontRight, backLeft, backRight}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        turret = new Turret(hardwareMap);
        limelightSensor = new LimelightSensor(hardwareMap, telemetry, IS_RED);

        intake = hardwareMap.tryGet(DcMotorEx.class, "IntakeMotor");
        if (intake != null) {
            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        flywheel = hardwareMap.tryGet(DcMotorEx.class, "FlywheelMotor");
        if (flywheel != null) {
            flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setVelocityPIDFCoefficients(250, 0, 0, 11.3);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        geckoLeft = hardwareMap.tryGet(CRServo.class, "geckoLeft");
        geckoRight = hardwareMap.tryGet(CRServo.class, "geckoRight");
        if (geckoRight != null) geckoRight.setDirection(CRServo.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Alliance", IS_RED ? "RED" : "BLUE");
        telemetry.addData("Intake", intake != null ? "found" : "NOT FOUND (IntakeMotor)");
        telemetry.addData("Flywheel", flywheel != null ? "found" : "NOT FOUND (FlywheelMotor)");
        telemetry.addData("Gecko L", geckoLeft != null ? "found" : "not connected (geckoLeft)");
        telemetry.addData("Gecko R", geckoRight != null ? "found" : "not connected (geckoRight)");
    }

    @Override
    public void loop() {
        drive();

        double intakePower = 0;
        if (gamepad2.b) {
            intakePower = INTAKE_POWER;
        } else if (gamepad2.x) {
            intakePower = -INTAKE_POWER;
        }

        // Intake and gecko wheels run together
        if (intake != null) intake.setPower(intakePower);
        if (geckoLeft != null) geckoLeft.setPower(intakePower * GECKO_POWER);
        if (geckoRight != null) geckoRight.setPower(intakePower * GECKO_POWER);

        double flywheelCmd = Math.max(0, -gamepad2.left_stick_y);
        if (flywheelCmd < 0.05) flywheelCmd = 0;   // deadzone for stick drift

        if (flywheel != null) {
            if (flywheelCmd == 0) {
                flywheel.setPower(0);                                   // let it coast down
            } else {
                flywheel.setVelocity(flywheelCmd * FLYWHEEL_VELOCITY);  // full stick = 1000
            }
        }

        // A toggles Limelight auto-align (only flips on the press, not every loop)
        if (gamepad2.a && !lastA) {
            autoAlign = !autoAlign;
        }
        lastA = gamepad2.a;

        double turretPower = 0;
        if (autoAlign) {
            if (limelightSensor.seeValidTag()) {
                limelightSensor.PIDAiming(turret);
            } else {
                turret.stop();   // no tag in view, so don't keep spinning
            }
        } else {
            // Reset PID state when leaving auto-align
            limelightSensor.resetPID();

            // Manual turret control: gamepad 2 right stick X, with deadzone
            double stick = gamepad2.right_stick_x;
            turretPower = Math.abs(stick) > 0.05 ? stick * TURRET_POWER : 0;
            turret.setPower(turretPower);
        }

        telemetry.addData("Slow mode", gamepad1.right_bumper ? "ON" : "off");
        telemetry.addData("Intake", intake == null ? "not connected" : String.format("%.2f", intakePower));
        telemetry.addData("Gecko", "%.2f", intakePower * GECKO_POWER);
        telemetry.addData("Flywheel", flywheel == null ? "not connected"
                : String.format("target %.0f, actual %.0f ticks/s", flywheelCmd * FLYWHEEL_VELOCITY, flywheel.getVelocity()));
        telemetry.addData("Turret Mode", autoAlign ? "Limelight Auto-Align (A to turn off)" : "Manual (right stick X)");
        telemetry.addData("Turret", "%.2f (pos %d)", turretPower, turret.getCurrentPosition());
    }

    @Override
    public void stop() {
        MecanumTeleopDrive.setPowers(0, 0, 0, frontLeft, frontRight, backLeft, backRight);
        if (intake != null) intake.setPower(0);
        if (flywheel != null) flywheel.setPower(0);
        if (geckoLeft != null) geckoLeft.setPower(0);
        if (geckoRight != null) geckoRight.setPower(0);
        turret.setPower(0);
        limelightSensor.stop();   // frees the Limelight video port for the next OpMode
    }

    /** Robot-centric mecanum drive, the same as LimelightTelop. */
    private void drive() {
        MecanumTeleopDrive.drive(gamepad1, gamepad1.right_bumper ? SLOW_MODE_SCALE : 1.0,
                frontLeft, frontRight, backLeft, backRight);
    }
}