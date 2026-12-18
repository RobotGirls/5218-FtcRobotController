package org.firstinspires.ftc.teamcode.mechanism.mechanismTest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.mechanism.Turret;

@TeleOp(name = "LM2 Limelight Teleop Red")
public class TurretTestTeleop extends LinearOpMode {
    static final double INTAKE_POWER = 1.0;
    static final double GECKO_POWER = 0.5;
    private static final boolean IS_RED = true;
    private static final double TURRET_DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware(hardwareMap);
        LimelightSensor limelightSensor = new LimelightSensor(hardwareMap, telemetry, IS_RED);
        Turret turret = new Turret(hardwareMap);

        // Mechanisms
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "IntakeMotor");
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        CRServo geckoLeft = hardwareMap.get(CRServo.class, "geckoLeft");
        CRServo geckoRight = hardwareMap.get(CRServo.class, "geckoRight");

        // DcMotorEx forwardFlywheel = hardwareMap.get(DcMotorEx.class, "ForwardFlywheel");


        boolean autoAlign = false;
        boolean lastA = false;
        telemetry.addData("Intake", intakeMotor != null ? "found and initialized" : "NOT FOUND (IntakeMotor)");
        telemetry.addData("Gecko L", geckoLeft != null ? "found" : "not connected (geckoLeft)");
        telemetry.addData("Gecko R", geckoRight != null ? "found" : "not connected (geckoRight)");
        telemetry.addData("Status", "Initialized..press play");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Chassis drive on gamepad 1
            robot.gamepadHandler(gamepad1);

            // Intake always works, whether or not auto-align is on
            double intakePower = 0;
            if (gamepad2.b) {
                intakePower = INTAKE_POWER;
            } else if (gamepad2.x) {
                intakePower = -INTAKE_POWER;
            }
            intakeMotor.setPower(intakePower);
            // Intake and gecko wheels run together
            if (geckoLeft != null) geckoLeft.setPower(intakePower * GECKO_POWER);
            if (geckoRight != null) geckoRight.setPower(intakePower * GECKO_POWER);

            // forwardFlywheel.setPower(gamepad2.right_stick_y);
            // backwardFlywheel.setPower(gamepad2.right_stick_y);

            // Press A on gamepad 2 to toggle auto-align (only flips on the press, not every loop)
            if (gamepad2.a && !lastA) {
                autoAlign = !autoAlign;
            }
            lastA = gamepad2.a;

            if (autoAlign) {
                if (limelightSensor.seeValidTag()) {
                    limelightSensor.PIDAiming(turret);
                } else {
                    turret.stop(); // no tag in view, so don't keep spinning
                }
                telemetry.addData("Turret Mode", "Limelight Auto-Aligning (press A to turn off)");
            } else {
                // Reset PID state when leaving auto-align
                limelightSensor.resetPID();

                // Manual turret control: gamepad 2 left stick X, with deadzone to prevent drift
                double turretPower = gamepad2.left_stick_x;
                if (Math.abs(turretPower) < TURRET_DEADZONE) {
                    turret.stop();
                } else {
                    turret.setPower(turretPower);
                }

                telemetry.addData("Turret Mode", "Manual Control (Gamepad 2 Left Stick X)");
                telemetry.addData("Current Power Input", turretPower);
            }

            telemetry.addData("Turret Position", turret.getCurrentPosition());
            telemetry.update();
        }
            turret.stop();
            limelightSensor.stop();
        }
    }
