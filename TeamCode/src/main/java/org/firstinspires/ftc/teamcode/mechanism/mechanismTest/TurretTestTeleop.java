package org.firstinspires.ftc.teamcode.mechanism.mechanismTest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.mechanism.Turret;

@TeleOp(name = "TurretTestBiobuzzSCUBA")
public class TurretTestTeleop extends LinearOpMode {

    private static final boolean IS_RED = true;
    private static final double TURRET_DEADZONE = 0.05;

    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware(hardwareMap);
        LimelightSensor limelightSensor = new LimelightSensor(hardwareMap, telemetry, IS_RED);
        Turret turret = new Turret(hardwareMap);

        // Mechanisms
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Flywheels (disabled for now)
        // DcMotorEx forwardFlywheel = hardwareMap.get(DcMotorEx.class, "ForwardFlywheel");
        // forwardFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // forwardFlywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        //
        // DcMotorEx backwardFlywheel = hardwareMap.get(DcMotorEx.class, "BackwardFlywheel");
        // backwardFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // backwardFlywheel.setDirection(DcMotorSimple.Direction.REVERSE);

        boolean autoAlign = false;
        boolean lastA = false;

        telemetry.addData("Status", "Initialized..press play");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Chassis drive on gamepad 1
            robot.gamepadHandler(gamepad1);

            // Intake always works, whether or not auto-align is on
            intakeMotor.setPower(gamepad2.left_stick_y);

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
    }
}