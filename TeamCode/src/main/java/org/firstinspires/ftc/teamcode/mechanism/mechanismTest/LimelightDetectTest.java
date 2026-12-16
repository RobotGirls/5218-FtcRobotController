package org.firstinspires.ftc.teamcode.mechanism.mechanismTest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Limelight-only test. Needs just "limelight" in the robot config
 * (no drive motors, intake, geckos or turret).
 */
@TeleOp(name = "LimelightDetectTest", group = "Test")
public class LimelightDetectTest extends LinearOpMode {
    private static final boolean IS_RED = true;

    @Override
    public void runOpMode() {
        LimelightSensor limelightSensor = new LimelightSensor(hardwareMap, telemetry, IS_RED);

        telemetry.addData("Alliance", IS_RED ? "RED" : "BLUE");
        telemetry.addData("Status", "Initialized..press play");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean seesTag = limelightSensor.seeValidTag();

            telemetry.addData("Alliance", IS_RED ? "RED" : "BLUE");
            telemetry.addData("Sees alliance tag", seesTag);

            // Only ask about the shooting zone when a tag has been seen
            if (seesTag) {
                telemetry.addData("In shooting zone", limelightSensor.isValidShooting());
            }

            telemetry.update();
        }

        limelightSensor.stop();
    }
}