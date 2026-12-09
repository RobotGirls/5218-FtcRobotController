package org.firstinspires.ftc.teamcode.mechanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Turret {
    public DcMotor turretMotor;

    // Encoder limits (replace with your measured values)
    private static final int MIN_POS = -3500;
    private static final int MAX_POS = 3500;

    public Turret(HardwareMap hardwareMap) {
        turretMotor = hardwareMap.get(DcMotor.class, "turret");

        // BRAKE keeps the turret from drifting when power is zero
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        resetEncoder();
    }

    public void resetEncoder() {
        // Reset encoder to 0, then let the motor run again
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setPower(double turretPower) {
        int pos = turretMotor.getCurrentPosition();

        // Don't push further past a limit
        if ((pos <= MIN_POS && turretPower < 0) || (pos >= MAX_POS && turretPower > 0)) {
            turretPower = 0;
        }
        turretMotor.setPower(turretPower);
    }

    public void stop() {
        turretMotor.setPower(0);
    }

    public int getCurrentPosition() {
        return turretMotor.getCurrentPosition();
    }
}