package org.firstinspires.ftc.teamcode.mechanism;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Turret {
    public DcMotor turretMotor;

    // Wire-safe encoder limits (measure these on the robot, then stay a little inside them)
    private static final int MIN_POS = -400;
    private static final int MAX_POS = 400;

    // Where the turret is currently told to go (always kept inside the limits)
    private int targetPos = 0;

    public Turret(HardwareMap hardwareMap) {
        turretMotor = hardwareMap.get(DcMotor.class, "turret");
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        resetEncoder();
    }

    public void resetEncoder() {
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        targetPos = 0;
    }

    /** Go to an encoder position and hold it. Clamped to the wire-safe range. */
    public void setTarget(int pos, double power) {
        targetPos = Math.max(MIN_POS, Math.min(MAX_POS, pos));
        turretMotor.setTargetPosition(targetPos);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(Math.abs(power));
    }

    /** Move the target by a number of ticks (use this with a joystick). */
    public void moveBy(int deltaTicks, double power) {
        setTarget(targetPos + deltaTicks, power);
    }
    /** Call every init_loop(). Drives toward the target and stops there. */
    public void holdPosition(int target, double maxPower) {
        int error = target - turretMotor.getCurrentPosition();
        if (Math.abs(error) <= 10) {
            turretMotor.setPower(0);
            return;
        }
        double power = Math.max(-maxPower, Math.min(maxPower, error * 0.004));
        turretMotor.setPower(power);
    }

    /** Raw power control (used by Limelight auto-aim). Still blocked at the limits. */
    public void setPower(double turretPower) {
        if (turretMotor.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        int pos = turretMotor.getCurrentPosition();
        if ((pos <= MIN_POS && turretPower < 0) || (pos >= MAX_POS && turretPower > 0)) {
            turretPower = 0;
        }
        turretMotor.setPower(turretPower);

        // Keep the target in sync so switching back to position control starts from here
        targetPos = pos;
    }

    public void stop() {
        setPower(0);
    }

    public int getTarget() {
        return targetPos;
    }

    public int getCurrentPosition() {
        return turretMotor.getCurrentPosition();
    }
}