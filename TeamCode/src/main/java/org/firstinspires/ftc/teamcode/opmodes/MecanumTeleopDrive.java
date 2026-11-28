package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * The mecanum driving from LimelightTelop, the TeleOp that was checked on the robot (Nov 21):
 * its motor directions, stick layout, deadzone, minimum turn power and wheel math. The other
 * mecanum TeleOps drive through this so they all behave exactly like it.
 *
 * Gamepad 1: right stick drives forward/back and strafes, left stick left/right turns.
 */
public final class MecanumTeleopDrive {
    private MecanumTeleopDrive() {}

    /** Stick values smaller than this count as zero, so stick drift can't move or brake the robot. */
    public static final double STICK_DEADZONE = 0.05;
    /** Least power that actually spins the robot; mecanum wheels scrub when turning, so less just stalls. */
    public static final double MIN_TURN_POWER = 0.2;

    /** The drive motor directions LimelightTelop uses. */
    public static void setDirections(DcMotorEx frontLeft, DcMotorEx frontRight, DcMotorEx backLeft, DcMotorEx backRight) {
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    /** Drives from gamepad 1's sticks; scale below 1 is slow mode. */
    public static void drive(Gamepad gamepad, double scale,
                             DcMotorEx frontLeft, DcMotorEx frontRight, DcMotorEx backLeft, DcMotorEx backRight) {
        double forward = deadzone(-gamepad.right_stick_y);
        double strafe = deadzone(gamepad.right_stick_x);
        double turn = turnPower(gamepad.left_stick_x);
        setPowers(forward * scale, strafe * scale, turn * scale, frontLeft, frontRight, backLeft, backRight);
    }

    /**
     * Forward, strafe right and turn right (each -1..1) to wheel powers, scaled so no wheel
     * exceeds full power. Needs the motor directions from {@link #setDirections}.
     */
    public static void setPowers(double forward, double strafe, double turn,
                                 DcMotorEx frontLeft, DcMotorEx frontRight, DcMotorEx backLeft, DcMotorEx backRight) {
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
        frontLeft.setPower((-forward + strafe + turn) / denominator);
        backLeft.setPower((-forward - strafe + turn) / denominator);
        frontRight.setPower((forward + strafe + turn) / denominator);
        backRight.setPower((forward - strafe + turn) / denominator);
    }

    public static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    /** Turn input that starts at MIN_TURN_POWER just past the deadzone instead of stalling and jumping. */
    public static double turnPower(double stick) {
        if (Math.abs(stick) < STICK_DEADZONE) {
            return 0;
        }
        double past = (Math.abs(stick) - STICK_DEADZONE) / (1 - STICK_DEADZONE);
        return Math.signum(stick) * (MIN_TURN_POWER + (1 - MIN_TURN_POWER) * past);
    }
}
