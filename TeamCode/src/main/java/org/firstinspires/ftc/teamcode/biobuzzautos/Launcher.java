package org.firstinspires.ftc.teamcode.biobuzzautos;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Launcher {
    /**
     * Null when no launcher motor is in the robot config (the flywheel isn't on the robot yet);
     * every action then does nothing, so the auto still runs.
     */
    private final DcMotorEx launcher;
    private final ElapsedTime timer;

    public Launcher(HardwareMap hardwareMap) {
        // the mecanum robot's config name first, then the starter bot's
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, "FlywheelMotor");
        if (motor == null) {
            motor = hardwareMap.tryGet(DcMotorEx.class, "launcher");
        }
        launcher = motor;
        if (launcher != null) {
            launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        timer = new ElapsedTime();
    }

    /** True if a launcher motor was found in the config. */
    public boolean isConnected() {
        return launcher != null;
    }

    public class LauncherForward implements Action {
        // move the motor in the direction that launches the ball
        private boolean initialized = false;

        // actions are formatted via telemetry packets as below
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (launcher == null) {
                return false;
            }
            // powers on motor, if it is not on
            if (!initialized) {
                launcher.setPower(-0.6);
                initialized = true;
                timer.reset();
            }
            double timerValueShooter = timer.milliseconds();
            packet.put("Shooter timer", timerValueShooter);
            if (timerValueShooter < 2000) {
                return true;
            } else {
                launcher.setPower(0);
                return false;
            }
        }
    }

    public Action launcherForward() {
        return new LauncherForward();
    }

    public class LauncherBackwards implements Action {
        private boolean initialized = false;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (launcher == null) {
                return false;
            }
            if (!initialized) {
                launcher.setPower(0.8);
                initialized = true;
                timer.reset();
            }
            double timerValueShooter = timer.milliseconds();
            packet.put("Shooter timer", timerValueShooter);
            if (timerValueShooter < 2000) {
                return true;
            } else {
                launcher.setPower(0);
                return false;
            }
        }
    }

    public Action launcherBackwards() {
        return new LauncherBackwards();
    }

    public void stop() {
        if (launcher != null) {
            launcher.setPower(0);
        }
    }
}
