package org.firstinspires.ftc.teamcode.biobuzzautos;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Intake {
    /** Null when neither motor name is in the robot config; every action then does nothing. */
    private final DcMotorEx intakeMotor;
    private final ElapsedTime timer1;

    public Intake(HardwareMap hardwareMap) {
        // the mecanum robot's config name first, then the starter bot's
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, "IntakeMotor");
        if (motor == null) {
            motor = hardwareMap.tryGet(DcMotorEx.class, "intake");
        }
        intakeMotor = motor;
        if (intakeMotor != null) {
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }
        timer1 = new ElapsedTime();
    }

    /** True if an intake motor was found in the config. */
    public boolean isConnected() {
        return intakeMotor != null;
    }

    public class IntakeIn implements Action {
        // move the motor in the direction that moves the ball into the robot;
        private boolean initialized = false;

        // actions are formatted via telemetry packets as below
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (intakeMotor == null) {
                return false;
            }
            // powers on motor, if it is not on
            if (!initialized) {
                intakeMotor.setPower(-0.8);
                initialized = true;
                timer1.reset();
            }
            double timerValue = timer1.milliseconds();
            packet.put("Intake Timer", timerValue);
            if (timerValue < 2000) {
                return true;
            } else {
                intakeMotor.setPower(0);
                return false;
            }
        }
    }

    public Action intakeIn() {
        return new IntakeIn();
    }


    public class IntakeOut implements Action {
        private boolean initialized = false;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (intakeMotor == null) {
                return false;
            }
            // powers on motor, if it is not on
            if (!initialized) {
                intakeMotor.setPower(0.8);
                initialized = true;
                timer1.reset();
            }
            double timerValue = timer1.milliseconds();
            packet.put("Intake Timer", timerValue);
            if (timerValue < 2000) {
                return true;
            } else {
                intakeMotor.setPower(0);
                return false;
            }
        }
    }

    public Action intakeOut() {
        return new IntakeOut();
    }

    public void stop() {
        if (intakeMotor != null) {
            intakeMotor.setPower(0);
        }
    }
}
