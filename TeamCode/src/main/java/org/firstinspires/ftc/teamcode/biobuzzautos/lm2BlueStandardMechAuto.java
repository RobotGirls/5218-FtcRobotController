package org.firstinspires.ftc.teamcode.biobuzzautos;


import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.purepursuit.MechanismBindings;
import org.firstinspires.ftc.teamcode.purepursuit.Route;
import org.firstinspires.ftc.teamcode.purepursuit.paths.BioBuzzRoutes;
import org.firstinspires.ftc.teamcode.purepursuitautos.PurePursuitAutoBase;

/**
 * Runs BioBuzzRoutes.LM2_BLUE_STANDARD_MECH with pure pursuit. At each "shoot" marker it spins up
 * the FlywheelMotor and feeds with the IntakeMotor; at each "intake" marker it runs the intake
 * while driving to pick up.
 *
 * The flywheel is optional: if "FlywheelMotor" isn't in the robot config, shoot steps skip the
 * spin-up and just feed, so the auto still runs before the flywheel is on the robot.
 */
@Config
@Autonomous(name = "LM2: Blue Standard Mech Auto", group = "Biobuzz Autos")
public class lm2BlueStandardMechAuto extends PurePursuitAutoBase {
    // same numbers as integrateMechAuto / the TeleOp
    public static double FlywheelMotor_VELOCITY = 1250;
    public static double FlywheelMotor_READY_VELOCITY = 1200;
    /** Feed anyway if the FlywheelMotor hasn't reached speed by now, instead of waiting forever. */
    public static double MAX_SPIN_UP_SECONDS = 3;
    public static double FEED_SECONDS = 2;
    /** Intake power while feeding the flywheel (kept from the original code). */
    public static double FEED_POWER = 1.0;
    /** Intake power and time while picking up at an "intake" marker; spins like B in the TeleOp. */
    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_SECONDS = 3;

    private DcMotorEx FlywheelMotor;
    private DcMotor IntakeMotor;

    @Override
    protected Route route() {
        return BioBuzzRoutes.LM2_BLUE_STANDARD_MECH;
    }

    @Override
    protected void initMechanisms() {
        // tryGet: a motor that isn't in the config is just skipped instead of crashing init
        FlywheelMotor = hardwareMap.tryGet(DcMotorEx.class, "FlywheelMotor");
        IntakeMotor = hardwareMap.tryGet(DcMotor.class, "IntakeMotor");

        if (FlywheelMotor != null) {
            FlywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            FlywheelMotor.setVelocityPIDFCoefficients(40, 0, 0, 12.5);
        } else {
            telemetry.log().add("FlywheelMotor not in the config: shoot steps just feed");
        }
        if (IntakeMotor != null) {
            IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } else {
            telemetry.log().add("IntakeMotor not in the config: intake steps just wait");
        }
    }

    @Override
    protected MechanismBindings<Action> mechanisms() {
        return new MechanismBindings<Action>()
                .register(BioBuzzRoutes.SHOOT, ShootAction::new)
                .register(BioBuzzRoutes.INTAKE, IntakeAction::new);
    }

    @Override
    protected void stopMechanisms() {
        if (FlywheelMotor != null) {
            FlywheelMotor.setVelocity(0);
        }
        if (IntakeMotor != null) {
            IntakeMotor.setPower(0);
        }
    }

    /** Spin up the flywheel (if there is one), then run the intake to feed it. */
    private class ShootAction implements Action {
        private long spinUpStart = -1;
        private long feedStart = -1;

        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            long now = System.nanoTime();
            if (spinUpStart < 0) {
                spinUpStart = now;
                if (FlywheelMotor != null) {
                    FlywheelMotor.setVelocity(FlywheelMotor_VELOCITY);
                }
            }

            if (feedStart < 0) {
                if (FlywheelMotor != null) {
                    p.put("flywheel velocity", FlywheelMotor.getVelocity());
                    boolean ready = FlywheelMotor.getVelocity() >= FlywheelMotor_READY_VELOCITY;
                    if (!ready && (now - spinUpStart) / 1e9 < MAX_SPIN_UP_SECONDS) {
                        return true;
                    }
                }
                feedStart = now;
                if (IntakeMotor != null) {
                    IntakeMotor.setPower(FEED_POWER);
                }
            }

            if ((now - feedStart) / 1e9 < FEED_SECONDS) {
                return true;
            }
            stopMechanisms();
            return false;
        }
    }

    /** Runs the intake for INTAKE_SECONDS while the robot drives to pick up. */
    private class IntakeAction implements Action {
        private long start = -1;

        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            if (IntakeMotor == null) {
                return false;
            }
            long now = System.nanoTime();
            if (start < 0) {
                start = now;
                // the motor isn't reversed here, so B's intake direction is negative power
                IntakeMotor.setPower(-INTAKE_POWER);
            }
            if ((now - start) / 1e9 < INTAKE_SECONDS) {
                return true;
            }
            IntakeMotor.setPower(0);
            return false;
        }
    }
}
