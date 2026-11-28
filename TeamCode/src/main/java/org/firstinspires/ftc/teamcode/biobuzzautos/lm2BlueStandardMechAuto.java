package org.firstinspires.ftc.teamcode.biobuzzautos;


import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.mechanism.Turret;
import org.firstinspires.ftc.teamcode.purepursuit.Route;
import org.firstinspires.ftc.teamcode.purepursuit.paths.BioBuzzRoutes;

import java.util.Collections;
import java.util.Map;

/**
 * Pure pursuit version of biobuzzautos/integrateMechAuto: park in the blue zone, then spin up
 * the FlywheelMotor and feed artifacts, as one Road Runner Action at the route's "shoot" marker.
 */
@Config
@Autonomous(name = "LM2: Blue Standard Mech Auto", group = "Biobuzz Autos")
public class lm2BlueStandardMechAuto extends BioBuzzMechAuto {
    // same numbers as integrateMechAuto / the TeleOp
    public static double FlywheelMotor_VELOCITY = 1250;
    public static double FlywheelMotor_READY_VELOCITY = 1200;
    /** Feed anyway if the FlywheelMotor hasn't reached speed by now, instead of waiting forever. */
    public static double MAX_SPIN_UP_SECONDS = 3;
    public static double FEED_SECONDS = 2;

    private DcMotorEx FlywheelMotor;
    private DcMotor IntakeMotor;
   // private CRServo windmill;

    @Override
    protected Route route() {
        return BioBuzzRoutes.LM2_BLUE_STANDARD_MECH;
    }

    @Override
    protected void initMechanisms() {
        FlywheelMotor = hardwareMap.get(DcMotorEx.class, "FlywheelMotor");
        IntakeMotor = hardwareMap.get(DcMotor.class, "IntakeMotor");
      //  windmill = hardwareMap.get(CRServo.class, "windmill");

        FlywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FlywheelMotor.setVelocityPIDFCoefficients(40, 0, 0, 12.5);
        IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    protected Map<String, Action> markers() {
        return Collections.<String, Action>singletonMap(BioBuzzRoutes.SHOOT, new ShootAction());
    }

    @Override
    protected void stopMechanisms() {
        FlywheelMotor.setVelocity(0);
        IntakeMotor.setPower(0);

    }

    /** Spin up the flywheel, then run the intake and windmill to feed it. */
    private class ShootAction implements Action {
        private long spinUpStart = -1;
        private long feedStart = -1;

        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            long now = System.nanoTime();
            if (spinUpStart < 0) {
                spinUpStart = now;
                FlywheelMotor.setVelocity(FlywheelMotor_VELOCITY);
            }
            p.put("turret velocity", FlywheelMotor.getVelocity());

            if (feedStart < 0) {
                boolean ready = FlywheelMotor.getVelocity() >= FlywheelMotor_READY_VELOCITY;
                if (!ready && (now - spinUpStart) / 1e9 < MAX_SPIN_UP_SECONDS) {
                    return true;
                }
                feedStart = now;
                IntakeMotor.setPower(1.0);
              //  windmill.setPower(1.0);
            }

            if ((now - feedStart) / 1e9 < FEED_SECONDS) {
                return true;
            }
            stopMechanisms();
            return false;
        }
    }
}


