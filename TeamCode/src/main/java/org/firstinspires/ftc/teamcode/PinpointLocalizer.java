package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Objects;

@Config
public final class PinpointLocalizer implements Localizer {
    public static class Params {
        public double parYTicks = 1842.936800351993; // y position of the parallel encoder (in tick units)
        public double perpXTicks = -1466.294195178792; // x position of the perpendicular encoder (in tick units)
    }

    public static Params PARAMS = new Params();

    /**
     * Fastest believable turn (rad/s, ~860 deg/s). The mecanum robot's Pinpoint heading jumped
     * 69 deg in 40 ms when it started backing up (Nov 21); faster changes than this are ignored.
     */
    public static double MAX_TURN_RATE = 15;
    /** How many heading jumps were ignored since this localizer was made. */
    public int headingGlitches;
    private double lastHeading = Double.NaN;
    private long lastNanos;

    public final GoBildaPinpointDriver driver;
    public final GoBildaPinpointDriver.EncoderDirection initialParDirection, initialPerpDirection;

    private Pose2d txWorldPinpoint;
    private Pose2d txPinpointRobot = new Pose2d(0, 0, 0);

    public PinpointLocalizer(HardwareMap hardwareMap, double inPerTick, Pose2d initialPose) {
        this(hardwareMap, inPerTick, initialPose, GoBildaPinpointDriver.EncoderDirection.REVERSED);
    }

    /**
     * @param perpDirection the sideways pod's direction; the mecanum robot's reads backwards with
     *                      the starter bot's REVERSED (found by PP Auto Tuner, Nov 21)
     */
    public PinpointLocalizer(HardwareMap hardwareMap, double inPerTick, Pose2d initialPose,
                             GoBildaPinpointDriver.EncoderDirection perpDirection) {
        // TODO: make sure your config has a Pinpoint device with this name
        //   see https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        driver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        double mmPerTick = inPerTick * 25.4;
        driver.setEncoderResolution(1 / mmPerTick, DistanceUnit.MM);
        // perpXTicks was measured with the pod REVERSED, so its sign flips with the pod. Without
        // this the mecanum robot's position circled ~4 in (2 x 1.9 in) while it spun in place.
        double perpXTicks = perpDirection == GoBildaPinpointDriver.EncoderDirection.REVERSED
                ? PARAMS.perpXTicks : -PARAMS.perpXTicks;
        driver.setOffsets(mmPerTick * PARAMS.parYTicks, mmPerTick * perpXTicks, DistanceUnit.MM);

        // TODO: reverse encoder directions if needed
        initialParDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        initialPerpDirection = perpDirection;



        driver.setEncoderDirections(initialParDirection, initialPerpDirection);

        driver.resetPosAndIMU();

        txWorldPinpoint = initialPose;
    }

    @Override
    public void setPose(Pose2d pose) {
        txWorldPinpoint = pose.times(txPinpointRobot.inverse());
    }

    @Override
    public Pose2d getPose() {
        return txWorldPinpoint.times(txPinpointRobot);
    }

    @Override
    public PoseVelocity2d update() {
        driver.update();
        if (Objects.requireNonNull(driver.getDeviceStatus()) == GoBildaPinpointDriver.DeviceStatus.READY) {
            double heading = driver.getHeading(UnnormalizedAngleUnit.RADIANS);
            long now = System.nanoTime();
            if (!Double.isNaN(lastHeading)) {
                double dt = (now - lastNanos) / 1e9;
                double change = Math.atan2(Math.sin(heading - lastHeading), Math.cos(heading - lastHeading));
                if (Math.abs(change) > MAX_TURN_RATE * dt + 0.1) {
                    // the Pinpoint keeps a jumped heading and integrates x/y along it, so put it back
                    headingGlitches++;
                    RobotLog.ww("PinpointLocalizer", "ignored a %.0f deg heading jump in %.0f ms (glitch %d)",
                            Math.toDegrees(change), dt * 1000, headingGlitches);
                    driver.setHeading(lastHeading, AngleUnit.RADIANS);
                    heading = lastHeading;
                }
            }
            lastHeading = heading;
            lastNanos = now;
            txPinpointRobot = new Pose2d(driver.getPosX(DistanceUnit.INCH), driver.getPosY(DistanceUnit.INCH), heading);
            Vector2d worldVelocity = new Vector2d(driver.getVelX(DistanceUnit.INCH), driver.getVelY(DistanceUnit.INCH));
            Vector2d robotVelocity = Rotation2d.fromDouble(-txPinpointRobot.heading.log()).times(worldVelocity);

            return new PoseVelocity2d(robotVelocity, driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
        }
        return new PoseVelocity2d(new Vector2d(0, 0), 0);
    }
}

