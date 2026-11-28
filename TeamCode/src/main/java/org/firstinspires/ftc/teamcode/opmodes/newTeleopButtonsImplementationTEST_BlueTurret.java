package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Blue alliance turret TeleOp for the mecanum robot. See {@link TurretTeleopBase}. */
@TeleOp(name = "newTeleopButtonsImplementationTEST BLUE Turret", group = "Competition")
public class newTeleopButtonsImplementationTEST_BlueTurret extends TurretTeleopBase {
    @Override
    protected boolean isRed() {
        return false;
    }
}
