package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Red alliance turret TeleOp for the mecanum robot. See {@link TurretTeleopBase}. */
@TeleOp(name = "newTeleopButtonsImplementationTEST RED Turret", group = "Competition")
public class newTeleopButtonsImplementationTEST_RedTurret extends TurretTeleopBase {
    @Override
    protected boolean isRed() {
        return true;
    }
}
