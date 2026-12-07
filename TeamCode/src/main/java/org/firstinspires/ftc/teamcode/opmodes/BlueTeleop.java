package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue TeleOp", group = "Competition")
public class BlueTeleop extends RobotTeleop {
    @Override
    protected boolean isRed() {
        return false;
    }
}
