package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red TeleOp", group = "Competition")
public class RedTeleop extends RobotTeleop {
    @Override
    protected boolean isRed() {
        return true;
    }
}
