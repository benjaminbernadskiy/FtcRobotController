package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue Far TELEOP")
public class BlueFarTeleop extends BiobuzzTeleOp {
    @Override
    protected Start startingSide() {
        return Start.BLUE_FAR;
    }
}
