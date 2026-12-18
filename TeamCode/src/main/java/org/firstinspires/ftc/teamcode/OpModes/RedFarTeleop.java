package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red Far TELEOP")
public class RedFarTeleop extends BiobuzzTeleOp {
    @Override
    protected Start startingSide() {
        return Start.RED_FAR;
    }
}
