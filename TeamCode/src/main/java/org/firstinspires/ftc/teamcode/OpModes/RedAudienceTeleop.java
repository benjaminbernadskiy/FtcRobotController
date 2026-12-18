package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red Audience TELEOP")
public class RedAudienceTeleop extends BiobuzzTeleOp {
    @Override
    protected Start startingSide() {
        return Start.RED_AUDIENCE;
    }
}
