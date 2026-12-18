package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue Audience TELEOP")
public class BlueAudienceTeleop extends BiobuzzTeleOp {
    @Override
    protected Start startingSide() {
        return Start.BLUE_AUDIENCE;
    }
}
