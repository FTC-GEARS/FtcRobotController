package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.MACROS;

@TeleOp
public class ChangeTeam extends OpMode {
    MACROS macros = new MACROS();
    @Override
    public void init(){
        telemetry.addData("Current alliance is set to: ", macros.color.name());
        telemetry.addLine("Press start to switch.");
        telemetry.update();
    }

    @Override
    public void start(){
        macros.toggleColor();
        telemetry.addData("Alliance set to", macros.color.name());
        telemetry.addLine("Stop and start program again to switch back.");
        telemetry.update();
    }



    @Override
    public void loop(){

    }
}
