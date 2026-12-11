package org.firstinspires.ftc.teamcode.Comp.Hardware;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Servo;
public class PollenPusher extends BaseHardware{

    public Servo Pollenpush;

    public static double Down_Positon = 0.20;
    public static double Up_Position = 0.50;
    public Mode CurrentMode = Mode.Down;




    @Override
    public void init() {
        Pollenpush = hardwareMap.get(Servo.class, "Pollen_Push");

        cmdDown();
    }


    @Override
    public void init_loop() {

    }

    @Override
    public void start() {

    }


    @Override
    public void loop() {
        telemetry.addData("Down Position", Pollenpush.getPosition());
        telemetry.addData("Down State", CurrentMode);
    }


    @Override
    public void stop() {

    }

    public void cmdUp(){
        CurrentMode = Mode.Up;
        Pollenpush.setPosition(Up_Position);
    }

    public void cmdDown(){
        CurrentMode = Mode.Down;
        Pollenpush.setPosition(Down_Positon);
    }

    public enum Mode{
        Up,
        Down
    }
}
