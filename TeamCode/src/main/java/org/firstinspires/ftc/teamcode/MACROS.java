package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashMap;
import java.util.Map;

public class MACROS {

    private HardwareMap hwMap;
    private Follower follower;

    public boolean tLockOn = false;

    static double PScale = 0; // how far we need to scale depending on distance (distance multipilier) its also the slope in the calculations
    static double minDist = 0; // the RPM for the shortest possible distance from the hive. Its also the constant in the calculations
    public static double x = 0;
    public static double y = 0;
    public static double width = 0;



    public void initMacros(HardwareMap hardwareMap, Follower follower, double width) {
        this.hwMap = hardwareMap;
        this.follower = follower;
        this.width = width;

    }

    public enum TLockState {
        TLock_ON(1.0),
        TLock_OFF(0.0);

        public final double state;

        TLockState(double state) {
            this.state = state;
        }
    }

    public enum Color{ //X POS
        RED(50),
        BLUE(75);

        public final double hx;
        Color(int hx) { this.hx = hx;}
    }

    public enum Side{ //Y POS
        AUD(30),
        SCO(90);

        public final double hy;
        Side(int hy) { this.hy = hy;}
    }
    private TLockState tLockState = TLockState.TLock_OFF;
    public static Color color = Color.RED;
    public static Side side = Side.AUD;
    public void toggleTL() {
        tLockOn = !tLockOn;
        tLockState = tLockOn ? TLockState.TLock_ON : TLockState.TLock_OFF;
    }
    public void toggleColor(){
        MACROS.color = this.color == Color.RED ? Color.BLUE : Color.RED;
    }
    public static void toggleSide(boolean side){
        MACROS.side = side ? Side.AUD : Side.SCO;
    }


    public static class TargetLock {
        public static void updatePos(double x,double y){
            MACROS.x = x;
            MACROS.y =y;
        }
        public static double getA(){
            return color.hx - x;
        }
        public static double getB(){
            return side.hy - y;
        }
        public static double getLockAngle() {

            toggleSide(y > width / 2);


            double theta = Math.atan2(getB(), getA());

            if (side == Side.SCO){
                theta *= -1;
            }

            return theta;
        }
        public static double getLockRpm() {
            double dist = Math.hypot(getA(), getB());
            return PScale * dist + minDist;
        }
    }
}



//RE_DO HOW THE LISTS ARE. MAYBE DO A PER SIDE THING SO IT WOUILD BE MAINLIST[COLOR[SIDE[X/Y]]]