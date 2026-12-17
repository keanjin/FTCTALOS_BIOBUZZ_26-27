package com.qualcomm.robotcore.hardware;
public class Gamepad {
    public float left_stick_x, left_stick_y, right_stick_x, right_trigger;
    public boolean a;
    public boolean right_bumper, right_trigger_pressed;
    private boolean pendingRightBumper;
    public void setRightBumper(boolean pressed){if(pressed&&!right_bumper)pendingRightBumper=true;right_bumper=pressed;}
    public boolean rightBumperWasPressed(){boolean result=pendingRightBumper;pendingRightBumper=false;return result;}
    public boolean left_bumper;
    private boolean pendingLeftBumper;
    public void setLeftBumper(boolean pressed){if(pressed&&!left_bumper)pendingLeftBumper=true;left_bumper=pressed;}
    public boolean leftBumperWasPressed(){boolean result=pendingLeftBumper;pendingLeftBumper=false;return result;}
    public boolean b;
    private boolean pendingB;
    public void setB(boolean pressed){if(pressed&&!b)pendingB=true;b=pressed;}
    public boolean bWasPressed(){boolean result=pendingB;pendingB=false;return result;}
    private boolean pendingA;
    public void setA(boolean pressed) {
        if (pressed && !a) pendingA=true;
        a=pressed;
    }
    public boolean aWasPressed() {
        boolean pressed=pendingA;
        pendingA=false;
        return pressed;
    }
}
