package com.qualcomm.hardware.rev;
public class RevHubOrientationOnRobot {
    public enum LogoFacingDirection { UP, DOWN, FORWARD, BACKWARD, LEFT, RIGHT }
    public enum UsbFacingDirection { UP, DOWN, FORWARD, BACKWARD, LEFT, RIGHT }
    public final LogoFacingDirection logo;
    public final UsbFacingDirection usb;
    public RevHubOrientationOnRobot(LogoFacingDirection logo, UsbFacingDirection usb) { this.logo = logo; this.usb = usb; }
}
