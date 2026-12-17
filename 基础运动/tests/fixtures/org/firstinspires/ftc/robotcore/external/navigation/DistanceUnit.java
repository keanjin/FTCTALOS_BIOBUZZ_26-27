package org.firstinspires.ftc.robotcore.external.navigation;
public enum DistanceUnit { MM(1), CM(10), METER(1000), INCH(25.4);
    public final double mm;
    DistanceUnit(double mm) { this.mm = mm; }
    public double fromMm(double value) { return value / mm; }
}
