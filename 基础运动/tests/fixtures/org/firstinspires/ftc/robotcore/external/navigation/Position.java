package org.firstinspires.ftc.robotcore.external.navigation;
public class Position {
    public DistanceUnit unit;
    public double x,y,z;
    public long acquisitionTime;
    public Position() { this(DistanceUnit.METER,0,0,0,0); }
    public Position(DistanceUnit unit,double x,double y,double z,long time) {
        this.unit=unit; this.x=x; this.y=y; this.z=z; acquisitionTime=time;
    }
    public Position toUnit(DistanceUnit wanted) {
        return new Position(wanted,wanted.fromMm(x*unit.mm),wanted.fromMm(y*unit.mm),wanted.fromMm(z*unit.mm),acquisitionTime);
    }
}
