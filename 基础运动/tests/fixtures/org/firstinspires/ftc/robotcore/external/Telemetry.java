package org.firstinspires.ftc.robotcore.external;
import java.util.*;
import testsupport.Sim;
public class Telemetry {
    public static class Item { }
    public static class Line { }
    public final Map<String,Object> pending=new LinkedHashMap<>();
    public Item addData(String caption, Object value) { pending.put(caption, value); return new Item(); }
    public Item addData(String caption, String format, Object... values) { return addData(caption, String.format(Locale.US, format, values)); }
    public Line addLine(String line) { pending.put("line-"+pending.size(), line); return new Line(); }
    public Line addLine() { return addLine(""); }
    public void clear() { pending.clear(); }
    public void clearAll() { pending.clear(); }
    public void setMsTransmissionInterval(int value) { }
    public void setAutoClear(boolean value) { if (!value) throw new AssertionError("fixture requires SDK default autoClear"); }
    public boolean update() {
        Sim.frames.add(new Sim.Frame(Sim.clock, new LinkedHashMap<>(pending), Sim.routeFinished));
        pending.clear(); return true;
    }
}
