package com.qualcomm.robotcore.hardware;
import testsupport.Sim;
public class HardwareMap {
    public final java.util.List<VoltageSensor> voltageSensor = java.util.List.of(new VoltageSensor() {
        public double getVoltage() { return Sim.batteryVolts; }
    });
    public <T> T tryGet(Class<? extends T> type, String name) {
        Object device = Sim.devices.get(name);
        return type.isInstance(device) ? type.cast(device) : null;
    }
    public <T> T get(Class<? extends T> type, String name) {
        Object device = Sim.devices.get(name);
        if (device == null || !type.isInstance(device)) throw new IllegalArgumentException("Unknown hardware: " + name);
        return type.cast(device);
    }
}
