package testsupport;

/** Test-only clock for the real Pedro core, in Sim.clock's virtual seconds. */
public final class PedroClock {
    private static final long MAX_READ_LEAD_NANOS = 1_000_000;
    private static long lastSimNanos = -1;
    private static long lastReturnedNanos = -1;

    private PedroClock() { }

    private static long simNanos() {
        double seconds = Sim.clock;
        if (!Double.isFinite(seconds) || seconds < 0 || seconds >= Long.MAX_VALUE / 1e9)
            throw new AssertionError("Invalid Sim.clock: " + seconds);
        return Math.round(seconds * 1e9);
    }

    public static synchronized long nanoTime() {
        long now = simNanos();
        // A backwards Sim.reset starts a new epoch for newly constructed controllers.
        if (now < lastSimNanos) lastReturnedNanos = now - 1;
        long result = Math.max(now, Math.addExact(lastReturnedNanos, 1));
        // shortcut: allow at most 1ms of read jitter; advance Sim before exhausting it.
        if (result - now > MAX_READ_LEAD_NANOS)
            throw new AssertionError("Pedro clock read budget exhausted; advance Sim.clock");
        lastSimNanos = now;
        lastReturnedNanos = result;
        return result;
    }

    public static synchronized long currentTimeMillis() {
        return simNanos() / 1_000_000;
    }
}
