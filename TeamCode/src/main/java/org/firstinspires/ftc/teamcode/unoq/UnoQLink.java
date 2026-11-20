package org.firstinspires.ftc.teamcode.unoq;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * Background I2C link to the UNO Q for the practice op modes (protocol 2): about 50 times a second
 * it writes the robot state and reads the command block. The op mode's loop never waits on I2C:
 * it updates {@link #state} (inside {@code synchronized (link.state)}) and reads {@link #command()}.
 *
 * The UNO Q is OPTIONAL: {@link #open} gives a working link even when the config has no "unoq"
 * device (status ABSENT; nothing is sent, {@link #command()} stays null) or the UNO Q doesn't answer
 * (status NO_ANSWER; the link retries once a second instead of 50 times). Op modes must treat a null
 * or stale command as "no UNO Q" and keep running.
 */
public class UnoQLink {
    public static final long PERIOD_MS = 20;        // ~50 Hz: one 26-byte write + one 10-byte read
    public static final long RETRY_MS = 1000;       // while the UNO Q doesn't answer
    public static final int BAD_READS_TO_BACK_OFF = 25;   // ~0.5 s of invalid reads
    public static final long OK_WITHIN_MS = 500;     // a valid read this recent = link OK

    public enum Status { ABSENT, WAITING, OK, NO_ANSWER }

    /** The "unoq" device from the config, or null if there is none (or it can't be opened). */
    public static UnoQ find(HardwareMap hardwareMap) {
        try {
            return hardwareMap.tryGet(UnoQ.class, "unoq");
        } catch (RuntimeException e) {
            return null;
        }
    }

    /** A link to the configured UNO Q, or an idle one (status ABSENT) if the config has none. */
    public static UnoQLink open(HardwareMap hardwareMap) {
        return new UnoQLink(find(hardwareMap));
    }

    public final UnoQRobotState state = new UnoQRobotState();

    private final UnoQ unoq;
    private volatile UnoQCommand command;
    private volatile String error = "";
    private volatile double hz, writeMs, readMs;
    private volatile int errors, badReads;
    private volatile long lastValidNs;

    /** {@code unoq} may be null: the link then stays idle (status ABSENT). */
    public UnoQLink(UnoQ unoq) {
        this.unoq = unoq;
    }

    /** The device, or null when the config has none. */
    public UnoQ device() {
        return unoq;
    }

    public boolean isPresent() {
        return unoq != null;
    }

    public Status status() {
        if (unoq == null) return Status.ABSENT;
        long last = lastValidNs;
        if (last != 0 && System.nanoTime() - last < OK_WITHIN_MS * 1_000_000L) return Status.OK;
        return (last == 0 && badReads < BAD_READS_TO_BACK_OFF) ? Status.WAITING : Status.NO_ANSWER;
    }

    /** Start the background thread; it stops when {@code stop} returns true (e.g. isStopRequested).
     *  Does nothing when there is no UNO Q in the config. */
    public void start(BooleanSupplier stop) {
        if (unoq == null) return;
        Thread t = new Thread(() -> loop(stop), "UnoQLink");
        t.setDaemon(true);
        t.start();
    }

    /** Latest command read from the UNO Q, or null before the first read. */
    public UnoQCommand command() {
        return command;
    }

    /** One telemetry line: status, rate, write / read time, errors. */
    public String describe() {
        Status st = status();
        if (st == Status.ABSENT) return "ABSENT (no \"unoq\" in the config) - running without the UNO Q";
        return String.format(Locale.US, "%s  %.0f Hz  write %.1f ms  read %.1f ms  errors %d %s", st,
                hz, writeMs, readMs, errors, error);
    }

    /** One telemetry line for a command (or "none yet"). */
    public static String describe(UnoQCommand cmd, int maxAgeMs) {
        if (cmd == null) return "none yet";
        String target = cmd.flag(UnoQCommand.FLAG_HEADING_TARGET) ? String.format(Locale.US, "heading %.1f deg", cmd.turretTargetDeg)
                : cmd.flag(UnoQCommand.FLAG_TURRET_VALID) ? String.format(Locale.US, "turret %.1f deg", cmd.turretTargetDeg)
                : "no target";
        return String.format(Locale.US, "%s  age %d ms  %s  dist %s  fire_seq %d  camera %s",
                cmd.isFresh(maxAgeMs) ? "fresh" : (cmd.isValid() ? "STALE" : "INVALID"), cmd.ageMs, target,
                cmd.flag(UnoQCommand.FLAG_DISTANCE_VALID) ? String.format(Locale.US, "%.1f in", cmd.distanceIn) : "none",
                cmd.fireSeq, cmd.flag(UnoQCommand.FLAG_CAMERA_ON_UNOQ) ? "on UNO Q" : "not on UNO Q");
    }

    private void loop(BooleanSupplier stop) {
        long windowStart = System.nanoTime();
        int count = 0;
        while (!stop.getAsBoolean()) {
            long t0 = System.nanoTime();
            try {
                UnoQRobotState snap;
                synchronized (state) { snap = state.copy(); }
                unoq.writeRobotState(snap);
                long t1 = System.nanoTime();
                UnoQCommand cmd = unoq.readCommand();
                writeMs = (t1 - t0) / 1e6;
                readMs = cmd.readMs;
                command = cmd;
                error = "";
                if (cmd.isValid()) {
                    lastValidNs = System.nanoTime();
                    badReads = 0;
                } else {
                    badReads++;
                }
            } catch (RuntimeException e) {
                errors++;
                badReads++;
                error = e.getClass().getSimpleName();
            }
            count++;
            long now = System.nanoTime();
            if (now - windowStart >= 1_000_000_000L) {
                hz = count * 1e9 / (now - windowStart);
                count = 0;
                windowStart = now;
            }
            long period = badReads >= BAD_READS_TO_BACK_OFF ? RETRY_MS : PERIOD_MS;   // don't flood a silent bus
            long sleepMs = period - (System.nanoTime() - t0) / 1_000_000;
            if (sleepMs > 0) {
                try {
                    Thread.sleep(sleepMs);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }
    }
}
