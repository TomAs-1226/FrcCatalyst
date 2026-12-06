package frc.lib.catalyst.logging;

import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.util.struct.Struct;

import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Default {@link LogSink} that publishes everything to NetworkTables under a
 * configurable root table (default {@code "Catalyst"}).
 *
 * <p>Entries are cached per key so each call reuses the same
 * {@link NetworkTableEntry} rather than re-resolving the path on every loop.
 *
 * <p>Most teams never need to touch this class — it is installed automatically
 * by {@link CatalystLog}. Teams running AdvantageScope or Shuffleboard get all
 * Catalyst telemetry for free under {@code /Catalyst/...}.
 */
public final class NetworkTablesSink implements LogSink {

    private final NetworkTable root;
    private final Map<String, NetworkTableEntry> entryCache = new HashMap<>();

    // Cache for Struct publishers
    private final Map<String, StructPublisher<?>> structCache = new ConcurrentHashMap<>();
    private final Map<String, StructArrayPublisher<?>> structArrayCache = new ConcurrentHashMap<>();

    /** Build a sink that publishes under {@code "Catalyst"} on the default NT instance. */
    public NetworkTablesSink() {
        this("Catalyst");
    }

    /** Build a sink that publishes under {@code rootTableName} on the default NT instance. */
    public NetworkTablesSink(String rootTableName) {
        this.root = NetworkTableInstance.getDefault().getTable(rootTableName);
    }

    private NetworkTableEntry entry(String key) {
        // Cache lookups — getEntry() on a hot path is fine but caching avoids
        // string parsing each loop and is consistent with how AK's own NT
        // publisher behaves.
        // A plain get first: computeIfAbsent with a bound method reference allocates one on every
        // call, and this runs for every value logged in every loop.
        NetworkTableEntry cached = entryCache.get(key);
        if (cached == null) {
            cached = root.getEntry(key);
            entryCache.put(key, cached);
        }
        return cached;
    }

    @Override public void log(String key, double value)     { entry(key).setDouble(value); }
    @Override public void log(String key, boolean value)    { entry(key).setBoolean(value); }
    @Override public void log(String key, long value)       { entry(key).setInteger(value); }
    @Override public void log(String key, String value)     { entry(key).setString(value); }
    @Override public void log(String key, double[] value)   { entry(key).setDoubleArray(value); }
    @Override public void log(String key, boolean[] value)  { entry(key).setBooleanArray(value); }
    @Override public void log(String key, long[] value)     { entry(key).setIntegerArray(value); }
    @Override public void log(String key, String[] value)   { entry(key).setStringArray(value); }
    @Override 
    @SuppressWarnings("unchecked")
    public <T> void log(String key, Struct<T> struct, T value) {
        // Cache the publisher so we don't allocate new NT publishers at 50Hz
        StructPublisher<T> publisher = (StructPublisher<T>) structCache.computeIfAbsent(
            key,
            k -> root.getStructTopic(k, struct).publish()
        );
        publisher.set(value);
    }

    @Override
    @SuppressWarnings("unchecked")
    public <T> void log(String key, Struct<T> struct, T[] values) {
        StructArrayPublisher<T> publisher = (StructArrayPublisher<T>) structArrayCache.computeIfAbsent(
            key,
            k -> root.getStructArrayTopic(k, struct).publish()
        );
        publisher.set(values);
    }
}
