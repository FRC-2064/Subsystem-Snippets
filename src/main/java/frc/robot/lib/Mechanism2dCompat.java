package frc.robot.lib;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;

/**
 * Compatibility bridge between AdvantageKit 27.0.0-alpha-7 and AdvantageScope 27.0.0-alpha-6 for
 * {@link LoggedMechanism2d}.
 *
 * <p>AdvantageKit 27 alpha-7 logs root positions as a 2-element array ({@code <root>/position}),
 * whereas AdvantageScope 27 alpha-6 reads scalar {@code <root>/x} and {@code <root>/y} keys and
 * rejects any other child under a root (resulting in {@code 0 segments}). Switch callers back to
 * {@code Logger.recordOutput(key, mechanism)} once AdvantageScope ships support for {@code
 * position}.
 */
public final class Mechanism2dCompat {
    private Mechanism2dCompat() {}

    public static void recordOutput(String key, LoggedMechanism2d mechanism) {
        var table = new LogTable(0);
        mechanism.logOutput(table);
        var prefix = key.endsWith("/") ? key : key + "/";
        for (var entry : table.getAll(false).entrySet()) {
            var subKey = entry.getKey();
            if (subKey.startsWith("/")) {
                subKey = subKey.substring(1);
            }
            var value = entry.getValue();
            if (subKey.endsWith("/position") && value.type == LogTable.LoggableType.DoubleArray) {
                double[] pos = value.getDoubleArray();
                if (pos.length >= 2) {
                    var rootPrefix = subKey.substring(0, subKey.length() - "position".length());
                    Logger.recordOutput(prefix + rootPrefix + "x", pos[0]);
                    Logger.recordOutput(prefix + rootPrefix + "y", pos[1]);
                    continue;
                }
            }
            switch (value.type) {
                case Double -> Logger.recordOutput(prefix + subKey, value.getDouble());
                case DoubleArray -> Logger.recordOutput(prefix + subKey, value.getDoubleArray());
                case String -> Logger.recordOutput(prefix + subKey, value.getString());
                default -> {}
            }
        }
    }
}
