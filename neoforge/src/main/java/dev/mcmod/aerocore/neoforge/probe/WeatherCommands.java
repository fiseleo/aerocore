package dev.mcmod.aerocore.neoforge.probe;

import com.mojang.brigadier.arguments.BoolArgumentType;
import com.mojang.brigadier.arguments.DoubleArgumentType;
import com.mojang.brigadier.arguments.StringArgumentType;
import com.mojang.brigadier.builder.LiteralArgumentBuilder;
import dev.mcmod.aerocore.api.weather.StormCell;
import dev.mcmod.aerocore.api.weather.StormField;
import dev.mcmod.aerocore.neoforge.MinecraftUnits;
import net.minecraft.commands.CommandSourceStack;
import net.minecraft.commands.Commands;
import net.minecraft.network.chat.Component;
import net.minecraft.server.level.ServerLevel;

import java.util.Locale;

/** 0.45 M2: {@code /aerocore weather [info|spawn <kind> [radius] [intensity] [vx] [vz] [lifetimeS]|clear|natural <on|off>]}. */
public final class WeatherCommands {
    private WeatherCommands() {}

    public static LiteralArgumentBuilder<CommandSourceStack> tree() {
        return Commands.literal("weather")
                .executes(c -> info(c.getSource()))
                .then(Commands.literal("info").executes(c -> info(c.getSource())))
                .then(Commands.literal("clear").requires(s -> s.hasPermission(2)).executes(c -> {
                    int n = WorldStorms.clear(c.getSource().getLevel());
                    c.getSource().sendSuccess(() -> Component.literal("Cleared " + n + " active storm cell(s)."), true);
                    return n;
                }))
                .then(Commands.literal("natural").requires(s -> s.hasPermission(2))
                        .then(Commands.argument("enabled", BoolArgumentType.bool()).executes(c -> {
                            boolean on = BoolArgumentType.getBool(c, "enabled");
                            WorldStorms.setNatural(c.getSource().getLevel(), on);
                            c.getSource().sendSuccess(() -> Component.literal("Natural moving storms: " + (on ? "ON" : "OFF")), true);
                            return 1;
                        })))
                .then(Commands.literal("spawn").requires(s -> s.hasPermission(2))
                        .then(Commands.argument("kind", StringArgumentType.word())
                                .executes(c -> spawn(c.getSource(), StringArgumentType.getString(c, "kind"), 420, 0.9, 6.0, 0.0, 600))
                                .then(Commands.argument("radius_m", DoubleArgumentType.doubleArg(50, 2500))
                                        .executes(c -> spawn(c.getSource(), StringArgumentType.getString(c, "kind"),
                                                DoubleArgumentType.getDouble(c, "radius_m"), 0.9, 6.0, 0.0, 600))
                                        .then(Commands.argument("intensity", DoubleArgumentType.doubleArg(0.1, 1.2))
                                                .executes(c -> spawn(c.getSource(), StringArgumentType.getString(c, "kind"),
                                                        DoubleArgumentType.getDouble(c, "radius_m"),
                                                        DoubleArgumentType.getDouble(c, "intensity"), 6.0, 0.0, 600))
                                                .then(Commands.argument("vx", DoubleArgumentType.doubleArg(-30, 30))
                                                        .then(Commands.argument("vz", DoubleArgumentType.doubleArg(-30, 30))
                                                                .executes(c -> spawn(c.getSource(), StringArgumentType.getString(c, "kind"),
                                                                        DoubleArgumentType.getDouble(c, "radius_m"),
                                                                        DoubleArgumentType.getDouble(c, "intensity"),
                                                                        DoubleArgumentType.getDouble(c, "vx"),
                                                                        DoubleArgumentType.getDouble(c, "vz"), 600))
                                                                .then(Commands.argument("lifetime_s", DoubleArgumentType.doubleArg(-1, 7200))
                                                                        .executes(c -> spawn(c.getSource(), StringArgumentType.getString(c, "kind"),
                                                                                DoubleArgumentType.getDouble(c, "radius_m"),
                                                                                DoubleArgumentType.getDouble(c, "intensity"),
                                                                                DoubleArgumentType.getDouble(c, "vx"),
                                                                                DoubleArgumentType.getDouble(c, "vz"),
                                                                                DoubleArgumentType.getDouble(c, "lifetime_s"))))))))));
    }

    private static int spawn(CommandSourceStack src, String rawKind, double radius, double intensity, double vx, double vz, double life) {
        StormCell.Kind kind = switch (rawKind.toLowerCase(Locale.ROOT)) {
            case "squall" -> StormCell.Kind.SQUALL;
            case "supercell", "storm", "thunder" -> StormCell.Kind.SUPERCELL;
            case "fog", "fog_bank" -> StormCell.Kind.FOG_BANK;
            case "gale", "wind" -> StormCell.Kind.GALE;
            default -> null;
        };
        if (kind == null) {
            src.sendFailure(Component.literal("Unknown storm kind '" + rawKind + "'. Use: squall, supercell, fog, gale."));
            return 0;
        }
        var p = src.getPosition();
        StormCell cell = WorldStorms.spawn(src.getLevel(), kind, p.x, p.z, vx, vz, radius, intensity, life);
        src.sendSuccess(() -> Component.literal(String.format(Locale.ROOT,
                "Spawned %s #%d at (%.0f, %.0f) r=%.0f m intensity=%.2f drift=(%.1f, %.1f) m/s",
                cell.kind().name(), cell.id(), p.x, p.z, radius, intensity, vx, vz)), true);
        return 1;
    }

    private static int info(CommandSourceStack src) {
        ServerLevel level = src.getLevel();
        var p = src.getPosition();
        double t = level.getGameTime() * MinecraftUnits.TICK_SECONDS;
        StormField field = WorldStorms.field(level);
        StormCell.Sample s = WorldStorms.sample(level, p.x, p.y, p.z);
        src.sendSuccess(() -> Component.literal(String.format(Locale.ROOT,
                "Storm cells: %d (natural=%s) | local: %.1f dBZ (%.1f mm/h), wind+ %.1f m/s, updraft %.1f m/s, turb %.1f m/s, vis %.0f m, swell+ %.1f m, dP -%.0f Pa",
                field.cells().size(), WorldStorms.isNatural(level) ? "ON" : "OFF",
                s.reflectivityDbz(), s.rainMmH(), s.windDeltaMps().length(), s.verticalDeltaMps(),
                s.turbulenceSigmaMps(), s.visibilityM(), s.swellHsBonusM(), s.pressureDropPa())), false);
        for (StormCell c : field.cells()) {
            double cx = c.centerX(t), cz = c.centerZ(t);
            double dist = Math.hypot(cx - p.x, cz - p.z);
            src.sendSuccess(() -> Component.literal(String.format(Locale.ROOT,
                    "  #%d %s center=(%.0f, %.0f) dist=%.0f m r=%.0f m drift=%.1f m/s",
                    c.id(), c.kind().name(), cx, cz, dist, c.radiusM(), c.driftSpeedMps())), false);
        }
        return 1;
    }
}
