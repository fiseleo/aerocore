package dev.mcmod.aerocore.neoforge.client;

import dev.mcmod.aerocore.api.mesh.MeshBuilder;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.Vehicle;
import dev.mcmod.aerocore.neoforge.vehicle.PartVehicle;

/**
 * 0.46: a worn or wrecked look of a vehicle's parts, registered by a vehicle mod (one for all vehicles drawn by
 * {@link PartVehicleRenderer}). Each frame the renderer asks {@link #look} for every part; 0 draws the part as built
 * (its bake shared by every vehicle of the design, as before), any other number draws it as {@link #apply} changes it:
 * baked on the background thread once per vehicle, part and look, so the number should change in a few steps (by how
 * worn the part is, say), not every frame. The seed is the vehicle's and the part's, so two wrecks of one design are
 * dented differently and one wreck always the same.
 */
public interface PartWeathering {
    /** The look of a part on this vehicle: 0 as built. Called every frame for every part: keep it cheap. */
    int look(PartVehicle vehicle, Vehicle.Installed installed);

    /**
     * The part's mesh in a look (a background thread: no world, no GL): the mesh as its renderer built it, changed or
     * replaced (finishes, colours, dents, quads left out). Keep the pieces' numbers, the lamps and the tags.
     */
    MeshBuilder<?> apply(MeshBuilder<?> built, Part part, int look, long seed);

    /** Registers the weathering (a later one replaces it; null removes it). */
    static void register(PartWeathering weathering) { PartVehicleRenderer.weathering = weathering; }
}
