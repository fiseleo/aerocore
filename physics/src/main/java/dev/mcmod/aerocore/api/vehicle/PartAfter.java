package dev.mcmod.aerocore.api.vehicle;

import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.RigidBodyProperties;
import dev.mcmod.aerocore.api.RigidBodyState;
import dev.mcmod.aerocore.api.Vec3d;

import java.util.LinkedHashMap;

/**
 * One part's view of a finished step (Part.after, 0.24): the vehicle's end state (after contact and drift), the end
 * speeds of its rotors, what its drivetrain rows and rolling forces carried, what it kept from loads() (carried), and
 * its internal states and shown values to update for the next step. World quantities as in PartStep.
 */
public final class PartAfter {
    private final VehicleDynamics.Prepared prepared;
    private final Vehicle.Installed installed;
    private final VehicleState st;
    private final RigidBodyState state;
    private final RigidBodyProperties properties;
    private final Vec3d omega;
    /** 0.43: the pose at the step's end (the joints' new values) and whether this part rides on a joint that moved. */
    private final VehiclePose pose;
    private final boolean riding;

    PartAfter(VehicleDynamics.Prepared prepared, Vehicle.Installed installed, VehicleState st, RigidBodyState state) {
        this.prepared = prepared; this.installed = installed; this.st = st; this.state = state;
        this.pose = st.pose();
        this.properties = pose.properties();
        this.omega = state.angularVelocity(properties);
        boolean moving = false;
        for (int j : prepared.vehicle().chain(installed.index())) { moving |= st.jointRates[j] != 0; }
        this.riding = moving;
    }

    public String id() { return installed.id(); }
    /** The vehicle's state at the step's end. */
    public RigidBodyState state() { return state; }
    /** The vehicle's state at the step's start (as loads() saw it). */
    public RigidBodyState startState() { return prepared.start(); }
    public RigidBodyProperties properties() { return properties; }
    public Vec3d angularVelocity() { return omega; }
    public double dt() { return prepared.dt(); }
    /** The time at the step's start, s. */
    public double time() { return prepared.drive().time(); }

    /** A part-frame point in the vehicle frame. */
    public Vec3d vehiclePoint(Vec3d partPoint) { return pose.position(installed.index()).add(pose.rotation(installed.index()).rotate(partPoint)); }
    /** World offset from the end COM of a part-frame point. */
    public Vec3d offset(Vec3d partPoint) { return state.worldOffset(properties, vehiclePoint(partPoint)); }
    /** World position of a part-frame point at the end. */
    public Vec3d point(Vec3d partPoint) { return state.position().add(offset(partPoint)); }
    /** World direction of a part-frame direction at the end. */
    public Vec3d axis(Vec3d partDirection) { return orientation().rotate(partDirection); }
    /** A world direction in the part frame at the end. */
    public Vec3d partDirection(Vec3d worldDirection) { return orientation().inverse().rotate(worldDirection); }
    /** World velocity of a part-frame point at the end. */
    public Vec3d velocity(Vec3d partPoint) {
        Vec3d v = state.velocity().add(omega.cross(offset(partPoint)));
        return riding ? v.add(state.orientation().rotate(pose.relativeVelocity(installed.index(), vehiclePoint(partPoint), st.jointRates))) : v;
    }
    private Orientation orientation() { return state.orientation().multiply(pose.rotation(installed.index())); }

    private Vehicle.Rotor rotor(int k) {
        if (k < 0 || k >= installed.part().rotors().size()) { throw new IndexOutOfBoundsException("Rotor " + k + " of part " + installed.id()); }
        return prepared.vehicle().rotors().get(installed.firstRotor() + k);
    }
    /** Speed of this part's k-th rotor at the step's end (relative to the vehicle), rad/s. */
    public double rotorSpeed(int k) { Vehicle.Rotor r = rotor(k); return r.ratio() * prepared.trainSpeeds()[r.train()]; }
    /** Speed of this part's k-th rotor at the step's start, rad/s. */
    public double startRotorSpeed(int k) { rotor(k); return prepared.drive().startRotorSpeeds()[installed.firstRotor() + k]; }

    /** Number of rows this part made in loads(). */
    public int rows() { return prepared.drive().rows()[installed.index()]; }
    /** The torque the part's row (handle from PartStep) carried, N m (on a rotor whose coefficient is 1). */
    public double rowTorque(int row) {
        if (row < 0 || row >= rows()) { throw new IndexOutOfBoundsException("Row " + row + " of part " + installed.id()); }
        return prepared.drive().rowTorques()[prepared.drive().firstRow()[installed.index()] + row];
    }
    /** Number of rolling forces this part made in loads(). */
    public int rollingForces() { return prepared.drive().rolling()[installed.index()]; }
    /** The force (N) the part's rolling force (handle from PartStep) ended at. */
    public double rollingForce(int handle) {
        if (handle < 0 || handle >= rollingForces()) { throw new IndexOutOfBoundsException("Rolling force " + handle + " of part " + installed.id()); }
        return prepared.drive().rollingForces()[prepared.drive().firstRolling()[installed.index()] + handle];
    }
    /** What this part kept in loads() (PartStep.carry), or null. */
    public Object carried() { return prepared.drive().carried()[installed.index()]; }

    /** This part's i-th internal state as loads() left it. */
    public double internal(int i) {
        if (i < 0 || i >= installed.part().internalStates()) { throw new IndexOutOfBoundsException("Internal state " + i); }
        return st.internals[installed.firstInternal() + i];
    }
    /** Sets this part's i-th internal state for the next step. */
    public void setInternal(int i, double value) {
        if (i < 0 || i >= installed.part().internalStates()) { throw new IndexOutOfBoundsException("Internal state " + i); }
        if (!Double.isFinite(value)) { throw new IllegalArgumentException("Internal state must be finite"); }
        st.internals[installed.firstInternal() + i] = value;
    }
    /** 0.42: how much of this part's i-th condition (Part.conditions) is used up now: 0 new .. 1 failed (0 for an index it does not have). */
    public double used(int i) {
        if (i < 0 || i >= installed.part().conditions().size()) { return 0; }
        return st.used[prepared.vehicle().firstCondition(installed.index()) + i];
    }
    /**
     * 0.42: wears this part's i-th condition by amount (a share of its life, not negative) for what the step carried: a
     * clutch's slip work, a brake's, a tyre's. It stops at 1; nothing for an index the installed part does not have.
     */
    public void wear(int i, double amount) {
        if (!(amount >= 0) || !Double.isFinite(amount)) { throw new IllegalArgumentException("Wear must be finite and not negative"); }
        if (i < 0 || i >= installed.part().conditions().size() || amount == 0) { return; }
        int at = prepared.vehicle().firstCondition(installed.index()) + i;
        st.used[at] = Math.min(1, st.used[at] + amount);
    }
    /** This part's i-th shown value. */
    public double shown(int i) {
        if (i < 0 || i >= installed.part().shownValues()) { throw new IndexOutOfBoundsException("Shown value " + i); }
        return st.shown[installed.firstShown() + i];
    }
    /** Sets this part's i-th shown value for clients. */
    public void show(int i, double value) {
        if (i < 0 || i >= installed.part().shownValues()) { throw new IndexOutOfBoundsException("Shown value " + i); }
        if (!Double.isFinite(value)) { throw new IllegalArgumentException("Shown value must be finite"); }
        st.shown[installed.firstShown() + i] = value;
    }
    /** A number shown to players or used by benches, added to this step's diagnostics. */
    public void diagnostic(String key, double value) {
        prepared.diagnostics().computeIfAbsent(installed.id(), k -> new LinkedHashMap<>()).put(key, value);
    }

    // ----- same-step solved DC electric bus & battery energy (0.44) -----

    /** Exact solved bus voltage (V) for this step (0 when unseen). */
    public double electricVoltage(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? 0 : e[0]; }
    /** Exact share (0..1) of load demand satisfied this step (1 when unseen). */
    public double electricDemandShare(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? 1 : e[1]; }
    /** Exact share (0..1) of dispatchable supply (generator/fuel cell) used this step. */
    public double electricGenLoad(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? 0 : e[2]; }
    /** Exact share (0..1) of regenerative braking power accepted this step. */
    public double electricRegenShare(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? 0 : e[3]; }
    /** Exact battery dispatch (-1 full charge .. +1 full discharge) for this step. */
    public double electricBatteryDispatch(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? 0 : e[4]; }
    /** Exact share (0..1) of brake resistor / dump sink used this step. */
    public double electricSinkLoad(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? 0 : e[5]; }
    /** Total demand (W) posted on {@code bus} this step. */
    public double electricDemandW(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? 0 : e[7]; }
    /** Weighted average battery state of charge (0..1) on {@code bus} at step start (-1 if none). */
    public double electricSoc(String bus) { double[] e = prepared.electricBuses().get(bus); return e == null ? -1 : e[9]; }

    /** Stored energy (J) in this part's {@code k}-th {@link Part.EnergyStore}. */
    public double batteryJ(int k) {
        if (k < 0 || k >= installed.part().energyStores().size()) { throw new IndexOutOfBoundsException("Energy store " + k); }
        return st.batteryJ[prepared.vehicle().firstBattery(installed.index()) + k];
    }
    /** Nominal capacity (J) of this part's {@code k}-th {@link Part.EnergyStore}. */
    public double batteryCapacityJ(int k) { return installed.part().energyStores().get(k).capacityJ(); }
    /** Updates stored energy (J) in this part's {@code k}-th {@link Part.EnergyStore}, clamped to [0, capacityJ]. */
    public void setBatteryJ(int k, double joules) {
        if (k < 0 || k >= installed.part().energyStores().size()) { throw new IndexOutOfBoundsException("Energy store " + k); }
        if (!Double.isFinite(joules)) { throw new IllegalArgumentException("Battery energy must be finite"); }
        st.batteryJ[prepared.vehicle().firstBattery(installed.index()) + k] = Math.clamp(joules, 0.0, batteryCapacityJ(k));
    }
}
