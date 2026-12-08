"""Step 2: spin the wheel, push the ring into it, print contact forces.

Usage:  python feasibility.py [rpm]        (default 3000)
"""
import sys
import numpy as np
import mujoco

RPM = float(sys.argv[1]) if len(sys.argv) > 1 else 3000.0
OMEGA = RPM * 2 * np.pi / 60.0          # rad/s

model = mujoco.MjModel.from_xml_path("scene.xml")
data = mujoco.MjData(model)

wheel_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "wheel_geom")
band_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "band_geom")
head_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "head_geom")
ring_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ring")
wheel_dof = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "wheel_hinge")]

print(f"Ring mass: {model.body_mass[ring_body]*1000:.3f} g")


def pair_force(geom_a, geom_b):
    """Sum contact forces between two geoms.

    Returns (normal N, tangential/friction N, number of contacts, deepest penetration mm).
    mj_contactForce gives a 6-vector in the *contact frame*:
    [normal, tangent1, tangent2, torsional, roll1, roll2].
    """
    fn, ft, n, depth = 0.0, 0.0, 0, 0.0
    f6 = np.zeros(6)
    for i in range(data.ncon):
        c = data.contact[i]
        if {c.geom1, c.geom2} != {geom_a, geom_b}:
            continue
        mujoco.mj_contactForce(model, data, i, f6)
        fn += f6[0]
        ft += np.hypot(f6[1], f6[2])
        n += 1
        depth = min(depth, c.dist)          # dist < 0 means overlap
    return fn, ft, n, -depth * 1000


# --- spin up the wheel and let it settle before touching it ---
data.ctrl[0] = OMEGA
data.qvel[wheel_dof] = OMEGA              # start at speed so we don't wait for spin-up
mujoco.mj_forward(model, data)
start_z = data.mocap_pos[0, 2].copy()

# Band surface touches the wheel when the ring centre is at this height:
touch_z = 0.2 + 0.05 + 0.00975

STEP_MM = 0.1                  # how far the target moves each increment
N_STEPS = 35                   # 2 mm of air gap, then 1.5 mm of commanded overlap
SETTLE = 200                   # physics steps per increment (= 20 ms)

print(f"Wheel speed target: {RPM:.0f} rpm ({OMEGA:.1f} rad/s), rim speed {OMEGA*0.05:.1f} m/s\n")
print("Forces are averaged over the last 10 ms of each increment; 'touch' = % of that time in contact.")
print(" step | cmd overlap | ring overlap | band: normal  friction touch | head: normal  friction touch | wheel rpm")
print("------+-------------+--------------+------------------------------+------------------------------+----------")

for k in range(N_STEPS + 1):
    data.mocap_pos[0, 2] = start_z - k * STEP_MM / 1000
    # Contact chatters (touch / lift off / touch), so a single snapshot is noisy.
    # Average the forces over the second half of the settle window instead.
    acc = np.zeros(6)
    for s in range(SETTLE):
        mujoco.mj_step(model, data)
        if s >= SETTLE // 2:
            bn, bt, bc, _ = pair_force(band_id, wheel_id)
            hn, ht, hc, _ = pair_force(head_id, wheel_id)
            acc += [bn, bt, bc > 0, hn, ht, hc > 0]
    acc /= SETTLE - SETTLE // 2

    if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
        print(f"!! simulation blew up at step {k}")
        sys.exit(1)

    cmd_ov = (touch_z - data.mocap_pos[0, 2]) * 1000      # >0 = target is inside the wheel
    ring_ov = (touch_z - data.xpos[ring_body, 2]) * 1000  # >0 = actual ring is inside
    bn, bt, bon, hn, ht, hon = acc
    rpm = data.qvel[wheel_dof] * 60 / (2 * np.pi)
    print(f" {k:4d} | {cmd_ov:+8.2f} mm | {ring_ov:+9.3f} mm | "
          f"{bn:9.4f} N {bt:8.4f} N {bon:4.0%} | {hn:9.4f} N {ht:8.4f} N {hon:4.0%} | {rpm:8.1f}")

# Where did the ring end up, and how much has it been dragged sideways by friction?
off = (data.xpos[ring_body] - data.mocap_pos[0]) * 1000
print(f"\nFinal ring offset from target (mm): x={off[0]:+.3f} y={off[1]:+.3f} z={off[2]:+.3f}")
