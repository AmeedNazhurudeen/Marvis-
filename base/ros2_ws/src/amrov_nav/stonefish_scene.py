"""Generates stonefish/amrov_pool.scn and hull.obj from the same pool geometry as the lightweight simulator (world.py).
Stonefish uses NED (world) and forward-right-down (vehicle). Run: python3 stonefish_scene.py
Mass, size and thrust values are PLACEHOLDERS, not measurements of AMROV."""
import math
import os
from amrov_nav import world

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stonefish")
L, W, H = 0.40, 0.30, 0.05                                  # each half of the displacement body
HALF = math.pi / 2


def box_obj(path, l, w, h):
    v = [(sx * l / 2, sy * w / 2, sz * h / 2) for sz in (-1, 1) for sy in (-1, 1) for sx in (-1, 1)]
    faces = [(1, 3, 4, 2), (5, 6, 8, 7), (1, 2, 6, 5), (3, 7, 8, 4), (1, 5, 7, 3), (2, 4, 8, 6)]
    with open(path, "w") as f:
        f.write("".join(f"v {x} {y} {z}\n" for x, y, z in v) + "".join(f"f {a} {b} {c}\nf {a} {c} {d}\n" for a, b, c, d in faces))


def static_box(name, dims, xyz, yaw=0.0, look="wall"):
    return (f'<static name="{name}" type="box"><dimensions xyz="{dims[0]:.3f} {dims[1]:.3f} {dims[2]:.3f}"/><origin xyz="0 0 0" rpy="0 0 0"/>'
            f'<material name="Rock"/><look name="{look}"/><world_transform xyz="{xyz[0]:.3f} {xyz[1]:.3f} {xyz[2]:.3f}" rpy="0 0 {yaw:.5f}"/></static>\n')


def statics():
    d, out = world.FLOOR_DEPTH, ""
    x0, x1, y0, y1 = world.POOL                              # ENU (x east, y north) -> NED (north, east)
    for i, ((ax, ay), (bx, by)) in enumerate([((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]):
        n, e = (ay + by) / 2, (ax + bx) / 2
        length, yaw = math.hypot(bx - ax, by - ay), math.atan2(bx - ax, by - ay)
        # push the wall outward by half its thickness so its inner face is exactly on the pool boundary
        cn, ce = (y0 + y1) / 2, (x0 + x1) / 2
        n += 0.1 * (1 if n > cn else -1) if abs(by - ay) < 1e-6 else 0
        e += 0.1 * (1 if e > ce else -1) if abs(bx - ax) < 1e-6 else 0
        out += static_box(f"wall{i}", (length, 0.2, d), (n, e, d / 2), yaw)
    bx0, bx1, by0, by1 = world.BOX
    out += static_box("block", (by1 - by0, bx1 - bx0, d), ((by0 + by1) / 2, (bx0 + bx1) / 2, d / 2), look="block")
    px, py, r = world.PILLAR
    out += (f'<static name="pillar" type="cylinder"><dimensions radius="{r}" height="{d}"/><origin xyz="0 0 0" rpy="0 0 0"/><material name="Rock"/>'
            f'<look name="block"/><world_transform xyz="{py} {px} {d / 2}" rpy="0 0 0"/></static>\n')
    out += static_box("floor", (16.0, 16.0, 0.4), ((y0 + y1) / 2, (x0 + x1) / 2, d + 0.2), look="floor")
    return out


def thruster(i, xyz, rpy, right):
    right = True          # same handedness for all: Stonefish otherwise reverses thrust (or uses the weaker curve) on left-handed ones
    return (f'<actuator name="t{i}" type="thruster"><link name="Vehicle"/><origin xyz="{xyz}" rpy="{rpy}"/>'
            # a left-handed propeller turns a positive command into reverse thrust in Stonefish, so invert the command to keep
            # "positive = along the thruster x axis" for every motor
            f'<specs max_setpoint="100.0" inverted_setpoint="{str(not right).lower()}" normalized_setpoint="true"/>'
            f'<propeller diameter="0.08" right="{str(right).lower()}"><mesh filename="propeller.obj" scale="0.4"/><material name="Neutral"/><look name="black"/></propeller>'
            f'<rotor_dynamics type="zero_order"/><thrust_model type="linear_interpolation"><input value="-100 -50 0 50 100"/><output value="-16 -5 0 6 20"/></thrust_model></actuator>\n')


def robot():
    # ArduSub SUB_FRAME_VECTORED: thrust direction of motor i = (forward factor, lateral factor); verticals push DOWN
    motors = [(1, "0.15 0.2 0", f"0 0 {3 * math.pi / 4:.5f}", True), (2, "0.15 -0.2 0", f"0 0 {-3 * math.pi / 4:.5f}", False),
              (3, "-0.15 0.2 0", f"0 0 {math.pi / 4:.5f}", False), (4, "-0.15 -0.2 0", f"0 0 {-math.pi / 4:.5f}", True),
              (5, "0 0.2 0", f"0 {-HALF:.5f} 0", True), (6, "0 -0.2 0", f"0 {-HALF:.5f} 0", False)]
    cam = f"{HALF:.5f} 0 {HALF:.5f}"                           # optical axis forward, image up = vehicle up
    return f'''<robot name="amrov" fixed="false" self_collisions="false">
<base_link name="Vehicle" type="compound" physics="submerged">
  <external_part name="Float" type="model" physics="submerged" buoyant="true">
    <physical><mesh filename="hull.obj" scale="1.0"/><origin xyz="0 0 0" rpy="0 0 0"/></physical>
    <visual><mesh filename="frame.stl" scale="1.0"/><origin xyz="0 0 0.17" rpy="{math.pi:.5f} 0 0"/></visual>
    <material name="Float"/><look name="amrov"/><compound_transform xyz="0 0 -0.04" rpy="0 0 0"/>
  </external_part>
  <external_part name="Ballast" type="box" physics="submerged" buoyant="true">
    <dimensions xyz="{L} {W} {H}"/><origin xyz="0 0 0" rpy="0 0 0"/><material name="Ballast"/><look name="black"/><compound_transform xyz="0 0 0.04" rpy="0 0 0"/>
  </external_part>
</base_link>
{"".join(thruster(*m) for m in motors)}
<sensor name="imu" type="imu" rate="200"><link name="Vehicle"/><origin xyz="0 0 0" rpy="0 0 0"/><ros_publisher topic="/stonefish/imu"/></sensor>
<sensor name="odom" type="odometry" rate="200"><link name="Vehicle"/><origin xyz="0 0 0" rpy="0 0 0"/><ros_publisher topic="/stonefish/odom"/></sensor>
<sensor name="dvl" type="dvl" rate="10"><link name="Vehicle"/><origin xyz="0 0 0.1" rpy="0 0 0"/><specs beam_angle="30.0" beam_positive_z="true"/>
  <range velocity="5.0 5.0 5.0" altitude_min="0.1" altitude_max="50.0"/><noise velocity_percent="0.3" velocity="0.005" altitude="0.01"/><ros_publisher topic="/stonefish/dvl"/></sensor>
<sensor name="cam" type="camera" rate="5"><link name="Vehicle"/><origin xyz="0.28 0 0" rpy="{cam}"/><specs resolution_x="320" resolution_y="180" horizontal_fov="75.0"/><ros_publisher topic="/stonefish/camera"/></sensor>
<sensor name="msis" type="msis"><link name="Vehicle"/><origin xyz="0.15 0 -0.22" rpy="{cam}"/><specs step="1.8" bins="500" horizontal_beam_width="2.0" vertical_beam_width="20.0"/>
  <settings range_min="0.5" range_max="10.0" rotation_min="-180.0" rotation_max="180.0" gain="1.5"/><noise multiplicative="0.02" additive="0.02"/><display colormap="hot"/><ros_publisher topic="/stonefish/msis"/></sensor>
<ros_subscriber thrusters="/stonefish/thrusters"/>
<world_transform xyz="0 0 0.3" rpy="0 0 0"/>
</robot>
'''


def heavy_meshes():
    """Visual meshes in the vehicle frame (forward, right, down), origin at the centre of the horizontal thrusters."""
    import numpy as np
    import trimesh
    root = os.path.abspath(os.path.join(OUT, "../../../.."))                          # AMROV/
    desc = os.path.join(root, "ros2_ws/src/amrov_description/meshes/heavy")
    to_frd = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]) @ trimesh.transformations.translation_matrix([-HEAVY_X, 0, -HEAVY_Z])
    body = [trimesh.load(os.path.join(desc, "bluerov2_heavy_chassis.stl"))]
    pod = trimesh.load(os.path.join(desc, "t200_thruster.stl"))
    for xyz, rpy in HEAVY_SLOTS:
        m = pod.copy()
        m.apply_transform(trimesh.transformations.translation_matrix(xyz) @ trimesh.transformations.euler_matrix(*rpy, "sxyz"))
        body.append(m)
    out = trimesh.util.concatenate(body)
    out.apply_transform(to_frd)
    out = out.simplify_quadric_decimation(face_count=9000)                          # keep the simulator fast
    out.export(os.path.join(OUT, "heavy_body.stl"))
    ping = trimesh.load(os.path.join(root, "third_party/bluerobotics_models_honu/bluerobotics_parts/models/ping360/ping360.dae"), force="mesh")
    ping.apply_scale(0.01)                                                          # the model is in centimetres
    ping.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]))
    if len(ping.faces) > 8000:
        ping = ping.simplify_quadric_decimation(face_count=1500)
    ping.export(os.path.join(OUT, "ping360.stl"))
    dvl = trimesh.creation.cylinder(radius=0.033, height=0.025, sections=32)        # Water Linked A50: 66 mm x 25 mm
    dvl.export(os.path.join(OUT, "dvl_a50.stl"))


# BlueROV2 Heavy thruster slots (x forward, y LEFT, z up from the frame bottom), from the Honu Robotics model (Apache-2.0)
HEAVY_X, HEAVY_Z = 0.0026, 0.1283
HEAVY_SLOTS = [((0.152339, -0.091004, 0.128319), (0, 3.1416, 0.7854)), ((0.152339, 0.091004, 0.128319), (0, 3.1416, -0.7854)),
               ((-0.148701, -0.089458, 0.128319), (-3.1416, 0, -0.7854)), ((-0.148701, 0.089458, 0.128319), (-3.1416, 0, 0.7854)),
               ((0.1289, -0.217765, 0.1775), (1.5708, -1.5708, 0)), ((0.1289, 0.217765, 0.1775), (-1.5708, -1.5708, 0)),
               ((-0.1111, -0.217765, 0.1775), (1.5708, -1.5708, 0)), ((-0.1111, 0.217765, 0.1775), (-1.5708, -1.5708, 0))]


def sensor_part(name, mesh, look, xyz):
    """A mounted instrument: visible, and neutrally buoyant so it does not change the trim."""
    return (f'''  <external_part name="{name}" type="model" physics="submerged" buoyant="true">
    <physical><mesh filename="marker.obj" scale="1.0"/><origin xyz="0 0 0" rpy="0 0 0"/></physical>
    <visual><mesh filename="{mesh}" scale="1.0"/><origin xyz="0 0 0" rpy="0 0 0"/></visual>
    <material name="Neutral"/><look name="{look}"/><compound_transform xyz="{xyz}" rpy="0 0 0"/>
  </external_part>
''')


def heavy_robot():
    names = ("Neutral",)
    motors = []
    # horizontals 1-4: thrust direction = ArduSub (forward, lateral) factors; verticals 5-8 push down (throttle factor -1)
    yaw = (3 * math.pi / 4, -3 * math.pi / 4, math.pi / 4, -math.pi / 4)
    for i, (xyz, _) in enumerate(HEAVY_SLOTS):
        # thrust points are lowered a few cm so the propellers stay under water while the vehicle floats at the surface
        # (Stonefish gives no thrust in air). Vertical forces make the same lift/roll/pitch whatever their height.
        pos = f"{xyz[0] - HEAVY_X:.4f} {-xyz[1]:.4f} {0.02 if i < 4 else 0.05:.4f}"
        rpy = f"0 0 {yaw[i]:.5f}" if i < 4 else f"0 {-HALF:.5f} 0"
        motors.append(thruster(i + 1, pos, rpy, True).replace('-16 -5 0 6 20', '-27.2 -10 0 13 34.9'))
    cam = f"{HALF:.5f} 0 {HALF:.5f}"
    # displacement 13.56 kg (Heavy, Honu): foam half above, ballast half below -> self-righting, very slightly buoyant
    return f'''<robot name="amrov" fixed="false" self_collisions="false">
<base_link name="Vehicle" type="compound" physics="submerged">
  <external_part name="Float" type="model" physics="submerged" buoyant="true">
    <physical><mesh filename="hull_heavy.obj" scale="1.0"/><origin xyz="0 0 0" rpy="0 0 0"/></physical>
    <visual><mesh filename="heavy_body.stl" scale="1.0"/><origin xyz="0 0 0.045" rpy="0 0 0"/></visual>
    <material name="Float"/><look name="hull"/><compound_transform xyz="0 0 -0.045" rpy="0 0 0"/>
  </external_part>
  <external_part name="Ballast" type="model" physics="submerged" buoyant="true">
    <physical><mesh filename="hull_heavy.obj" scale="1.0"/><origin xyz="0 0 0" rpy="0 0 0"/></physical>
    <visual><mesh filename="marker.obj" scale="1.0"/><origin xyz="0 0 0" rpy="0 0 0"/></visual>
    <material name="Ballast"/><look name="black"/><compound_transform xyz="0 0 0.045" rpy="0 0 0"/>
  </external_part>
{sensor_part("Ping360", "ping360.stl", "ping", "0.154 0 -0.17")}{sensor_part("DVL", "dvl_a50.stl", "dvl", "-0.126 0 0.12")}</base_link>
{"".join(motors)}
<sensor name="imu" type="imu" rate="200"><link name="Vehicle"/><origin xyz="0 0 0" rpy="0 0 0"/><ros_publisher topic="/stonefish/imu"/></sensor>
<sensor name="odom" type="odometry" rate="200"><link name="Vehicle"/><origin xyz="0 0 0" rpy="0 0 0"/><ros_publisher topic="/stonefish/odom"/></sensor>
<sensor name="dvl" type="dvl" rate="10"><link name="Vehicle"/><origin xyz="-0.126 0 0.15" rpy="0 0 0"/><specs beam_angle="30.0" beam_positive_z="true"/>
  <range velocity="5.0 5.0 5.0" altitude_min="0.1" altitude_max="50.0"/><noise velocity_percent="0.3" velocity="0.005" altitude="0.01"/><ros_publisher topic="/stonefish/dvl"/></sensor>
<sensor name="cam" type="camera" rate="5"><link name="Vehicle"/><origin xyz="0.30 0 -0.05" rpy="{cam}"/><specs resolution_x="320" resolution_y="180" horizontal_fov="80.0"/><ros_publisher topic="/stonefish/camera"/></sensor>
<sensor name="msis" type="msis"><link name="Vehicle"/><origin xyz="0.154 0 -0.215" rpy="{cam}"/><specs step="1.8" bins="500" horizontal_beam_width="2.0" vertical_beam_width="20.0"/>
  <settings range_min="0.5" range_max="10.0" rotation_min="-180.0" rotation_max="180.0" gain="1.5"/><noise multiplicative="0.02" additive="0.02"/><display colormap="hot"/><ros_publisher topic="/stonefish/msis"/></sensor>
<ros_subscriber thrusters="/stonefish/thrusters"/>
<world_transform xyz="0 0 0.3" rpy="0 0 0"/>
</robot>
'''


def scene(heavy=False):
    looks = "".join(f'<look name="{n}" rgb="{c}" roughness="0.6"/>' for n, c in
                    (("wall", "0.55 0.65 0.7"), ("block", "0.7 0.45 0.25"), ("floor", "0.45 0.42 0.3"), ("amrov", "0.95 0.55 0.1"), ("black", "0.05 0.05 0.05"), ("hull", "0.08 0.35 0.8"), ("ping", "0.95 0.85 0.1"), ("dvl", "0.9 0.15 0.1")))
    mats = (("Neutral", 1022), ("Rock", 2500), ("Float", 700), ("Ballast", 1340))
    fric = "".join(f'<friction material1="{a}" material2="{b}" static="0.5" dynamic="0.3"/>' for i, (a, _) in enumerate(mats) for b, _ in mats[i:])
    return ('<?xml version="1.0"?>\n<!-- GENERATED by stonefish_scene.py -->\n<scenario>\n<environment><ned latitude="8.5" longitude="79.5"/>'
            '<ocean><water density="1022.0" jerlov="0.2"/><waves height="0.0"/></ocean><atmosphere><sun azimuth="120.0" elevation="60.0"/></atmosphere></environment>\n'
            '<materials>' + "".join(f'<material name="{n}" density="{d}" restitution="0.3"/>' for n, d in mats) + f'<friction_table>{fric}</friction_table></materials>\n'
            f'<looks>{looks}</looks>\n' + statics() + (heavy_robot() if heavy else robot()) + '</scenario>\n')


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    box_obj(os.path.join(OUT, "hull.obj"), L, W, H)
    with open(os.path.join(OUT, "amrov_pool.scn"), "w") as f:
        f.write(scene())
    box_obj(os.path.join(OUT, "hull_heavy.obj"), 0.45, 0.34, 0.04344)
    box_obj(os.path.join(OUT, "marker.obj"), 0.03, 0.03, 0.03)
    heavy_meshes()
    with open(os.path.join(OUT, "amrov_heavy_pool.scn"), "w") as f:
        f.write(scene(heavy=True))
    print("written", OUT)
