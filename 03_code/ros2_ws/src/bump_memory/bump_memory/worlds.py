"""Worlds as SDF text. Usage: python3 -m bump_memory.worlds <door|detour|S1-07|S2-03|S3-00|S4-00> > world.sdf

door   : the glass door is the only way to the goal; it opens after the first contact
detour : fixed glass in the short opening, a second open passage further away
S1-xx  : static glass walls/doors/windows
S2-xx  : transient opening doors, moving panels, vertical poles outside LiDAR FOV
S3-xx  : collision-free false-alarm stress (WindEffects gusts + doubled IMU noise + sharp turns)
S4-xx  : fixed-speed, fixed-angle glass panel approaches for E2

Glass is collision geometry whose (translucent) visual has visibility flag 0x2. The LiDAR
masks that flag out, so it sees through the glass, while cameras and people can see it.
"""
import sys

import numpy as np

from .core.suite import ROOM, spec

GLASS, HIDDEN = 0x2, 0x4          # HIDDEN: the drone's own body, not seen by its LiDAR
FRONT = 0x8                       # front wall: seen by the LiDAR, not by the overview camera
LIDAR_MASK = 0x3FFFFFFF & ~(GLASS | HIDDEN)
CAGE_R = 0.40                     # X3 propellers reach 0.36 m from the centre
GOAL_Z = 1.2


def box(name, pose, size, color, flags=None, collision=True, alpha=1.0):
    geo = f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>"
    col = f"<collision name='c'>{geo}</collision>" if collision else ""
    vis = f"<visibility_flags>{flags}</visibility_flags>" if flags else ""
    c = f"{color} {alpha}"
    return (f"<model name='{name}'><static>true</static><pose>{pose[0]} {pose[1]} {pose[2]} 0 0 0</pose>"
            f"<link name='l'>{col}<visual name='v'>{geo}<transparency>{1 - alpha}</transparency>"
            f"<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>{vis}</visual></link></model>")


def slider(name, pose, size, material, flags, axis, lower, upper, topic, speed):
    """A box on a prismatic joint, driven by a position topic at a limited speed."""
    geo = f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>"
    vis = f"<visibility_flags>{flags}</visibility_flags>" if flags else ""
    return f"""<model name='{name}'><pose>{pose[0]} {pose[1]} {pose[2]} 0 0 0</pose>
<link name='l'><gravity>false</gravity><inertial><mass>60</mass><inertia><ixx>40</ixx><iyy>30</iyy><izz>15</izz></inertia></inertial>
<collision name='c'>{geo}</collision><visual name='v'>{geo}{material}{vis}</visual></link>
<joint name='fix' type='prismatic'><parent>world</parent><child>l</child><axis><xyz>{axis}</xyz>
<limit><lower>{lower}</lower><upper>{upper}</upper></limit></axis></joint>
<plugin filename='gz-sim-joint-position-controller-system' name='gz::sim::systems::JointPositionController'>
<joint_name>fix</joint_name><topic>{topic}</topic><use_velocity_commands>true</use_velocity_commands><cmd_max>{speed}</cmd_max>
</plugin></model>"""


GLASS_LOOK = ("<transparency>0.45</transparency><material><ambient>0.1 0.6 1 1</ambient>"
              "<diffuse>0.1 0.6 1 1</diffuse></material>")


def pane(i, p):
    h, sill = ROOM["height"], p.get("sill", 0.0)
    yaw = p.get("yaw", 0.0)
    if "center" in p:
        cx, cy = p["center"]
        width = p.get("width", p["y1"] - p["y0"])
    else:
        cx, cy = p["x"], (p["y0"] + p["y1"]) / 2
        width = p["y1"] - p["y0"]
    pose, size = (cx, cy, h / 2 + 0.02), (0.05, width, h)
    if p["opens"] is not None:
        return slider(f"glass_{i}", pose, size, GLASS_LOOK, GLASS, "0 1 0" if p["axis"] == "y" else "0 0 1",
                      -0.01, (size[1] if p["axis"] == "y" else h) + 0.05, "/door_cmd", 1.0)
    geo = f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>"
    out = (f"<model name='glass_{i}'><static>true</static><pose>{pose[0]} {pose[1]} {pose[2]} 0 0 {yaw}</pose><link name='l'>"
           f"<collision name='c'>{geo}</collision><visual name='v'>{geo}{GLASS_LOOK}<visibility_flags>{GLASS}</visibility_flags></visual></link></model>")
    if sill:                                      # window: visible wall below and above the glass
        for n, z, hh in (("sill", sill / 2, sill), ("lintel", h - 0.2, 0.4)):
            out += box(f"{n}_{i}", (cx + 0.12, cy, z), (0.15, width, hh), "0.55 0.55 0.6")
    return out


def mover(m):
    look = "<material><ambient>0.7 0.2 0.6 1</ambient><diffuse>0.7 0.2 0.6 1</diffuse></material>"
    if m["kind"] == "panel":                      # waits behind the wall, slides into the doorway
        w = 2 * m["half"]
        return slider("mover", (m["x"], m["y"] - w - 0.1, 1.0), (0.08, w, 1.9), look, None, "0 1 0", -0.01, w + 0.1, "/mover_cmd", 2.0)
    z = 0.32 - 0.5 if m["kind"] == "pole_below" else 2.10 + 0.5   # 1 m pole: tip at 0.32 / 2.10
    ax = "0 0 1" if m["kind"] == "pole_below" else "0 0 -1"
    return slider("mover", (m["x"], m["y"], z), (0.08, 0.08, 1.0), look, None, ax, -0.01, 0.8, "/mover_cmd", 1.5)


def imu_noise_xml(scale=1.0):
    """Gaussian noise + bias for the 250 Hz IMU (proposal Table I; doubled in S3)."""
    if scale <= 0.0:
        return ""
    a_std, a_bias, a_bstd = 0.02 * scale, 0.05 * scale, 0.01 * scale
    g_std, g_bias, g_bstd = 0.002 * scale, 0.001 * scale, 0.0005 * scale
    axis = lambda s, b, bs: (
        f"<noise type='gaussian'><mean>0.0</mean><stddev>{s:.6f}</stddev>"
        f"<bias_mean>{b:.6f}</bias_mean><bias_stddev>{bs:.6f}</bias_stddev></noise>"
    )
    ang = "".join(f"<{ax}>{axis(g_std, g_bias, g_bstd)}</{ax}>" for ax in ("x", "y", "z"))
    lin = "".join(f"<{ax}>{axis(a_std, a_bias, a_bstd)}</{ax}>" for ax in ("x", "y", "z"))
    return f"<imu><angular_velocity>{ang}</angular_velocity><linear_acceleration>{lin}</linear_acceleration></imu>"


def wind_xml(wind):
    """Gazebo Harmonic WindEffects plugin for S3 false-alarm stress gusts."""
    if not wind:
        return ""
    wx, wy, wz = wind["mean"]
    gust = wind.get("gust_std", 1.5)
    scale = wind.get("force_scale", 0.12)
    return f"""<wind><linear_velocity>{wx} {wy} {wz}</linear_velocity></wind>
<plugin filename='gz-sim-wind-effects-system' name='gz::sim::systems::WindEffects'>
<force_approximation_scaling_factor>{scale}</force_approximation_scaling_factor>
<horizontal>
  <magnitude>
    <time_for_rise>2.0</time_for_rise>
    <sin><amplitude_percent>0.45</amplitude_percent><period>8.0</period></sin>
    <noise type='gaussian'><mean>0.0</mean><stddev>{gust}</stddev></noise>
  </magnitude>
  <direction>
    <time_for_rise>4.0</time_for_rise>
    <sin><amplitude>25.0</amplitude><period>12.0</period></sin>
    <noise type='gaussian'><mean>0.0</mean><stddev>0.2</stddev></noise>
  </direction>
</horizontal>
<vertical>
  <noise type='gaussian'><mean>0.0</mean><stddev>{0.25 * gust:.3f}</stddev></noise>
</vertical>
</plugin>"""


def drone(start=(0.0, 0.0), imu_noise_scale=1.0):
    hid = f"<visibility_flags>{HIDDEN}</visibility_flags>"
    rotors, motors, conf = "", "", ""
    layout = [(0.13, -0.22, 1), (-0.13, 0.2, 1), (0.13, 0.22, -1), (-0.13, -0.2, -1)]
    for i, (x, y, d) in enumerate(layout):
        rotors += f"""<link name='rotor_{i}'><pose>{x} {y} 0.023 0 0 0</pose><inertial><mass>0.005</mass>
<inertia><ixx>9.75e-07</ixx><iyy>4.17e-05</iyy><izz>4.26e-05</izz></inertia></inertial>
<visual name='v'><geometry><box><size>0.2 0.02 0.005</size></box></geometry><material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>{hid}</visual></link>
<joint name='rotor_{i}_joint' type='revolute'><parent>base_link</parent><child>rotor_{i}</child><axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>"""
        motors += f"""<plugin filename='gz-sim-multicopter-motor-model-system' name='gz::sim::systems::MulticopterMotorModel'>
<robotNamespace>x3</robotNamespace><jointName>rotor_{i}_joint</jointName><linkName>rotor_{i}</linkName><turningDirection>{'ccw' if d > 0 else 'cw'}</turningDirection>
<timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown><maxRotVelocity>800</maxRotVelocity>
<motorConstant>8.54858e-06</motorConstant><momentConstant>0.016</momentConstant><commandSubTopic>command/motor_speed</commandSubTopic>
<actuator_number>{i}</actuator_number><rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
<rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType></plugin>"""
        conf += (f"<rotor><jointName>rotor_{i}_joint</jointName><forceConstant>8.54858e-06</forceConstant>"
                 f"<momentConstant>0.016</momentConstant><direction>{d}</direction></rotor>")
    orange = "<material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material>"
    return f"""<model name='x3'><pose>{start[0]} {start[1]} 0.26 0 0 0</pose>
<link name='base_link'><enable_wind>true</enable_wind><inertial><mass>1.5</mass><inertia><ixx>0.0347563</ixx><iyy>0.07</iyy><izz>0.0977</izz></inertia></inertial>
<collision name='cage'><geometry><cylinder><radius>{CAGE_R}</radius><length>0.5</length></cylinder></geometry>
<surface><contact><ode><kp>4000</kp><kd>45</kd></ode></contact><friction><ode><mu>0.2</mu><mu2>0.2</mu2></ode></friction></surface></collision>
<visual name='body'><geometry><box><size>0.22 0.16 0.08</size></box></geometry><material><ambient>0.1 0.1 0.3 1</ambient><diffuse>0.1 0.1 0.3 1</diffuse></material>{hid}</visual>
<visual name='cage'><transparency>0.35</transparency><geometry><cylinder><radius>{CAGE_R}</radius><length>0.5</length></cylinder></geometry>{orange}{hid}</visual>
<sensor name='imu' type='imu'><always_on>1</always_on><update_rate>250</update_rate><topic>/imu</topic>{imu_noise_xml(imu_noise_scale)}</sensor>
<sensor name='contact' type='contact'><always_on>1</always_on><update_rate>100</update_rate><contact><collision>cage</collision></contact></sensor>
<sensor name='lidar' type='gpu_lidar'><pose>0 0 0.1 0 0 0</pose><topic>/lidar</topic><update_rate>10</update_rate>
<lidar><scan><horizontal><samples>240</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
<vertical><samples>24</samples><min_angle>-0.122</min_angle><max_angle>0.908</max_angle></vertical></scan>
<range><min>0.1</min><max>40</max></range><visibility_mask>{LIDAR_MASK}</visibility_mask>
<noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar></sensor>
</link>{rotors}{motors}
<plugin filename='gz-sim-multicopter-control-system' name='gz::sim::systems::MulticopterVelocityControl'>
<robotNamespace>x3</robotNamespace><commandSubTopic>cmd_vel</commandSubTopic><enableSubTopic>enable</enableSubTopic><comLinkName>base_link</comLinkName>
<velocityGain>2.7 2.7 2.7</velocityGain><attitudeGain>2 3 0.15</attitudeGain><angularRateGain>0.4 0.52 0.18</angularRateGain>
<maximumLinearAcceleration>2 2 2</maximumLinearAcceleration><rotorConfiguration>{conf}</rotorConfiguration></plugin>
<plugin filename='gz-sim-odometry-publisher-system' name='gz::sim::systems::OdometryPublisher'>
<odom_frame>map</odom_frame><robot_base_frame>base_link</robot_base_frame><dimensions>3</dimensions><odom_publish_frequency>50</odom_publish_frequency><odom_topic>/odom</odom_topic></plugin>
</model>"""


def start_pose(s, seed):
    """Start position; seeds > 0 move it by up to 0.15 m."""
    if seed == 0:
        return s["start"]
    d = np.random.default_rng([7, seed]).uniform(-0.15, 0.15, 2)
    return tuple(round(float(a + b), 3) for a, b in zip(s["start"], d))


def world(scenario, seed=0, camera=True, imu_noise_scale=None):
    s, r = spec(scenario), ROOM
    start = start_pose(s, seed)
    noise_scale = s.get("imu_noise_scale", 1.0) if imu_noise_scale is None else imu_noise_scale
    cx, cy = (r["xmin"] + r["xmax"]) / 2, (r["ymin"] + r["ymax"]) / 2
    lx, ly, h = r["xmax"] - r["xmin"], r["ymax"] - r["ymin"], r["height"]
    grey, m = "0.75 0.75 0.72", []
    m += [box("wall_w", (r["xmin"], cy, h / 2), (0.15, ly, h), grey),
          box("wall_e", (r["xmax"], cy, h / 2), (0.15, ly, h), grey),
          box("wall_n", (cx, r["ymax"], h / 2), (lx, 0.15, h), grey),
          box("wall_s", (cx, r["ymin"], h / 2), (lx, 0.15, h), grey, FRONT)]
    for j, w in enumerate(s["walls"]):
        edges = [r["ymin"]] + [y for o in sorted(w["openings"]) for y in o] + [r["ymax"]]
        for i in range(0, len(edges), 2):
            a, b = edges[i], edges[i + 1]
            m.append(box(f"mid_{j}_{i}", (w["x"], (a + b) / 2, h / 2), (0.15, b - a, h), "0.55 0.55 0.6"))
    m += [pane(i, p) for i, p in enumerate(s["panes"])] + ([mover(s["mover"])] if s["mover"] else [])
    m.append(box("goal", (*s["goal"], 0.01), (0.7, 0.7, 0.02), "0.1 0.8 0.2", HIDDEN, False))
    return f"""<?xml version='1.0'?><sdf version='1.9'><world name='demo'>
<physics name='p' type='ignored'><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
<plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
<plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
<plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'><render_engine>ogre2</render_engine></plugin>
<plugin filename='gz-sim-imu-system' name='gz::sim::systems::Imu'/>
<plugin filename='gz-sim-contact-system' name='gz::sim::systems::Contact'/>
{wind_xml(s.get("wind"))}
<scene><ambient>0.6 0.6 0.6 1</ambient><background>0.85 0.9 0.95 1</background><grid>false</grid></scene>
<light type='directional' name='sun'><pose>0 0 10 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse><direction>-0.4 0.3 -0.9</direction></light>
<model name='ground'><static>true</static><link name='l'><collision name='c'><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>
<visual name='v'><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry><material><ambient>0.35 0.35 0.35 1</ambient><diffuse>0.35 0.35 0.35 1</diffuse></material></visual></link></model>
{''.join(m)}{drone(start, imu_noise_scale=noise_scale)}
{overview() if camera else ''}</world></sdf>"""


def overview():
    return f"""<model name='overview'><static>true</static><pose>-0.6 -4.9 6.4 0 0.70 0.93</pose><link name='l'>
<sensor name='cam' type='camera'><always_on>1</always_on><update_rate>15</update_rate><topic>/overview</topic>
<camera><visibility_mask>{0x3FFFFFFF & ~FRONT}</visibility_mask><horizontal_fov>1.05</horizontal_fov><image><width>640</width><height>360</height></image><clip><near>0.1</near><far>60</far></clip></camera></sensor></link></model>"""


if __name__ == "__main__":
    print(world(sys.argv[1] if len(sys.argv) > 1 else "door"))
