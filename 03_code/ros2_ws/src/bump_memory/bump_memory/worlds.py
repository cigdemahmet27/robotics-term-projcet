"""Demo worlds as SDF text. Usage: python3 -m bump_memory.worlds <scenario> > world.sdf

door   : the glass door is the only way to the goal; it opens after the first contact
detour : fixed glass in the short opening, a second open passage further away

Glass is collision geometry whose (translucent) visual has visibility flag 0x2. The LiDAR
masks that flag out, so it sees through the glass, while cameras and people can see it.
"""
import sys

GLASS, HIDDEN = 0x2, 0x4          # HIDDEN: the drone's own body, not seen by its LiDAR
FRONT = 0x8                       # front wall: seen by the LiDAR, not by the overview camera
LIDAR_MASK = 0x3FFFFFFF & ~(GLASS | HIDDEN)
CAGE_R = 0.40                     # X3 propellers reach 0.36 m from the centre
SCENARIOS = {
    "door": dict(openings=[(-0.8, 0.8)], glass=(-0.8, 0.8), opens=True),
    "detour": dict(openings=[(-0.8, 0.8), (2.0, 3.6)], glass=(-0.8, 0.8), opens=False),
}
ROOM = dict(xmin=-1.5, xmax=8.5, ymin=-2.5, ymax=4.0, wall_x=4.0, height=2.4)
GOAL = (7.0, 0.0, 1.2)


def box(name, pose, size, color, flags=None, collision=True, alpha=1.0):
    geo = f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>"
    col = f"<collision name='c'>{geo}</collision>" if collision else ""
    vis = f"<visibility_flags>{flags}</visibility_flags>" if flags else ""
    c = f"{color} {alpha}"
    return (f"<model name='{name}'><static>true</static><pose>{pose[0]} {pose[1]} {pose[2]} 0 0 0</pose>"
            f"<link name='l'>{col}<visual name='v'>{geo}<transparency>{1 - alpha}</transparency>"
            f"<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>{vis}</visual></link></model>")


def door(glass, opens):
    y0, y1 = glass
    w, h = y1 - y0, ROOM["height"]
    geo = f"<geometry><box><size>0.05 {w} {h}</size></box></geometry>"
    glass_vis = (f"<visual name='v'>{geo}<transparency>0.45</transparency><material><ambient>0.1 0.6 1 1</ambient>"
                 f"<diffuse>0.1 0.6 1 1</diffuse></material><visibility_flags>{GLASS}</visibility_flags></visual>")
    pose = f"<pose>{ROOM['wall_x'] - 0.12} {(y0 + y1) / 2} {h / 2 + 0.02} 0 0 0</pose>"
    link = f"<collision name='c'>{geo}</collision>{glass_vis}"
    if not opens:
        return f"<model name='glass'><static>true</static>{pose}<link name='l'>{link}</link></model>"
    return f"""<model name='glass'>{pose}
<link name='l'><gravity>false</gravity><inertial><mass>60</mass><inertia><ixx>40</ixx><iyy>30</iyy><izz>15</izz></inertia></inertial>{link}</link>
<joint name='fix' type='prismatic'><parent>world</parent><child>l</child><axis><xyz>0 1 0</xyz>
<limit><lower>-0.01</lower><upper>{w + 0.05}</upper></limit></axis></joint>
<plugin filename='gz-sim-joint-position-controller-system' name='gz::sim::systems::JointPositionController'>
<joint_name>fix</joint_name><topic>/door_cmd</topic><p_gain>600</p_gain><d_gain>500</d_gain><cmd_max>2000</cmd_max><cmd_min>-2000</cmd_min>
</plugin></model>"""


def drone():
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
    return f"""<model name='x3'><pose>0 0 0.26 0 0 0</pose>
<link name='base_link'><inertial><mass>1.5</mass><inertia><ixx>0.0347563</ixx><iyy>0.07</iyy><izz>0.0977</izz></inertia></inertial>
<collision name='cage'><geometry><cylinder><radius>{CAGE_R}</radius><length>0.5</length></cylinder></geometry>
<surface><friction><ode><mu>0.2</mu><mu2>0.2</mu2></ode></friction></surface></collision>
<visual name='body'><geometry><box><size>0.22 0.16 0.08</size></box></geometry><material><ambient>0.1 0.1 0.3 1</ambient><diffuse>0.1 0.1 0.3 1</diffuse></material>{hid}</visual>
<visual name='cage'><transparency>0.35</transparency><geometry><cylinder><radius>{CAGE_R}</radius><length>0.5</length></cylinder></geometry>{orange}{hid}</visual>
<sensor name='imu' type='imu'><always_on>1</always_on><update_rate>250</update_rate><topic>/imu</topic></sensor>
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


def world(scenario):
    s, r = SCENARIOS[scenario], ROOM
    cx, cy = (r["xmin"] + r["xmax"]) / 2, (r["ymin"] + r["ymax"]) / 2
    lx, ly, h = r["xmax"] - r["xmin"], r["ymax"] - r["ymin"], r["height"]
    grey, m = "0.75 0.75 0.72", []
    m += [box("wall_w", (r["xmin"], cy, h / 2), (0.15, ly, h), grey),
          box("wall_e", (r["xmax"], cy, h / 2), (0.15, ly, h), grey),
          box("wall_n", (cx, r["ymax"], h / 2), (lx, 0.15, h), grey),
          box("wall_s", (cx, r["ymin"], h / 2), (lx, 0.15, h), grey, FRONT)]
    edges = [r["ymin"]] + [y for o in s["openings"] for y in o] + [r["ymax"]]
    for i in range(0, len(edges), 2):
        a, b = edges[i], edges[i + 1]
        m.append(box(f"mid_{i}", (r["wall_x"], (a + b) / 2, h / 2), (0.15, b - a, h), "0.55 0.55 0.6"))
    m.append(box("goal", (GOAL[0], GOAL[1], 0.01), (0.7, 0.7, 0.02), "0.1 0.8 0.2", HIDDEN, False))
    return f"""<?xml version='1.0'?><sdf version='1.9'><world name='demo'>
<physics name='p' type='ignored'><max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
<plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
<plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
<plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'><render_engine>ogre2</render_engine></plugin>
<plugin filename='gz-sim-imu-system' name='gz::sim::systems::Imu'/>
<plugin filename='gz-sim-contact-system' name='gz::sim::systems::Contact'/>
<scene><ambient>0.6 0.6 0.6 1</ambient><background>0.85 0.9 0.95 1</background><grid>false</grid></scene>
<light type='directional' name='sun'><pose>0 0 10 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse><direction>-0.4 0.3 -0.9</direction></light>
<model name='ground'><static>true</static><link name='l'><collision name='c'><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>
<visual name='v'><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry><material><ambient>0.35 0.35 0.35 1</ambient><diffuse>0.35 0.35 0.35 1</diffuse></material></visual></link></model>
{''.join(m)}{door(s['glass'], s['opens'])}{drone()}
<model name='overview'><static>true</static><pose>-0.6 -4.9 6.4 0 0.70 0.93</pose><link name='l'>
<sensor name='cam' type='camera'><always_on>1</always_on><update_rate>15</update_rate><topic>/overview</topic>
<camera><visibility_mask>{0x3FFFFFFF & ~FRONT}</visibility_mask><horizontal_fov>1.05</horizontal_fov><image><width>640</width><height>360</height></image><clip><near>0.1</near><far>60</far></clip></camera></sensor></link></model>
</world></sdf>"""


if __name__ == "__main__":
    print(world(sys.argv[1] if len(sys.argv) > 1 else "door"))
