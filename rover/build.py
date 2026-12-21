"""Build Rover-01 in Gazebo SDF and ROS URDF from the same dimensions."""
import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

RADIUS, TRACK, WIDTH = .06, .30, .04
BODY = (.32, .25, .08)
CASTER = .025
ZERO = (0, 0, 0)
HALF_PI = math.pi / 2
NAVY = '0.055 0.11 0.18 1'
JADE = '0.02 0.64 0.58 1'
WHITE = '0.86 0.91 0.94 1'
TIRE = '0.045 0.05 0.055 1'
E = ET.SubElement


def vector(values):
    return ' '.join(f'{v:.14g}' for v in values)


def fields(parent, /, **data):
    for tag, value in data.items():
        E(parent, tag).text = str(value)


def inertia(link, mass, xyz, diagonal):
    block = E(link, 'inertial')
    fields(block, pose=vector(xyz + ZERO), mass=mass)
    fields(E(block, 'inertia'), ixx=diagonal[0], iyy=diagonal[1],
           izz=diagonal[2], ixy=0, iyz=0, ixz=0)


def part(link, display, name, shape, dims, xyz, color, rpy=ZERO, friction=None):
    # display is a ROS link with the same origin as its physical counterpart.
    for kind in ('collision', 'visual'):
        item = E(link, kind, name=name + '_' + kind)
        fields(item, pose=vector(xyz + rpy))
        geom = E(E(item, 'geometry'), shape)
        if kind == 'visual':
            fields(E(item, 'material'), ambient=color, diffuse=color)
        elif friction is not None:
            ode = E(E(E(item, 'surface'), 'friction'), 'ode')
            fields(ode, mu=friction, mu2=friction)
        ros = E(display, kind)
        E(ros, 'origin', xyz=vector(xyz), rpy=vector(rpy))
        if kind == 'visual':
            E(E(ros, 'material', name=name + '_paint'), 'color', rgba=color)
        data = {'box': ('size',), 'cylinder': ('radius', 'length'),
                'sphere': ('radius',)}[shape]
        params = dict(zip(data, (vector(dims),) if shape == 'box' else map(str, dims)))
        fields(geom, **params)
        E(E(ros, 'geometry'), shape, **params)


def frame(robot, name, xyz, parent='base_link', rpy=ZERO, wheel=False):
    link = E(robot, 'link', name=name)
    joint = E(robot, 'joint', name=name.removesuffix('_link') + '_joint',
              type='continuous' if wheel else 'fixed')
    E(joint, 'parent', link=parent)
    E(joint, 'child', link=name)
    E(joint, 'origin', xyz=vector(xyz), rpy=vector(rpy))
    if wheel:
        E(joint, 'axis', xyz='0 1 0')
    return link


def drive(model, robot):
    for side, sign in (('left', 1), ('right', -1)):
        name = 'wheel_' + side
        xyz = (0, sign * TRACK / 2, RADIUS)
        wheel = E(model, 'link', name=name + '_link')
        fields(wheel, pose=vector(xyz + ZERO))
        display = frame(robot, name + '_link', xyz, wheel=True)
        mass = .32
        radial = mass * (3 * RADIUS**2 + WIDTH**2) / 12
        inertia(wheel, mass, ZERO, (radial, mass * RADIUS**2 / 2, radial))
        part(wheel, display, name, 'cylinder', (RADIUS, WIDTH), ZERO, TIRE,
             (-HALF_PI, 0, 0), friction=1.0)
        # 圆冠轮胎以窄中心带近似接地。视觉、惯量与规划足迹仍取完整轮宽。
        wheel.find('collision/geometry/cylinder/length').text='0.004'
        joint = E(model, 'joint', name=name + '_joint', type='revolute')
        fields(joint, parent='base_link', child=name + '_link')
        axis = E(joint, 'axis')
        fields(axis, xyz='0 1 0')
        fields(E(axis, 'limit'), lower=-1e16, upper=1e16, effort=8, velocity=20)
    caster = E(model, 'link', name='caster_link')
    xyz = (-.15, 0, CASTER)
    fields(caster, pose=vector(xyz + ZERO))
    inertia(caster, .10, ZERO, (.4 * .10 * CASTER**2,) * 3)
    part(caster, frame(robot, 'caster_link', xyz), 'caster', 'sphere',
         (CASTER,), ZERO, WHITE, friction=.15)
    fields(E(model, 'joint', name='caster_joint', type='ball'),
           parent='base_link', child='caster_link')
    motor = E(model, 'plugin', filename='gz-sim-diff-drive-system',
              name='gz::sim::systems::DiffDrive')
    fields(motor, left_joint='wheel_left_joint', right_joint='wheel_right_joint',
           wheel_separation=TRACK, wheel_radius=RADIUS, topic='/cmd_vel',
           odom_topic='/odom', tf_topic='/tf', frame_id='odom',
           child_frame_id='base_footprint', odom_publish_frequency=30,
           max_linear_velocity=.46, min_linear_velocity=-.46,
           max_angular_velocity=1.9, min_angular_velocity=-1.9,
           max_linear_acceleration=1, min_linear_acceleration=-1,
           max_angular_acceleration=2, min_angular_acceleration=-2)
    states = E(model, 'plugin', filename='gz-sim-joint-state-publisher-system',
               name='gz::sim::systems::JointStatePublisher')
    fields(states, topic='/joint_states', update_rate=30)
    for side in ('left', 'right'):
        fields(states, joint_name='wheel_' + side + '_joint')


def instruments(body, display, robot, profile):
    sensors = {}

    def sensor(name, kind, topic, xyz, hz):
        frame(robot, name, xyz)
        sensors[name] = dict(topic=topic, xyz_m=xyz, hz=hz)
        node = E(body, 'sensor', name=name + '_sensor', type=kind)
        fields(node, topic=topic, pose=vector(xyz + ZERO), gz_frame_id=name,
               update_rate=hz, always_on='true', visualize='false')
        return node

    imu = E(sensor('imu_link', 'imu', '/imu', (0, 0, .09), 100), 'imu')
    # Noise injection belongs to the external, seeded degradation layer.
    fields(imu, enable_orientation='false')
    part(body, display, 'tower', 'cylinder', (.038, .046), (0, 0, .153), JADE)
    part(body, display, 'scanner', 'cylinder', (.042, .026), (0, 0, .189), NAVY)
    for cloud in ([False, True] if profile == 'cloud' else [False]):
        if cloud:
            name, topic, height, near, lines = 'lidar3d_link', '/lidar3d', .27, .13, 16
            part(body, display, 'cap', 'cylinder', (.035, .08), (0, 0, .242), WHITE)
        else:
            name, topic, height, near, lines = 'base_scan', '/scan', .18, .06, 1
        laser = E(sensor(name, 'gpu_lidar', topic, (0, 0, height), 5), 'lidar')
        scan = E(laser, 'scan')
        fields(E(scan, 'horizontal'), samples=360, resolution=1,
               min_angle=0, max_angle=6.28)
        if cloud:
            fields(E(scan, 'vertical'), samples=lines, resolution=1,
                   min_angle=-math.pi/12, max_angle=math.pi/12)
        fields(E(laser, 'range'), min=near, max=20, resolution=.015)
        fields(E(laser, 'noise'), type='gaussian', mean=0, stddev=.01)
        sensors[name].update(lines=lines, samples=360, range_m=[near, 20],
                             horizontal_rad=[0, 6.28], sigma_m=.01,
                             vertical_deg=[-15, 15] if cloud else [0, 0])
    if profile == 'rgbd':
        part(body, display, 'camera', 'box', (.028, .094, .032), (.116, 0, .146), NAVY)
        node = sensor('camera_link', 'rgbd_camera', '/rgbd', (.13, 0, .146), 10)
        optical = 'camera_optical_frame'
        frame(robot, optical, ZERO, 'camera_link', (-HALF_PI, 0, -HALF_PI))
        camera = E(node, 'camera')
        fields(camera, horizontal_fov=math.pi/2, optical_frame_id=optical)
        fields(E(camera, 'image'), width=320, height=240, format='R8G8B8')
        fields(E(camera, 'clip'), near=.10, far=8)
        sensors['camera_link'].update(optical_frame=optical, size_px=[320, 240],
                                      hfov_deg=90, nominal_f_px=160, range_m=[.1, 8])
    return sensors


def build(out, profile):
    sdf = ET.Element('sdf', version='1.11')
    model = E(sdf, 'model', name='rover01')
    robot = ET.Element('robot', name='rover01')
    E(robot, 'link', name='base_footprint')
    body = E(model, 'link', name='base_link')
    display = frame(robot, 'base_link', ZERO, parent='base_footprint')
    # Lumped chassis, payload and battery. Axle projection is the model origin.
    x, y, z = BODY
    inertia(body, 6, (-.045, 0, .09),
            tuple(6 * (a*a + b*b) / 12 for a, b in ((y, z), (x, z), (x, y))))
    part(body, display, 'deck', 'box', BODY, (-.03, 0, .09), JADE)
    bumper = E(body, 'sensor', name='deck_contact', type='contact')
    fields(bumper, topic='/rover/contacts', always_on='true', update_rate=0)
    fields(E(bumper, 'contact'), collision='deck_collision')
    part(body, display, 'battery', 'box', (.09, .21, .024), (-.135, 0, .142), WHITE)
    drive(model, robot)
    sensors = instruments(body, display, robot, profile)
    out.mkdir(parents=True, exist_ok=True)
    for root, name in ((sdf, 'rover.sdf'), (robot, 'robot.urdf')):
        ET.indent(root)
        ET.ElementTree(root).write(out / name, encoding='utf-8')
    metadata = dict(profile=profile, track_m=TRACK, radius_m=RADIUS, contact_band_m=.004, wheel_width_m=WIDTH,
                    footprint_m=[[-.19, -.17], [.13, -.17], [.13, .17], [-.19, .17]],
                    sensors=sensors)
    (out / 'calibration.json').write_text(json.dumps(metadata, indent=2) + '\n',
                                          encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('outdir', type=Path)
    parser.add_argument('--profile', choices=('planar', 'cloud', 'rgbd'), required=True)
    args = parser.parse_args()
    build(args.outdir, args.profile)

