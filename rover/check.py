"""Static profile checks, including placement inside a world. No simulation."""
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET
from build import build


def check(folder, profile):
    build(folder, profile)
    sdf = folder / 'rover.sdf'
    urdf = folder / 'robot.urdf'
    model = ET.parse(sdf).find('model')
    robot = ET.parse(urdf)
    assert model.get('name') == 'rover01'
    topics = {s.findtext('topic'): s for s in model.findall('link/sensor')}
    extra = {'planar': set(), 'cloud': {'/lidar3d'}, 'rgbd': {'/rgbd'}}
    assert topics.keys() == {'/scan', '/imu', '/rover/contacts'} | extra[profile]
    assert topics['/scan'].findtext('gz_frame_id') == 'base_scan'
    hit = topics['/rover/contacts'].findtext('contact/collision')
    assert model.find(f"link[@name='base_link']/collision[@name='{hit}']") is not None
    for topic in topics.keys() - {'/rover/contacts'}:
        sensor = topics[topic]
        name = sensor.findtext('gz_frame_id')
        mount = robot.find(f"joint/child[@link='{name}']/..")
        assert mount.find('origin').get('xyz').split() == sensor.findtext('pose').split()[:3]
    for side in ('left', 'right'):
        name = 'wheel_' + side
        wheel = model.find(f"link[@name='{name}_link']")
        assert wheel.findtext('collision/geometry/cylinder/radius') == wheel.findtext('pose').split()[2]
        assert model.findtext(f"joint[@name='{name}_joint']/axis/xyz") == '0 1 0'
    if profile == 'rgbd':
        optical = topics['/rgbd'].findtext('camera/optical_frame_id')
        assert robot.find(f"link[@name='{optical}']") is not None
    root = ET.Element('sdf', version='1.9')
    ET.SubElement(model, 'pose').text = '-2.5 0 0.001 0 0 0'
    ET.SubElement(root, 'world', name='test').append(model)
    world = folder / 'world.sdf'
    ET.ElementTree(root).write(world)
    for path in (sdf, world):
        subprocess.run(['gz', 'sdf', '-k', path], check=True)
    subprocess.run(['check_urdf', urdf], check=True)
    print('PASS', profile, flush=True)


if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Run without -O to enable checks')
    with TemporaryDirectory() as tmp:
        for variant in ('planar', 'cloud', 'rgbd'):
            check(Path(tmp) / variant, variant)
