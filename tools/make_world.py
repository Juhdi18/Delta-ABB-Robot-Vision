#!/usr/bin/env python3
"""
Generator world Gazebo untuk pick & place:  config/pick_place.yaml -> worlds/delta_pick_place.sdf.in

Isi world: fisika + sensors (kamera) + scene broadcaster, lantai, meja, penanda slot tujuan,
kubus berwarna (bebas, dinamis) dan kamera tetap 'scene_camera'.
Placeholder (diisi launch sesuai Gazebo Fortress / Harmonic):  @GZ_PFX@  @GZ_NS@

Jalankan ulang bila pick_place.yaml berubah:  python3 tools/make_world.py   (lalu tools/make_gazebo_urdf.py)
"""
import math
import os
import sys
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def f(x):
    return '%.6g' % x


def rgba(c, a=1.0):
    return '%s %s %s %s' % (f(c[0]), f(c[1]), f(c[2]), f(a))


def box_model(name, pose, size, color, static=True, mass=None, collision=True, friction=None):
    sx, sy, sz = size
    pose = list(pose) + [0.0] * (6 - len(pose))                  # selalu 6 nilai: x y z roll pitch yaw
    out = ['    <model name="%s">' % name, '      <pose>%s</pose>' % ' '.join(f(x) for x in pose)]
    if static:
        out.append('      <static>true</static>')
    out.append('      <link name="link">')
    if mass:
        out += ['        <inertial><mass>%s</mass><inertia>' % f(mass),
                '          <ixx>%s</ixx><iyy>%s</iyy><izz>%s</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>' % (
                    f(mass / 12 * (sy**2 + sz**2)), f(mass / 12 * (sx**2 + sz**2)), f(mass / 12 * (sx**2 + sy**2))),
                '        </inertia></inertial>']
    if collision:
        out += ['        <collision name="collision"><geometry><box><size>%s %s %s</size></box></geometry>' % (f(sx), f(sy), f(sz))]
        if friction:
            out.append('          <surface><friction><ode><mu>%s</mu><mu2>%s</mu2></ode></friction></surface>' % (f(friction), f(friction)))
        out.append('        </collision>')
    out += ['        <visual name="visual"><geometry><box><size>%s %s %s</size></box></geometry>' % (f(sx), f(sy), f(sz)),
            '          <material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>' % (rgba(color), rgba(color)),
            '      </link>', '    </model>']
    return '\n'.join(out)


def camera_model(name, cam):
    ex, ey, ez = cam['eye']
    lx, ly, lz = cam['look_at']
    dx, dy, dz = lx - ex, ly - ey, lz - ez
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))            # + = menunduk
    return '\n'.join([
        '    <model name="%s">' % name,
        '      <static>true</static>',
        '      <pose>%s %s %s 0 %s %s</pose>' % (f(ex), f(ey), f(ez), f(pitch), f(yaw)),
        '      <link name="link">',
        '        <visual name="body"><geometry><box><size>0.06 0.08 0.06</size></box></geometry>',
        '          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>',
        '        <sensor name="%s" type="camera">' % name,
        '          <always_on>1</always_on><update_rate>%s</update_rate><visualize>false</visualize>' % cam['rate'],
        '          <topic>%s</topic>' % cam['topic'],
        '          <camera>',
        '            <horizontal_fov>%s</horizontal_fov>' % cam['hfov'],
        '            <image><width>%d</width><height>%d</height><format>R8G8B8</format></image>' % (cam['width'], cam['height']),
        '            <clip><near>%s</near><far>%s</far></clip>' % (cam['near'], cam['far']),
        '          </camera>',
        '        </sensor>',
        '      </link>',
        '    </model>'])


def main():
    sc = yaml.safe_load(open(os.path.join(PKG, 'config', 'pick_place.yaml')))
    tx, ty, tz = sc['table']['size']
    cx, cy = sc['table']['center_xy']
    parts = []
    A = parts.append
    A('<?xml version="1.0"?>')
    A('<!-- DIGENERATE oleh tools/make_world.py dari config/pick_place.yaml, jangan edit manual. '
      'Placeholder @GZ_PFX@ / @GZ_NS@ diisi oleh launch/gazebo.launch.py -->')
    A('<sdf version="1.8">')
    A('  <world name="%s">' % sc['world_name'])
    A('    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>')
    for lib, cls, extra in (('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''),
                            ('scene-broadcaster', 'SceneBroadcaster', ''),
                            ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')):
        A('    <plugin filename="@GZ_PFX@-%s-system" name="@GZ_NS@::systems::%s">%s</plugin>' % (lib, cls, extra))
    A('    <gravity>0 0 -9.81</gravity>')
    A('    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.72 0.82 0.92 1</background><shadows>true</shadows></scene>')
    A('    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>'
      '<diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.9</direction></light>')
    A('    <model name="ground_plane"><static>true</static><link name="link">'
      '<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>'
      '<visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>'
      '<material><ambient>0.45 0.47 0.5 1</ambient><diffuse>0.45 0.47 0.5 1</diffuse></material></visual>'
      '</link></model>')
    A(box_model('work_table', [cx, cy, tz / 2], [tx, ty, tz], [0.62, 0.50, 0.36], friction=1.0))
    # penanda slot tujuan (hanya visual, tanpa kolisi)
    for i, (o, slot) in enumerate(zip(sc['objects'], sc['place_slots'])):
        s = max(o['size'][0], o['size'][1]) * 1.5
        A(box_model('slot_marker_%d' % (i + 1), [slot[0], slot[1], tz + 0.001], [s, s, 0.002],
                    [0.55 + 0.45 * c for c in o['color']], collision=False))
    # objek yg diambil (dinamis). Dinaikkan 0.5 mm agar tidak mulai dalam keadaan menembus meja.
    for o in sc['objects']:
        A(box_model(o['name'], [o['xy'][0], o['xy'][1], tz + o['size'][2] / 2 + 0.0005, 0, 0, 0], o['size'], o['color'],
                    static=False, mass=o['mass'], friction=1.0))
    A(camera_model('scene_camera', sc['cameras']['scene']))
    A('  </world>')
    A('</sdf>')
    out = os.path.join(PKG, 'worlds', 'delta_pick_place.sdf.in')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as fh:
        fh.write('\n'.join(parts) + '\n')
    print('OK:', out)


if __name__ == '__main__':
    sys.exit(main())
