#!/usr/bin/env python3
"""
Generator URDF khusus Gazebo dari urdf/irb390.urdf (URDF RViz TIDAK diubah).

Yang ditambahkan:
  * <inertial> untuk semua link (massa = estimasi/placeholder, tensor inersia dihitung dari mesh STL)
  * <collision> primitif sederhana (platform, tool_flange, box) -- mesh visual 237k segitiga tidak dipakai utk kolisi
  * <dynamics> kecil pada semua joint non-fixed
  * gravity=false pada link robot (replay kinematik; mencegah link jatuh sebelum controller aktif)
  * blok <ros2_control> (command: position, state: position+velocity) utk SEMUA joint non-fixed
  * plugin sim (placeholder, diisi oleh launch sesuai Gazebo Fortress / Harmonic)
  * link 'box' statis (dekorasi RViz) DIBUANG dari versi Gazebo -- diganti objek yg bisa diambil (worlds/, config/pick_place.yaml)
  * gripper vakum: link vacuum_cup (visual) + frame vacuum_cup_tip, plugin DetachableJoint per objek (attach/detach via topic)
  * kamera eye-in-hand 'hand_camera' di platform (sensor camera Gazebo)
Output:
  urdf/irb390_gazebo.urdf.in      (placeholder @...@ diisi oleh launch)
  config/delta_controllers.yaml   (daftar joint urut sama dgn ros2_control)

Jalankan ulang bila irb390.urdf / mesh berubah:  python3 tools/make_gazebo_urdf.py
"""
import math, os, struct, sys
import numpy as np
import yaml
import xml.etree.ElementTree as ET

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Massa [kg] = ESTIMASI. Ganti dgn datasheet ABB bila perlu (tidak mempengaruhi gerak kinematik-replay).
MASS = {
    'base_link': 30.0, 'platform': 1.2, 'tool_flange': 0.8,
    'upper_arm_1': 2.5, 'upper_arm_2': 2.5, 'upper_arm_3': 2.5,
    'shaft4_inner': 0.6, 'shaft4_outer': 0.6, 'shaft5_inner': 0.6, 'shaft5_outer': 0.6,
}
RODS = 0.35
VIRTUAL = 0.01          # gimbal / platform_x / platform_y (link perantara ber-massa kecil)
VIRT_I = 1e-5


def load_stl(fn):
    d = open(fn, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(d, dtype=dt, count=n, offset=84)['v'].astype(float)


def mesh_inertial(fn, mass):
    """COM + tensor inersia (di sekitar COM, frame link) utk densitas seragam, diskalakan ke 'mass'."""
    v = load_stl(fn)
    a, b, c = v[:, 0], v[:, 1], v[:, 2]
    V6 = np.einsum('ij,ij->i', a, np.cross(b, c))
    vol = V6.sum() / 6.0
    if vol <= 0:
        raise ValueError('mesh tidak tertutup / orientasi normal terbalik: ' + fn)
    vi = V6 / 6.0
    com = (vi[:, None] * (a + b + c) / 4.0).sum(0) / vol
    s = a + b + c
    C = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            C[i, j] = (vi / 20.0 * (a[:, i] * a[:, j] + b[:, i] * b[:, j] + c[:, i] * c[:, j] + s[:, i] * s[:, j])).sum()
    C = C - vol * np.outer(com, com)               # momen kedua terpusat di COM
    I = (np.trace(C) * np.eye(3) - C) * (mass / vol)
    w = np.linalg.eigvalsh(I)
    if w.min() <= 0 or w[2] > w[0] + w[1] + 1e-12:  # harus fisis (pos-def + segitiga)
        raise ValueError('inersia tidak fisis: ' + fn)
    return com, I


def box_inertia(m, sx, sy, sz):
    return np.diag([m / 12 * (sy**2 + sz**2), m / 12 * (sx**2 + sz**2), m / 12 * (sx**2 + sy**2)])


def f(x):
    return '%.8g' % x


def add_inertial(link, mass, com, I):
    el = ET.Element('inertial')
    ET.SubElement(el, 'origin', xyz=' '.join(f(x) for x in com), rpy='0 0 0')
    ET.SubElement(el, 'mass', value=f(mass))
    ET.SubElement(el, 'inertia', ixx=f(I[0, 0]), ixy=f(I[0, 1]), ixz=f(I[0, 2]),
                  iyy=f(I[1, 1]), iyz=f(I[1, 2]), izz=f(I[2, 2]))
    link.insert(0, el)


def add_box_collision(link, lo, hi):
    lo, hi = np.asarray(lo), np.asarray(hi)
    col = ET.SubElement(link, 'collision')
    ET.SubElement(col, 'origin', xyz=' '.join(f(x) for x in (lo + hi) / 2), rpy='0 0 0')
    g = ET.SubElement(col, 'geometry')
    ET.SubElement(g, 'box', size=' '.join(f(x) for x in (hi - lo)))


def cylinder_inertia(m, r, l):
    return np.diag([m / 12 * (3 * r**2 + l**2), m / 12 * (3 * r**2 + l**2), m / 2 * r**2])


def add_fixed_link(root, name, parent, xyz, rpy, visual=None, mass=None, inertia=None):
    """Link baru + joint fixed ke 'parent'. visual = ('cylinder', (r, l), center_z) | ('box', (sx, sy, sz), 0) + rgba."""
    link = ET.SubElement(root, 'link', name=name)
    if mass:
        add_inertial(link, mass, [0, 0, 0], inertia)
    if visual:
        kind, dims, cz, rgba = visual
        v = ET.SubElement(link, 'visual')
        ET.SubElement(v, 'origin', xyz='0 0 %s' % f(cz), rpy='0 0 0')
        g = ET.SubElement(v, 'geometry')
        if kind == 'cylinder':
            ET.SubElement(g, 'cylinder', radius=f(dims[0]), length=f(dims[1]))
        else:
            ET.SubElement(g, 'box', size=' '.join(f(x) for x in dims))
        mat = ET.SubElement(v, 'material', name='mat_' + name)
        ET.SubElement(mat, 'color', rgba=rgba)
    j = ET.SubElement(root, 'joint', name=name + '_joint', type='fixed')
    ET.SubElement(j, 'parent', link=parent)
    ET.SubElement(j, 'child', link=name)
    ET.SubElement(j, 'origin', xyz=' '.join(f(x) for x in xyz), rpy=' '.join(f(x) for x in rpy))


def add_camera_sensor(root, link, name, topic, cam):
    g = ET.SubElement(root, 'gazebo', reference=link)
    ET.SubElement(g, 'gravity').text = 'false'
    s = ET.SubElement(g, 'sensor', name=name, type='camera')
    ET.SubElement(s, 'always_on').text = '1'
    ET.SubElement(s, 'update_rate').text = str(cam['rate'])
    ET.SubElement(s, 'visualize').text = 'false'
    ET.SubElement(s, 'topic').text = topic
    c = ET.SubElement(s, 'camera')
    ET.SubElement(c, 'horizontal_fov').text = str(cam['hfov'])
    im = ET.SubElement(c, 'image')
    ET.SubElement(im, 'width').text = str(cam['width'])
    ET.SubElement(im, 'height').text = str(cam['height'])
    ET.SubElement(im, 'format').text = 'R8G8B8'
    cl = ET.SubElement(c, 'clip')
    ET.SubElement(cl, 'near').text = str(cam['near'])
    ET.SubElement(cl, 'far').text = str(cam['far'])


def main():
    src = os.path.join(PKG, 'urdf', 'irb390.urdf')
    root = ET.parse(src).getroot()
    scene = yaml.safe_load(open(os.path.join(PKG, 'config', 'pick_place.yaml')))
    gz_links = []

    # world_joint z harus = base_z di pick_place.yaml (posisi world robot dipakai utk menghitung tinggi meja)
    wj = [j for j in root.findall('joint') if j.get('name') == 'world_joint'][0]
    assert abs(float(wj.find('origin').get('xyz').split()[2]) - scene['base_z']) < 1e-9, 'base_z != world_joint z'

    # buang 'box' dekoratif (statis, menempel ke robot) -> diganti objek bebas di world SDF
    for el in list(root):
        if (el.tag == 'link' and el.get('name') == 'box') or (el.tag == 'joint' and el.get('name') == 'box_joint'):
            root.remove(el)

    # --- gripper vakum + kamera tangan (ditambahkan SEBELUM loop agar tidak diproses generik)
    vac, cam = scene['vacuum'], scene['cameras']['hand']
    L, R = vac['cup_length'], vac['cup_radius']
    add_fixed_link(root, 'vacuum_cup', 'tool0', [0, 0, 0], [0, 0, 0],
                   visual=('cylinder', (R, L), -L / 2, '0.08 0.08 0.08 1'), mass=0.05, inertia=cylinder_inertia(0.05, R, L))
    add_fixed_link(root, 'vacuum_cup_tip', 'tool0', [0, 0, -L], [0, 0, 0])      # frame saja (titik hisap)
    th = math.pi / 2 + math.radians(cam['tilt_deg'])                            # +x kamera -> ke bawah, miring ke dalam
    add_fixed_link(root, 'hand_camera_link', 'platform', cam['xyz'], [0, th, 0],
                   visual=('box', (0.03, 0.05, 0.03), 0, '0.05 0.05 0.35 1'), mass=0.05, inertia=box_inertia(0.05, .03, .05, .03))
    add_camera_sensor(root, 'hand_camera_link', 'hand_camera', cam['topic'], cam)

    for link in list(root.findall('link')):
        name = link.get('name')
        if name in ('world', 'tool0', 'vacuum_cup', 'vacuum_cup_tip', 'hand_camera_link'):
            continue
        mesh = link.find('visual/geometry/mesh')
        if mesh is not None:
            fn = os.path.join(PKG, 'meshes', os.path.basename(mesh.get('filename')))
            m = MASS.get(name, RODS if name.startswith('rod_') else None)
            com, I = mesh_inertial(fn, m)
            add_inertial(link, m, com, I)
            if name in ('platform', 'tool_flange'):
                v = load_stl(fn).reshape(-1, 3)
                add_box_collision(link, v.min(0), v.max(0))
            gz_links.append(name)
        elif name == 'box':
            add_inertial(link, 0.1, [0, 0, 0], box_inertia(0.1, .05, .05, .05))
            add_box_collision(link, [-.025] * 3, [.025] * 3)
        else:                                                    # gimbal / platform_x / platform_y
            add_inertial(link, VIRTUAL, [0, 0, 0], np.eye(3) * VIRT_I)
            gz_links.append(name)

    joints = []
    for j in root.findall('joint'):
        if j.get('type') != 'fixed':
            ET.SubElement(j, 'dynamics', damping='0.05', friction='0.0')
            joints.append(j.get('name'))

    for n in gz_links:
        g = ET.SubElement(root, 'gazebo', reference=n)
        ET.SubElement(g, 'gravity').text = 'false'

    # DetachableJoint: satu instance per objek. Atribut attach/detach/output via topic (dijembatani ke ROS).
    for o in scene['objects']:
        g = ET.SubElement(root, 'gazebo')
        pl = ET.SubElement(g, 'plugin', filename='@DJ_LIB@', name='@DJ_NAME@')
        for k, v in (('parent_link', 'tool_flange'), ('child_model', o['name']), ('child_link', 'link'),
                     ('attach_topic', '/vacuum/%s/attach' % o['name']), ('detach_topic', '/vacuum/%s/detach' % o['name']),
                     ('output_topic', '/vacuum/%s/state' % o['name']), ('suppress_child_warning', 'true'),
                     ('initial_attach', 'false')):        # initial_attach hanya dikenal Gazebo >= Ionic; yg lama diabaikan
            ET.SubElement(pl, k).text = v

    rc = ET.SubElement(root, 'ros2_control', name='DeltaSystem', type='system')
    ET.SubElement(ET.SubElement(rc, 'hardware'), 'plugin').text = '@HW_PLUGIN@'
    for n in joints:
        jj = ET.SubElement(rc, 'joint', name=n)
        ET.SubElement(jj, 'command_interface', name='position')
        ET.SubElement(jj, 'state_interface', name='position')
        ET.SubElement(jj, 'state_interface', name='velocity')

    gz = ET.SubElement(root, 'gazebo')
    pl = ET.SubElement(gz, 'plugin', filename='@SIM_PLUGIN_LIB@', name='@SIM_PLUGIN_NAME@')
    ET.SubElement(pl, 'parameters').text = '@CONTROLLERS_YAML@'

    ET.indent(root, space='  ')
    out = os.path.join(PKG, 'urdf', 'irb390_gazebo.urdf.in')
    with open(out, 'w') as fh:
        fh.write('<?xml version="1.0"?>\n<!-- DIGENERATE oleh tools/make_gazebo_urdf.py, jangan edit manual. '
                 'Placeholder @...@ diisi oleh launch/gazebo.launch.py -->\n')
        fh.write(ET.tostring(root, encoding='unicode'))
        fh.write('\n')

    yml = os.path.join(PKG, 'config', 'delta_controllers.yaml')
    with open(yml, 'w') as fh:
        fh.write('controller_manager:\n  ros__parameters:\n    update_rate: 200\n    use_sim_time: true\n'
                 '    joint_state_broadcaster:\n      type: joint_state_broadcaster/JointStateBroadcaster\n'
                 '    delta_position_controller:\n      type: forward_command_controller/ForwardCommandController\n\n'
                 'delta_position_controller:\n  ros__parameters:\n    interface_name: position\n    joints:\n')
        for n in joints:
            fh.write('      - %s\n' % n)
    print('OK:', out, '|', yml, '|', len(joints), 'joint non-fixed')


if __name__ == '__main__':
    sys.exit(main())
