#!/usr/bin/env python3
"""Cek statis tanpa ROS/Gazebo:  python3 tools/selfcheck.py"""
import os, sys, itertools, py_compile
import numpy as np
import xml.etree.ElementTree as ET
PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'scripts'))
from pick_place_logic import (Sequencer, build_steps, load_scene, object_rest_xyz, pick_candidate, tip_home, validate_steps)
from delta_kinematics import DeltaIRB390
from delta_gz_utils import CommandBuilder, load_controller_joints, load_joint_limits

ok = True
def chk(c, msg):
    global ok
    print(('PASS ' if c else 'FAIL ') + msg); ok &= bool(c)

for f in ('launch/gazebo.launch.py', 'scripts/delta_gz_commander.py', 'scripts/delta_slider_gz.py', 'scripts/delta_gz_utils.py',
          'scripts/pick_place_logic.py', 'scripts/vacuum_gripper.py', 'scripts/delta_pick_place.py', 'tools/make_world.py'):
    py_compile.compile(os.path.join(PKG, f), doraise=True)
chk(True, 'sintaks python OK')

tpl = open(os.path.join(PKG, 'urdf/irb390_gazebo.urdf.in')).read()
yaml_path = os.path.join(PKG, 'config/delta_controllers.yaml')
for hw, lib, nm in (('ign_ros2_control/IgnitionSystem', 'ign_ros2_control-system', 'ign_ros2_control::IgnitionROS2ControlPlugin'),
                    ('gz_ros2_control/GazeboSimSystem', 'gz_ros2_control-system', 'gz_ros2_control::GazeboSimROS2ControlPlugin')):
    u = tpl.replace('@DJ_LIB@', 'x-detachable-joint-system').replace('@DJ_NAME@', 'x::systems::DetachableJoint').replace('@HW_PLUGIN@', hw).replace('@SIM_PLUGIN_LIB@', lib).replace('@SIM_PLUGIN_NAME@', nm)\
           .replace('@CONTROLLERS_YAML@', yaml_path).replace('package://delta_juhdi/', 'file://' + PKG + '/')
    chk('@HW' not in u and '@SIM' not in u and '@CONTROLLERS' not in u and '@DJ' not in u, '[%s] placeholder habis' % hw.split('/')[0])
    r = ET.fromstring(u)
    links = {l.get('name'): l for l in r.findall('link')}
    joints = r.findall('joint')
    kids = [j.find('child').get('link') for j in joints]
    chk(len(kids) == len(set(kids)), 'tiap link punya <=1 parent (pohon, tanpa loop)')
    roots = set(links) - set(kids)
    chk(roots == {'world'}, 'root tunggal = world (%s)' % roots)
    chk(all(j.find('parent').get('link') in links and j.find('child').get('link') in links for j in joints), 'parent/child ada')
    for l in r.iter('mesh'):
        fn = l.get('filename')
        if not os.path.isfile(fn[len('file://'):]): chk(False, 'mesh hilang ' + fn)
    chk(all(os.path.isfile(m.get('filename')[7:]) for m in r.iter('mesh')), 'semua mesh file:// ada')
    bad = []
    for n, l in links.items():
        if n in ('world', 'tool0', 'vacuum_cup_tip'): continue          # frame saja, tanpa massa
        i = l.find('inertial')
        if i is None: bad.append(n + ':no-inertial'); continue
        m = float(i.find('mass').get('value')); a = i.find('inertia').attrib
        I = np.array([[a['ixx'], a['ixy'], a['ixz']], [a['ixy'], a['iyy'], a['iyz']], [a['ixz'], a['iyz'], a['izz']]], float)
        w = np.linalg.eigvalsh(I)
        if m <= 0 or w.min() <= 0 or w[2] > w[0] + w[1] + 1e-12: bad.append(n + ':inersia')
    chk(not bad, 'semua link ber-inertial fisis %s' % bad)
    nonfixed = [j.get('name') for j in joints if j.get('type') != 'fixed']
    rc = [j.get('name') for j in r.find('ros2_control').findall('joint')]
    ym = load_controller_joints(yaml_path)
    chk(nonfixed == rc == ym and len(rc) == 25, 'joint non-fixed == ros2_control == YAML (25)')
    chk(r.find('ros2_control/hardware/plugin').text == hw and any(p.get('filename') == lib for p in r.findall('gazebo/plugin')), 'plugin sim terisi')

kin = DeltaIRB390(os.path.join(PKG, 'config/manifest.json'))
cb = CommandBuilder(kin, ym, load_joint_limits(os.path.join(PKG, 'urdf/irb390.urdf')))
h, cl = cb.build([0, 0, 0], 0.0)
chk(h is not None and max(abs(x) for x in h) < 1e-9 and not cl, 'offset 0 -> semua joint = 0 (spawn pose == command awal)')
# demo penuh (amplitudo penuh) tanpa klem / None
bad = 0; prev = None; maxstep = 0
for t in np.arange(0, 30, 0.01):
    c, cl = cb.build([0.2 * np.cos(t), 0.2 * np.sin(t), 0.05 * np.sin(2 * t)], t)
    bad += (c is None) or bool(cl)
    if prev is not None and c is not None: maxstep = max(maxstep, np.abs(np.array(c[:-1]) - prev[:-1]).max())
    prev = c
chk(bad == 0, 'demo lingkaran: 0 titik di luar workspace / terklem; lompatan maks/10ms=%.4f rad' % maxstep)
# ekstrem slider +-0.3 (kubus penuh)
res = {}
for s in itertools.product((-.3, 0, .3), repeat=3):
    c, cl = cb.build(s, 0.0)
    res[s] = 'OUT' if c is None else ('clamp:' + ','.join(cl) if cl else 'ok')
nok = sum(v == 'ok' for v in res.values())
print('INFO slider +-0.3: %d/27 titik ok' % nok)
for s, v in res.items():
    if v != 'ok': print('     ', s, v)

# ------------------------------------------------------------------ pick & place / vakum / kamera
print('--- pick & place')
sc = load_scene(os.path.join(PKG, 'config/pick_place.yaml'))
r = ET.fromstring(tpl.replace('@HW_PLUGIN@', 'h').replace('@SIM_PLUGIN_LIB@', 'l').replace('@SIM_PLUGIN_NAME@', 'n')
                  .replace('@CONTROLLERS_YAML@', yaml_path).replace('@DJ_LIB@', 'dj').replace('@DJ_NAME@', 'djn')
                  .replace('package://delta_juhdi/', 'file://' + PKG + '/'))
wj = [j for j in r.findall('joint') if j.get('name') == 'world_joint'][0]
chk(abs(float(wj.find('origin').get('xyz').split()[2]) - sc['base_z']) < 1e-9, 'base_z (yaml) == world_joint z (URDF)')
chk('box' not in {l.get('name') for l in r.findall('link')}, "link 'box' statis tidak ada di URDF Gazebo")
lk = {l.get('name') for l in r.findall('link')}
chk({'vacuum_cup', 'vacuum_cup_tip', 'hand_camera_link'} <= lk, 'link cup vakum + kamera tangan ada')
chk(len(r.findall('.//sensor[@type="camera"]')) == 1, 'sensor kamera tangan ada di URDF')
dj = [p for p in r.findall('gazebo/plugin') if p.get('filename') == 'dj']
chk(sorted(p.find('child_model').text for p in dj) == sorted(o['name'] for o in sc['objects']), 'satu DetachableJoint per objek')
chk(all(p.find('parent_link').text == 'tool_flange' for p in dj) and 'tool_flange' in lk, 'parent_link = tool_flange (link SDF nyata, bukan link yg di-lump)')
tops = [p.find('attach_topic').text for p in dj] + [p.find('detach_topic').text for p in dj]
chk(len(set(tops)) == len(tops), 'topik attach/detach unik per objek (wajib utk banyak plugin)')

world = open(os.path.join(PKG, 'worlds/delta_pick_place.sdf.in')).read()
wr = ET.fromstring(world.replace('@GZ_PFX@', 'gz-sim').replace('@GZ_NS@', 'gz::sim'))
models = {m.get('name') for m in wr.iter('model')}
chk(wr.find('world').get('name') == sc['world_name'], 'nama world == world_name')
chk({o['name'] for o in sc['objects']} <= models and {'work_table', 'ground_plane', 'scene_camera'} <= models, 'world memuat meja, lantai, kamera, semua objek')
chk(any(p.get('name', '').endswith('sensors-system') or 'Sensors' in p.get('name', '') for p in wr.iter('plugin')), 'world memuat system Sensors (kamera butuh ini)')

kin2 = kin
th = tip_home(kin2, sc)
print('INFO tip_home (world) = %s' % np.round(th, 4))
steps, th = build_steps(sc, kin2)
bad_ik = validate_steps(steps, th, th, cb)
chk(not bad_ik, 'seluruh lintasan pick&place terjangkau IK tanpa klem %s' % bad_ik[:2])
steps_r, _ = build_steps(sc, kin2, reverse=True)
chk(not validate_steps(steps_r, th, th, cb), 'lintasan arah balik (loop) juga terjangkau')
tbl = sc['table']['size'][2]
chk(all(abs(o['xy'][0]) + o['size'][0] / 2 < sc['table']['size'][0] / 2 and abs(o['xy'][1]) + o['size'][1] / 2 < sc['table']['size'][1] / 2 for o in sc['objects'])
    and all(abs(q[0]) < sc['table']['size'][0] / 2 and abs(q[1]) < sc['table']['size'][1] / 2 for q in sc['place_slots']), 'objek & slot berada di atas meja')
sep = min(np.hypot(a[0] - b[0], a[1] - b[1]) for a, b in itertools.combinations([o['xy'] for o in sc['objects']] + sc['place_slots'], 2))
chk(sep >= 0.09, 'jarak antar objek/slot >= 9 cm (%.3f)' % sep)

# simulasi offline: robot + vakum tiruan (pakai pick_candidate yg sama dgn node)
def simulate(scene, steps, th, drop_first=False):
    poses = {o['name']: tuple(object_rest_xyz(scene, o)) for o in scene['objects']}
    seq = Sequencer(steps, th, scene)
    held, off, t, dt, prev, vmax, vacs = None, None, 0.0, 0.02, th.copy(), 0.0, 0
    while t < 600:
        pos, vac, done = seq.update(t, held is not None)
        vmax = max(vmax, np.linalg.norm(pos - prev) / dt); prev = pos.copy()
        if vac and held is None:
            c = pick_candidate(pos, poses, scene)
            if c and not (drop_first and c == scene['objects'][0]['name']):
                held, off, vacs = c, np.array(poses[c]) - pos, vacs + 1
        if not vac and held:
            held = None
        if held:
            poses[held] = tuple(pos + off)
        if done:
            break
        t += dt
    return poses, seq, t, vmax

poses, seq, T, vmax = simulate(sc, steps, th)
errs = [float(np.hypot(poses[o['name']][0] - q[0], poses[o['name']][1] - q[1])) for o, q in zip(sc['objects'], sc['place_slots'])]
zerr = [abs(poses[o['name']][2] - (tbl + o['size'][2] / 2)) for o in sc['objects']]
chk(max(errs) < 0.005 and max(zerr) < 0.005 and not seq.failed, 'simulasi offline: semua objek mendarat di slot (galat xy maks %.1f mm, z %.1f mm), %.0f s' % (max(errs) * 1e3, max(zerr) * 1e3, T))
chk(vmax < 1.0, 'kecepatan puncak ujung cup %.2f m/s < max_speed commander (1.0)' % vmax)
chk(abs(np.linalg.norm(seq.pos - th)) < 1e-9, 'robot kembali ke home di akhir')
# objek pertama "tidak bisa dihisap" -> dilewati, sisanya tetap selesai (tidak macet)
poses2, seq2, T2, _ = simulate(sc, steps, th, drop_first=True)
chk(seq2.failed == [sc['objects'][0]['name']] and seq2.done, 'kegagalan hisap ditangani: objek dilewati, urutan tetap selesai')
# kasus pick_candidate di luar jangkauan
tip_far = np.array([sc['objects'][0]['xy'][0], sc['objects'][0]['xy'][1], tbl + sc['objects'][0]['size'][2] + 0.05])
chk(pick_candidate(tip_far, {o['name']: tuple(object_rest_xyz(sc, o)) for o in sc['objects']}, sc) is None, 'cup 5 cm di atas objek -> TIDAK menghisap')

sys.exit(0 if ok else 1)
