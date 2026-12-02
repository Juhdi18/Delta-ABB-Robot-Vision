"""Logika murni (tanpa rclpy/Gazebo) utk pick & place + gripper vakum -- agar bisa diuji offline (tools/selfcheck.py).

Dipakai oleh:
  * delta_pick_place.py  (state machine gerak)
  * vacuum_gripper.py    (pemilihan objek dalam jangkauan cup)
Semua posisi 'tip' = ujung cup hisap di frame world [m].
"""
import numpy as np
import yaml


def load_scene(path):
    with open(path) as fh:
        sc = yaml.safe_load(fh)
    if len(sc['objects']) < len(sc['place_slots']):
        raise ValueError('jumlah objects lebih sedikit dari place_slots di pick_place.yaml')
    return sc


def tip_home(kin, scene):
    """Posisi world ujung cup saat platform di home (offset 0)."""
    z = scene['base_z'] + kin.home[2] + kin.m['tool0_offset_m'] - scene['vacuum']['cup_length']
    return np.array([0.0, 0.0, float(z)])


def object_rest_xyz(scene, obj):
    """Pusat objek saat diam di atas meja."""
    return np.array([obj['xy'][0], obj['xy'][1], scene['table']['size'][2] + obj['size'][2] / 2.0])


def minjerk(tau):
    tau = min(1.0, max(0.0, tau))
    return 10 * tau**3 - 15 * tau**4 + 6 * tau**5


def pick_candidate(tip, poses, scene):
    """Nama objek yg sisi atasnya dalam jangkauan cup (terdekat), atau None.
    poses: {nama: (x, y, z_pusat)} di frame world."""
    v = scene['vacuum']
    best, best_d = None, 1e9
    for o in scene['objects']:
        p = poses.get(o['name'])
        if p is None:
            continue
        top = p[2] + o['size'][2] / 2.0
        dxy = float(np.hypot(tip[0] - p[0], tip[1] - p[1]))
        dz = float(tip[2] - top)
        if dxy <= v['attach_max_xy'] and abs(dz) <= v['attach_max_z']:
            d = float(np.hypot(dxy, dz))
            if d < best_d:
                best, best_d = o['name'], d
    return best


# --------------------------------------------------------------------------- rencana gerak
def _move(name, to, speed, obj=None, phase=None):
    return dict(type='move', name=name, to=np.asarray(to, float), speed=speed, obj=obj, phase=phase)


def _vac(name, on, obj=None, phase=None):
    return dict(type='vac', name=name, on=on, obj=obj, phase=phase)


def build_steps(scene, kin, reverse=False):
    """reverse=False: ambil dari 'objects.xy' -> taruh di 'place_slots'; reverse=True: sebaliknya (utk mode loop)."""
    th = tip_home(kin, scene)
    safe = scene['motion']['safe_tip_z']
    gap = scene['vacuum']['grasp_gap']
    table_top = scene['table']['size'][2]
    steps = []
    for o, slot in zip(scene['objects'], scene['place_slots']):
        n, h = o['name'], o['size'][2]
        (px, py), (qx, qy) = (slot, o['xy']) if reverse else (o['xy'], slot)
        grasp_z = table_top + h + gap            # ujung cup tepat di atas sisi atas objek
        place_z = table_top + h + gap            # objek terbawa (selisih gap) -> alasnya tepat menyentuh meja
        steps += [
            _move(n + ':above_pick', [px, py, safe], 'fast', n, 'pick'),
            _move(n + ':descend_pick', [px, py, grasp_z], 'slow', n, 'pick'),
            _vac(n + ':vacuum_on', True, n, 'pick'),
            _move(n + ':lift', [px, py, safe], 'slow', n, 'pick'),
            _move(n + ':above_place', [qx, qy, safe], 'fast', n, 'carry'),
            _move(n + ':descend_place', [qx, qy, place_z], 'slow', n, 'carry'),
            _vac(n + ':vacuum_off', False, n, 'carry'),
            _move(n + ':retreat', [qx, qy, safe], 'slow', n, 'carry'),
        ]
    steps.append(_move('home', th, 'fast'))
    return steps, th


def move_duration(p0, p1, speed_name, scene):
    m = scene['motion']
    v = m['v_fast'] if speed_name == 'fast' else m['v_slow']
    return max(m['min_move_time'], float(np.linalg.norm(np.asarray(p1) - np.asarray(p0))) / v)


class Sequencer:
    """State machine bergantung-waktu. update(now, grasped) -> (tip_target, vacuum_cmd, done)."""

    def __init__(self, steps, start_tip, scene):
        self.steps, self.scene = steps, scene
        self.pos = np.asarray(start_tip, float).copy()
        self.idx = -1
        self.t0 = 0.0
        self.p0 = self.pos.copy()
        self.T = 0.0
        self.vac = False
        self.failed = []          # objek yg gagal dihisap
        self.log = []             # (now, pesan)
        self.done = False
        self._wait_start = None

    # -- helpers
    def _begin(self, now):
        self.idx += 1
        while self.idx < len(self.steps) and self._skipped(self.steps[self.idx]):
            self.idx += 1
        if self.idx >= len(self.steps):
            self.done = True
            return
        s = self.steps[self.idx]
        self.t0, self.p0, self._wait_start = now, self.pos.copy(), None
        if s['type'] == 'move':
            self.T = move_duration(self.p0, s['to'], s['speed'], self.scene)
        else:
            self.vac = s['on']
        self.log.append((now, s['name']))

    def _skipped(self, s):
        return s['obj'] in self.failed and s['phase'] == 'carry'

    def update(self, now, grasped):
        if self.done:
            return self.pos, self.vac, True
        if self.idx < 0:
            self._begin(now)
            if self.done:
                return self.pos, self.vac, True
        s = self.steps[self.idx]
        m = self.scene['motion']
        if s['type'] == 'move':
            tau = (now - self.t0) / self.T
            self.pos = self.p0 + (s['to'] - self.p0) * minjerk(tau)
            if tau >= 1.0:
                self.pos = s['to'].copy()
                self._begin(now)
        else:
            el = now - self.t0
            if s['on']:
                if grasped and el >= m['settle_time']:
                    self._begin(now)
                elif el >= m['grasp_timeout']:
                    self.failed.append(s['obj'])
                    self.vac = False
                    self.log.append((now, s['obj'] + ': GAGAL menghisap, objek dilewati'))
                    self._begin(now)
            elif el >= m['settle_time']:
                self._begin(now)
        return self.pos, self.vac, self.done


def validate_steps(steps, start_tip, th, cb, samples=25):
    """Cek semua titik lintasan: IK harus ada & tanpa klem. Return daftar masalah (kosong = OK)."""
    bad = []
    p0 = np.asarray(start_tip, float)
    for s in steps:
        if s['type'] != 'move':
            continue
        for k in range(samples + 1):
            p = p0 + (s['to'] - p0) * (k / samples)
            cmd, clamped = cb.build(p - th, 0.0)
            if cmd is None or clamped:
                bad.append('%s @ tip=%s %s' % (s['name'], np.round(p, 3).tolist(),
                                              'di luar workspace' if cmd is None else 'klem ' + str(clamped)))
                break
        p0 = s['to']
    return bad
