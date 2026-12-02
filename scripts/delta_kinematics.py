#!/usr/bin/env python3
"""
Solver kinematika IRB 390 untuk URDF irb390.urdf (kinematic-only, loop dipotong).

Input : posisi platform ABSOLUT di frame base_link [m] (z negatif = di bawah base) + sudut tool.
Output: dict {nama_joint: nilai} untuk SEMUA joint (aktif + pasif + virtual), siap
        dimasukkan ke sensor_msgs/JointState.

Semua parameter dibaca dari manifest.json, jadi otomatis ikut --scale.
"""
import json, os
import numpy as np


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def unit(v):
    return v / np.linalg.norm(v)


class DeltaIRB390:
    def __init__(self, manifest_path=None):
        manifest_path = manifest_path or os.path.join(os.path.dirname(__file__), 'manifest.json')
        m = json.load(open(manifest_path))
        self.m = m
        self.R = m['shoulder_radius_m']
        self.rf = m['upper_arm_m']
        self.re = m['lower_arm_m']
        self.b = m['rod_half_spacing_m']
        self.r = m['platform_radius_m']
        self.th0 = np.radians(m['theta0_deg'])
        self.phi = np.radians(m['arm_azimuth_deg'])
        self.home = np.array(m['home_platform_xyz_m'])
        self.shafts = {int(k[-1]): dict(B=np.array(v['B_m']), off=np.array(v['P_offset_from_platform_m']), L0=v['L0_m'])
                       for k, v in m['shaft'].items()}
        # orientasi frame nol (relatif ke frame lengan / base) -- sama dgn yg dipakai split_glb.py
        self.rod_zero = {}
        for k in (1, 2, 3):
            u, t = self._ut(k)
            S = self.R * u
            Emid = S + self.rf * (np.cos(self.th0) * u + np.array([0, 0, -np.sin(self.th0)]))
            Pmid = self.home + self.r * u
            ez = unit(Pmid - Emid)
            ex = unit(t - np.dot(t, ez) * ez)
            ey = np.cross(ez, ex)
            R_world = np.c_[ex, ey, ez]
            self.rod_zero[k] = rot_z(self.phi[k - 1]).T @ R_world          # relatif ke upper_arm_k (nol)
        self.shaft_zero = {}
        for jx, sh in self.shafts.items():
            ez = unit(self.home + sh['off'] - sh['B'])
            ex = unit(np.cross([0, 1, 0], ez))
            ey = np.cross(ez, ex)
            self.shaft_zero[jx] = np.c_[ex, ey, ez]
            sh['L0_check'] = np.linalg.norm(self.home + sh['off'] - sh['B'])

    def _ut(self, k):
        p = self.phi[k - 1]
        return np.array([np.cos(p), np.sin(p), 0.0]), np.array([-np.sin(p), np.cos(p), 0.0])

    @staticmethod
    def _gimbal(d_local):
        """Rx(a)Ry(b) e_z = d  ->  (a, b)"""
        return np.arctan2(-d_local[1], d_local[2]), np.arcsin(np.clip(d_local[0], -1, 1)) 

    def ik(self, xyz, tool_angle=0.0, branch_near=None):
        """xyz = posisi platform absolut di base_link [m]. return dict joint->nilai, atau None bila di luar workspace."""
        C = np.asarray(xyz, float)
        out = {}
        for k in (1, 2, 3):
            u, t = self._ut(k)
            P = C + self.r * u                                         # titik tengah sambungan platform
            pu, pt, pz = P @ u - self.R, P @ t, P[2]
            A, B = -2 * self.rf * pu, 2 * self.rf * pz
            Cc = self.re ** 2 - pu ** 2 - pt ** 2 - pz ** 2 - self.rf ** 2
            n = np.hypot(A, B)
            if n == 0 or abs(Cc / n) > 1:
                return None
            base = np.arctan2(B, A)
            cands = [base + np.arccos(Cc / n), base - np.arccos(Cc / n)]
            th = min(cands, key=lambda x: abs(x - self.th0))            # cabang "siku keluar" terdekat home
            q = th - self.th0
            out[f'shoulder_{k}'] = q
            # arah batang di frame dunia
            E = self.R * u + self.rf * (np.cos(th) * u + np.array([0, 0, -np.sin(th)]))
            d_world = unit(P - E)
            R_arm = rot_z(self.phi[k - 1]) @ rot_y(q)
            d_local = (R_arm @ self.rod_zero[k]).T @ d_world
            a, b = self._gimbal(d_local)
            for side in 'pn':
                out[f'rod_{k}_{side}_a'], out[f'rod_{k}_{side}_b'] = a, b
        for jx, sh in self.shafts.items():
            v = C + sh['off'] - sh['B']
            a, b = self._gimbal(self.shaft_zero[jx].T @ unit(v))
            out[f'shaft{jx}_a'], out[f'shaft{jx}_b'] = a, b
            out[f'shaft{jx}_ext'] = np.linalg.norm(v) - sh['L0_check']
        d = C - self.home
        out['delta_x'], out['delta_y'], out['delta_z'] = d
        out['axis4_tool'] = float(tool_angle)
        return out
