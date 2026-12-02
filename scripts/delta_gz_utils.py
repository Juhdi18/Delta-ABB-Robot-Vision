"""Logika murni (tanpa rclpy) utk commander Gazebo -- agar bisa diuji tanpa ROS."""
import xml.etree.ElementTree as ET
import numpy as np
import yaml


def load_controller_joints(yaml_path, controller='delta_position_controller'):
    """Urutan joint EXACT seperti di controller YAML (urutan array Float64MultiArray)."""
    cfg = yaml.safe_load(open(yaml_path))
    return list(cfg[controller]['ros__parameters']['joints'])


def load_joint_limits(urdf_path):
    """{joint: (lower, upper)} dari URDF RViz (continuous -> tidak ada entri)."""
    lim = {}
    for j in ET.parse(urdf_path).getroot().findall('joint'):
        l = j.find('limit')
        if l is not None and l.get('lower') is not None:
            lim[j.get('name')] = (float(l.get('lower')), float(l.get('upper')))
    return lim


class CommandBuilder:
    """offset dari home [m] + sudut tool -> array posisi semua joint (urut controller)."""

    def __init__(self, kin, joints, limits):
        self.kin, self.joints, self.limits = kin, joints, limits
        self.home = np.asarray(kin.home, float)
        missing = set(joints) - set(kin.ik(self.home).keys())
        if missing:
            raise ValueError('joint di controller tidak ada di solver IK: %s' % sorted(missing))

    def home_command(self):
        return [0.0] * len(self.joints)

    def build(self, offset, tool_angle):
        """return (array, daftar_joint_yg_diklem) ; array=None bila di luar workspace IK."""
        q = self.kin.ik(self.home + np.asarray(offset, float), tool_angle=tool_angle)
        if q is None:
            return None, []
        out, clamped = [], []
        for n in self.joints:
            v = float(q[n])
            if n in self.limits:
                lo, hi = self.limits[n]
                if v < lo or v > hi:
                    v = min(max(v, lo), hi)
                    clamped.append(n)
            out.append(v)
        return out, clamped
