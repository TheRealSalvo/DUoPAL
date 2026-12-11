#!/usr/bin/env python3
"""Search arm configurations that minimise the worst joint-torque utilisation when carrying the panel."""
import argparse
import json
import math
import xml.etree.ElementTree as ET

import numpy as np
import PyKDL as kdl
from duopal_description.urdf_tools import render_tiago

ROOT = 'torso_lift_link'
TIP = 'gripper_grasping_frame'
FINGERS = ('gripper_left_finger_link', 'gripper_right_finger_link')
TORSO_Z = 0.888
G = 9.81
READY = [0.3, 0.2, -1.0, 1.2, 0.0, 0.6, 0.0]


def vec(text):
    return [float(x) for x in text.split()]


def _rpy(r, p, y):
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def origin(el):
    o = el.find('origin')
    if o is None:
        return np.zeros(3), np.eye(3)
    xyz = vec(o.get('xyz', '0 0 0'))
    rpy = vec(o.get('rpy', '0 0 0'))
    return np.array(xyz), _rpy(*rpy)


def to_frame(p, r):
    return kdl.Frame(kdl.Rotation(*r.flatten().tolist()), kdl.Vector(*p))


def inertia(link, extra=None):
    inert = link.find('inertial')
    if inert is None:
        return kdl.RigidBodyInertia()
    p, r = origin(inert)
    m = float(inert.find('mass').get('value'))
    i = inert.find('inertia')
    t = np.array([[float(i.get('ixx')), float(i.get('ixy', 0)), float(i.get('ixz', 0))],
                  [float(i.get('ixy', 0)), float(i.get('iyy')), float(i.get('iyz', 0))],
                  [float(i.get('ixz', 0)), float(i.get('iyz', 0)), float(i.get('izz'))]])
    t = r @ t @ r.T
    return kdl.RigidBodyInertia(m, kdl.Vector(*p), kdl.RotationalInertia(
        t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]))


class Arm:
    def __init__(self):
        root = ET.fromstring(render_tiago('tiago_1', arm_cmd='effort'))
        links = {l.get('name'): l for l in root.findall('link')}
        joints = {j.find('child').get('link'): j for j in root.findall('joint')}
        names = []
        cur = TIP
        while cur != ROOT:
            names.append(cur)
            cur = joints[cur].find('parent').get('link')
        names.reverse()
        tip_inertia = inertia(links[TIP])
        gl_to_tip = None
        for n in names:
            if n == TIP:
                gl_to_tip = to_frame(*origin(joints[n]))
        for f in FINGERS:
            fj = joints[f]
            to_gl = to_frame(*origin(fj))
            tip_inertia = tip_inertia + gl_to_tip.Inverse() * to_gl * inertia(links[f])
        self.chain = kdl.Chain()
        self.names, self.lower, self.upper, self.effort = [], [], [], []
        for n in names:
            j = joints[n]
            p, r = origin(j)
            frame = to_frame(p, r)
            inert = tip_inertia if n == TIP else inertia(links[n])
            if j.get('type') in ('revolute', 'continuous'):
                axis = r @ np.array(vec(j.find('axis').get('xyz')))
                joint = kdl.Joint(n, kdl.Vector(*p), kdl.Vector(*axis), kdl.Joint.RotAxis)
                lim = j.find('limit')
                self.names.append(j.get('name'))
                self.lower.append(float(lim.get('lower')))
                self.upper.append(float(lim.get('upper')))
                self.effort.append(float(lim.get('effort')))
            else:
                joint = kdl.Joint(n, kdl.Joint.Fixed)
            self.chain.addSegment(kdl.Segment(n, joint, frame, inert))
        self.n = len(self.names)
        self.lower, self.upper, self.effort = map(np.array, (self.lower, self.upper, self.effort))
        self.fk = kdl.ChainFkSolverPos_recursive(self.chain)
        self.jac = kdl.ChainJntToJacSolver(self.chain)
        self.dyn = kdl.ChainDynParam(self.chain, kdl.Vector(0, 0, -G))

    def _q(self, q):
        a = kdl.JntArray(self.n)
        for i, v in enumerate(q):
            a[i] = float(v)
        return a

    def pose(self, q):
        f = kdl.Frame()
        self.fk.JntToCart(self._q(q), f)
        return (np.array([f.p[0], f.p[1], f.p[2]]),
                np.array([[f.M[i, j] for j in range(3)] for i in range(3)]))

    def jacobian(self, q):
        j = kdl.Jacobian(self.n)
        self.jac.JntToJac(self._q(q), j)
        return np.array([[j[r, c] for c in range(self.n)] for r in range(6)])

    def gravity(self, q):
        g = kdl.JntArray(self.n)
        self.dyn.JntToGravity(self._q(q), g)
        return np.array([g[i] for i in range(self.n)])

    def torques(self, q, wrench):
        return self.gravity(q) - self.jacobian(q).T @ wrench

    def ik(self, p_des, r_des, seed, iters=150):
        q = np.array(seed, dtype=float)
        for _ in range(iters):
            p, r = self.pose(q)
            e_p = p_des - p
            e_r = 0.5 * (np.cross(r[:, 0], r_des[:, 0]) + np.cross(r[:, 1], r_des[:, 1])
                         + np.cross(r[:, 2], r_des[:, 2]))
            e = np.concatenate([e_p, e_r])
            if np.linalg.norm(e_p) < 1e-3 and np.linalg.norm(e_r) < 2e-3:
                return q
            j = self.jacobian(q)
            dq = j.T @ np.linalg.solve(j @ j.T + 1e-3 * np.eye(6), e)
            q = np.clip(q + dq, self.lower, self.upper)
        return None


def tip_rotation(approach, flip):
    z_gl = -approach
    x_gl = np.array([0.0, 0.0, -1.0 if flip else 1.0])
    y_gl = np.cross(z_gl, x_gl)
    r_gl = np.column_stack([x_gl, y_gl, z_gl])
    return r_gl @ _rpy(-1.5708, 1.5708, 0.0)


def load_cases(approach, force, moment):
    axis = np.cross([0.0, 0.0, 1.0], approach)
    return [np.concatenate([[0.0, 0.0, -force], s * moment * axis]) for s in (1.0, -1.0)]


def score(arm, q, approach, force, moment):
    best = None
    for w in load_cases(approach, force, moment):
        tau = arm.torques(q, w)
        s = float(np.max(np.abs(tau) / arm.effort))
        if best is None or s > best[0]:
            best = (s, tau)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--force', type=float, default=4.9)
    ap.add_argument('--moment', type=float, default=0.82)
    ap.add_argument('--seeds', type=int, default=12)
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    arm = Arm()
    rng = np.random.default_rng(0)
    p0, r0 = arm.pose(READY)
    ready_approach = r0[:, 0].copy()
    ready_approach[2] = 0.0
    ready_approach /= np.linalg.norm(ready_approach)
    s0, tau0 = score(arm, READY, ready_approach, args.force, args.moment)
    ready = {'q': READY, 'tip_torso_frame': p0.round(3).tolist(),
             'tip_height_world': round(float(p0[2] + TORSO_Z), 3),
             'score': round(s0, 4), 'tau': tau0.round(3).tolist()}

    results = []
    for x in np.arange(0.35, 0.951, 0.1):
        for y in (-0.3, -0.15, 0.0, 0.15, 0.3):
            for zw in (0.75, 0.80, 0.85):
                for psi in (-30.0, 0.0, 30.0):
                    a = np.array([math.cos(math.radians(psi)), math.sin(math.radians(psi)), 0.0])
                    for flip in (0, 1):
                        r_des = tip_rotation(a, flip)
                        p_des = np.array([x, y, zw - TORSO_Z])
                        best = None
                        for k in range(args.seeds):
                            seed = (np.array(READY) + rng.normal(0, 0.3, 7) if k < args.seeds // 2
                                    else rng.uniform(arm.lower, arm.upper))
                            q = arm.ik(p_des, r_des, np.clip(seed, arm.lower, arm.upper))
                            if q is None:
                                continue
                            s, tau = score(arm, q, a, args.force, args.moment)
                            if best is None or s < best[0]:
                                best = (s, q, tau)
                        if best:
                            results.append({'score': best[0], 'q': best[1], 'tau': best[2],
                                            'tip': p_des, 'psi_deg': psi, 'flip': flip})
    results.sort(key=lambda r: r['score'])
    top = []
    for r in results:
        if all(np.max(np.abs(r['q'] - t['q'])) > 0.3 for t in top):
            top.append(r)
        if len(top) == 5:
            break
    out = {'n_reachable_targets': len(results), 'ready_pose': ready, 'best': []}
    for r in top:
        out['best'].append({
            'score': round(r['score'], 4), 'q': r['q'].round(4).tolist(),
            'tau_Nm': r['tau'].round(3).tolist(),
            'tau_over_limit': (np.abs(r['tau']) / arm.effort).round(3).tolist(),
            'tip_torso_frame': r['tip'].round(3).tolist(), 'approach_yaw_deg': r['psi_deg'],
            'fingers_flipped': r['flip']})
    out['effort_limits'] = arm.effort.tolist()
    out['proposal'] = out['best'][0] if out['best'] else None
    text = json.dumps(out, indent=1)
    print(text)
    if args.out:
        with open(args.out, 'w') as f:
            f.write(text)


if __name__ == '__main__':
    main()
