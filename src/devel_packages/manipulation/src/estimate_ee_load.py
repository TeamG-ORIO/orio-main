#!/usr/bin/env python3
"""Estimate the real end-effector load (mass + centre of mass) of a Franka arm from its own
external-wrench estimate, so Desk's End-Effector settings can be corrected before guide mode.

    measure [--robot 1] [--note TEXT]    average the wrench for 3 s at the current pose, store it
    wrist DJ5 DJ6 DJ7 [--robot 1]        slow, stiff, wrist-only move (degrees, relative)
    fit [--robot 1]                      fit mass and centre of mass from the stored poses
    clear [--robot 1]                    start over

Why it works: the arm's model includes the load Desk is set to (m_ee at F_x_Cee). When the arm
holds still under its normal stiff control, the estimated external wrench O_F_ext_hat_K is the
gravity of whatever the model gets wrong. Sign: on arm 1 (2026-11-20) this interface reports it
with the opposite sign to the libfranka docs; checked by changing Desk's mass from 0.73 to
0.2 kg, which moved F_z from -6.3 N to 0.0 N. So
    force:   F_z = +(m - m_ee) g                     -> mass from any single pose
    torque:  tau = -[(r_true m - r_model m_ee) x (0, 0, -g)]   (r from the K frame to the CoM)
The torque only sees the CoM across gravity, so the component along the tool needs poses with
the tool tilted (`wrist`). Results are in the flange frame, which is what Desk asks for.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(HERE))))
G = 9.81


def store_path(robot):
    d = os.path.join(ROOT, "logging", "calib", "load")
    os.makedirs(d, exist_ok=True)
    return os.path.join(d, f"arm{robot}_poses.json")


def colmajor(a):
    return np.asarray(a, dtype=float).reshape(4, 4).T


def read_state(robot, seconds=3.0):
    import rospy
    from franka_interface_msgs.msg import RobotState
    if not rospy.core.is_initialized():
        rospy.init_node("estimate_ee_load", anonymous=True, disable_signals=True)
    msgs = []
    sub = rospy.Subscriber(f"/robot_state_publisher_node_{robot}/robot_state", RobotState,
                           lambda m: msgs.append(m), queue_size=200)
    time.sleep(seconds)
    sub.unregister()
    if len(msgs) < 20:
        sys.exit(f"only {len(msgs)} robot_state messages in {seconds} s: is franka-interface running?")
    times = [m.robot_time for m in msgs]
    if max(times) - min(times) < 0.5 * seconds:
        sys.exit("robot_time is not advancing: the state is stale (franka-interface stuck?)")
    last = msgs[-1]
    W = np.array([m.O_F_ext_hat_K for m in msgs])
    q = np.array([m.q for m in msgs])
    if np.ptp(q, axis=0).max() > np.radians(0.2):
        sys.exit("the arm moved during the measurement: hold it still and measure again")
    return {
        "wrench": W.mean(0).tolist(), "wrench_std": W.std(0).tolist(), "n": len(msgs),
        "q": q.mean(0).tolist(),
        "O_T_EE": colmajor(last.O_T_EE).tolist(), "F_T_EE": colmajor(last.F_T_EE).tolist(),
        "EE_T_K": colmajor(last.EE_T_K).tolist(),
        "m_ee": last.m_ee, "F_x_Cee": list(last.F_x_Cee), "m_load": last.m_load,
        "robot_mode": last.robot_mode,
    }


def cmd_measure(a):
    s = read_state(a.robot)
    s["note"] = a.note
    path = store_path(a.robot)
    poses = json.load(open(path)) if os.path.exists(path) else []
    poses.append(s)
    json.dump(poses, open(path, "w"), indent=1)
    F = s["wrench"]
    tool_z = np.array(s["O_T_EE"])[:3, 2]
    tilt = np.degrees(np.arccos(abs(tool_z[2])))
    print(f"pose {len(poses)}: tool tilt {tilt:.0f} deg from vertical, {s['n']} samples")
    print(f"  wrench F [{F[0]:+.2f} {F[1]:+.2f} {F[2]:+.2f}] N  T [{F[3]:+.3f} {F[4]:+.3f} {F[5]:+.3f}] Nm"
          f"  (noise {np.max(s['wrench_std'][:3]):.2f} N)")
    print(f"  Desk load now: {s['m_ee']:.3f} kg at {np.round(s['F_x_Cee'], 3).tolist()} m;"
          f"  this pose says real mass ~ {s['m_ee'] + F[2] / G:.3f} kg")


def cmd_wrist(a):
    sys.path.append(os.path.join(ROOT, "src", "git_packages", "frankapy"))
    from frankapy import FrankaArm
    fa = FrankaArm(robot_num=a.robot, with_gripper=False, old_gripper=False)
    q0 = fa.get_joints()
    q1 = q0.copy()
    q1[4] += np.radians(a.dj5)
    q1[5] += np.radians(a.dj6)
    q1[6] += np.radians(a.dj7)
    print(f"wrist move J5 {a.dj5:+.0f}  J6 {a.dj6:+.0f}  J7 {a.dj7:+.0f} deg over {a.duration:.0f} s")
    fa.goto_joints(q1, duration=a.duration, ignore_virtual_walls=False)
    time.sleep(1.0)
    print("done; joints now", np.round(np.degrees(fa.get_joints()), 1).tolist())


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def cmd_fit(a):
    poses = json.load(open(store_path(a.robot)))
    g = np.array([0, 0, -G])
    m_ee = poses[0]["m_ee"]
    c_ee = np.array(poses[0]["F_x_Cee"])
    ms = [p["m_ee"] + p["wrench"][2] / G for p in poses]
    m = float(np.mean(ms))
    # torque: tau = (R_F s + m (p_F - p_K)) x g  -  m_ee (R_F c_ee + p_F - p_K) x g,  s = m * c
    A, b = [], []
    for p in poses:
        O_T_EE, F_T_EE, EE_T_K = (np.array(p[k]) for k in ("O_T_EE", "F_T_EE", "EE_T_K"))
        O_T_F = O_T_EE @ np.linalg.inv(F_T_EE)
        O_T_K = O_T_EE @ EE_T_K
        RF, pF, pK = O_T_F[:3, :3], O_T_F[:3, 3], O_T_K[:3, 3]
        tau = -np.array(p["wrench"][3:])          # reported with the opposite sign (see top)
        known = m * np.cross(pF - pK, g) - m_ee * np.cross(RF @ c_ee + pF - pK, g)
        A.append(-skew(g) @ RF)          # (R_F s) x g = -g x (R_F s) = -skew(g) R_F s
        b.append(tau - known)
    A, b = np.vstack(A), np.concatenate(b)
    s, *_ = np.linalg.lstsq(A, b, rcond=None)
    sv = np.linalg.svd(A, compute_uv=False)
    c = s / m
    res = A @ s - b
    tilts = [np.degrees(np.arccos(abs(np.array(p["O_T_EE"])[2, 2]))) for p in poses]
    print(f"{len(poses)} poses, tool tilts {np.round(tilts, 0).tolist()} deg")
    print(f"mass per pose: {np.round(ms, 3).tolist()} kg")
    print(f"\nREAL LOAD  mass {m:.3f} kg (spread {np.ptp(ms):.3f})")
    if sv.min() < 0.05 * sv.max():
        print(f"centre of mass: along-tool part not observable yet (need tilted poses); "
              f"best guess {np.round(c, 3).tolist()} m")
    else:
        print(f"centre of mass (flange frame): [{c[0]:+.3f}, {c[1]:+.3f}, {c[2]:+.3f}] m  "
              f"(torque fit residual {np.sqrt(np.mean(res ** 2)):.3f} Nm)")
    print(f"Desk now:   mass {m_ee:.3f} kg, centre of mass {np.round(c_ee, 3).tolist()} m")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("measure", "fit", "clear", "wrist"):
        p = sub.add_parser(name)
        p.add_argument("--robot", type=int, default=1)
        if name == "measure":
            p.add_argument("--note", default="")
        if name == "wrist":
            p.add_argument("dj5", type=float)
            p.add_argument("dj6", type=float)
            p.add_argument("dj7", type=float)
            p.add_argument("--duration", type=float, default=6.0)
    a = ap.parse_args()
    if a.cmd == "clear":
        if os.path.exists(store_path(a.robot)):
            os.remove(store_path(a.robot))
        print("cleared")
        return
    {"measure": cmd_measure, "fit": cmd_fit, "wrist": cmd_wrist}[a.cmd](a)


if __name__ == "__main__":
    main()
