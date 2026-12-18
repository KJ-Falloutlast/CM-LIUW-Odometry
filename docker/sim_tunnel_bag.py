#!/usr/bin/env python3
"""Write a synthetic coal-mine-tunnel bag for CM-LIUW-Odometry.

The paper's own bag is only on Baidu Netdisk, so this script simulates the
same sensor suite in a long, feature-poor, box-shaped tunnel:

  /lidar_points  sensor_msgs/PointCloud2  32-ring spinning LiDAR, 10 Hz, per-point time
  /imu/data      sensor_msgs/Imu          200 Hz, white noise + constant biases
  /odom_wheel    nav_msgs/Odometry        50 Hz forward speed of the wheel frame
  /uwb/NDB       common_msgs/UWB_FullNeighborDatabase  10 Hz ranges to 4 anchors,
                 published only while >= 3 anchors are within UWB range

Ground truth (IMU frame in world = anchor frame) is saved as a TUM file.
Usage: sim_tunnel_bag.py <out_dir>
"""
import os
import sys

import numpy as np
import rosbag
import rospy
from common_msgs.msg import UWB_FullNeighborDatabase, UWB_FullNeighborDatabaseEntry
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField

RNG = np.random.default_rng(2025)
T0 = 1700000000.0           # bag start time (s)
G = 9.81

# Tunnel geometry (world frame, metres)
HALF_WIDTH = 2.2
FLOOR_Z = -1.0
CEIL_Z = 2.6
X_START_WALL = -8.0
X_END_WALL = 400.0
LIDAR_MAX_RANGE = 40.0

# Motion
STILL = 3.0                 # s of standstill for IMU initialisation
ACCEL_T = 2.0
V_CRUISE = 1.5              # m/s
LENGTH = 120.0              # m travelled along the tunnel
WEAVE_A, WEAVE_L = 0.4, 40.0

# Extrinsics (IMU = body frame); must match docker/synthetic_tunnel.yaml
T_WHEEL = np.array([-0.2, 0.0, -0.5])
T_UWB = np.array([0.1, -0.1, 0.1])
ANCHORS = {100: (-2.0, 2.0, 2.3), 101: (-2.0, -2.0, 0.0),
           102: (30.0, 2.0, 0.0), 103: (30.0, -2.0, 2.3)}
UWB_RANGE = 38.0

# Sensor noise
ACC_STD, GYR_STD = 0.02, 0.002
ACC_BIAS = np.array([0.02, -0.015, 0.01])
GYR_BIAS = np.array([0.0008, -0.0005, 0.0006])
WHEEL_STD = 0.02
UWB_STD = 0.05
LIDAR_STD = 0.02
N_RINGS, N_COLS = 32, 600
ELEV = np.deg2rad(np.linspace(-25.0, 15.0, N_RINGS))


def ground_truth(dt=0.001):
    """Return t, position, yaw sampled at 1 kHz."""
    t_cruise = (LENGTH - 0.5 * V_CRUISE * ACCEL_T) / V_CRUISE
    t_end = STILL + ACCEL_T + t_cruise + 2.0
    t = np.arange(0.0, t_end, dt)
    tau = np.clip((t - STILL) / ACCEL_T, 0.0, 1.0)
    # smooth (cosine) speed ramp, cruise, then hold
    v = V_CRUISE * 0.5 * (1.0 - np.cos(np.pi * tau))
    v[t > STILL + ACCEL_T + t_cruise] = 0.0
    x = np.cumsum(v) * dt
    k = 2.0 * np.pi / WEAVE_L
    # weave starts at 0 with zero slope (sin^2 envelope on the first wavelength)
    y = WEAVE_A * np.sin(k * x) ** 2 * np.sign(np.sin(k * x / 2.0))
    pos = np.stack([x, y, np.zeros_like(x)], axis=1)
    vel = np.gradient(pos, dt, axis=0)
    speed = np.linalg.norm(vel[:, :2], axis=1)
    yaw = np.where(speed > 1e-4, np.arctan2(vel[:, 1], np.maximum(vel[:, 0], 1e-9)), 0.0)
    yaw = np.unwrap(yaw)
    return t, pos, vel, yaw


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def stamp(t):
    return rospy.Time.from_sec(T0 + t)


def raycast(origin, dirs):
    """Distance from origin along unit dirs (N,3) to the tunnel box."""
    best = np.full(dirs.shape[0], np.inf)
    planes = [(1, HALF_WIDTH), (1, -HALF_WIDTH), (2, FLOOR_Z), (2, CEIL_Z),
              (0, X_START_WALL), (0, X_END_WALL)]
    with np.errstate(divide="ignore", invalid="ignore"):
        for axis, val in planes:
            d = (val - origin[axis]) / dirs[:, axis]
            d[~np.isfinite(d) | (d <= 0)] = np.inf
            best = np.minimum(best, d)
    return best


def make_cloud(t_scan, t, pos, yaw):
    az = -np.pi + 2.0 * np.pi * np.arange(N_COLS) / N_COLS
    col_t = 0.1 * np.arange(N_COLS) / N_COLS
    idx = np.clip(np.searchsorted(t, t_scan + col_t), 0, len(t) - 1)
    ce, se = np.cos(ELEV), np.sin(ELEV)
    rows = []
    for j in range(N_COLS):
        d_body = np.stack([ce * np.cos(az[j]), ce * np.sin(az[j]), se], axis=1)
        d_world = d_body @ rotz(yaw[idx[j]]).T
        r = raycast(pos[idx[j]], d_world)
        r = r + RNG.normal(0.0, LIDAR_STD, r.shape)
        ok = r < LIDAR_MAX_RANGE
        p = d_body[ok] * r[ok, None]
        rec = np.zeros(ok.sum(), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                         ("intensity", "<f4"), ("time", "<f4"),
                                         ("ring", "<u2"), ("pad", "<u2")])
        rec["x"], rec["y"], rec["z"] = p[:, 0], p[:, 1], p[:, 2]
        rec["intensity"] = 50.0
        rec["time"] = col_t[j]
        rec["ring"] = np.arange(N_RINGS)[ok]
        rows.append(rec)
    data = np.concatenate(rows)
    msg = PointCloud2()
    msg.header.stamp = stamp(t_scan)
    msg.header.frame_id = "lidar"
    msg.height, msg.width = 1, data.shape[0]
    msg.fields = [PointField("x", 0, PointField.FLOAT32, 1),
                  PointField("y", 4, PointField.FLOAT32, 1),
                  PointField("z", 8, PointField.FLOAT32, 1),
                  PointField("intensity", 12, PointField.FLOAT32, 1),
                  PointField("time", 16, PointField.FLOAT32, 1),
                  PointField("ring", 20, PointField.UINT16, 1)]
    msg.is_bigendian = False
    msg.point_step = 24
    msg.row_step = 24 * data.shape[0]
    msg.is_dense = True
    msg.data = data.tobytes()
    return msg


def main():
    out_dir = sys.argv[1]
    os.makedirs(out_dir, exist_ok=True)
    t, pos, vel, yaw = ground_truth()
    dt = t[1] - t[0]
    acc = np.gradient(vel, dt, axis=0)
    yaw_rate = np.gradient(yaw, dt)
    n_uwb = n_scan = 0
    uwb_last_x = None

    with rosbag.Bag(os.path.join(out_dir, "tunnel.bag"), "w") as bag:
        # IMU, 200 Hz
        for i in range(0, len(t), 5):
            r = rotz(yaw[i])
            f = r.T @ (acc[i] + np.array([0.0, 0.0, G]))
            w = np.array([0.0, 0.0, yaw_rate[i]])
            m = Imu()
            m.header.stamp = stamp(t[i])
            m.header.frame_id = "imu"
            m.orientation.w = 1.0
            fa = f + ACC_BIAS + RNG.normal(0.0, ACC_STD, 3)
            wg = w + GYR_BIAS + RNG.normal(0.0, GYR_STD, 3)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = fa
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = wg
            bag.write("/imu/data", m, m.header.stamp)
        # wheel, 50 Hz: forward velocity of the wheel frame, R^T v + w x t_wheel
        for i in range(0, len(t), 20):
            v_body = rotz(yaw[i]).T @ vel[i] + np.cross([0.0, 0.0, yaw_rate[i]], T_WHEEL)
            m = Odometry()
            m.header.stamp = stamp(t[i])
            m.header.frame_id = "odom"
            m.child_frame_id = "base_link"
            m.twist.twist.linear.x = v_body[0] + RNG.normal(0.0, WHEEL_STD)
            bag.write("/odom_wheel", m, m.header.stamp)
        # UWB, 10 Hz
        for i in range(0, len(t), 100):
            tag = pos[i] + rotz(yaw[i]) @ T_UWB
            entries = []
            for aid, apos in ANCHORS.items():
                rng = np.linalg.norm(tag - np.array(apos))
                if rng > UWB_RANGE:
                    continue
                e = UWB_FullNeighborDatabaseEntry()
                e.header.stamp = stamp(t[i])
                e.nodeId = aid
                e.rangeMm = int(round((rng + RNG.normal(0.0, UWB_STD)) * 1000.0))
                e.rangeErrorEstimate = 100
                entries.append(e)
            if len(entries) < 3:
                continue
            m = UWB_FullNeighborDatabase()
            m.header.stamp = stamp(t[i])
            m.nodeId = 104
            m.numNeighborEntries = len(entries)
            m.neighbors = entries
            bag.write("/uwb/NDB", m, m.header.stamp)
            n_uwb += 1
            uwb_last_x = pos[i][0]
        # LiDAR, 10 Hz
        for ts in np.arange(0.0, t[-1] - 0.15, 0.1):
            cloud = make_cloud(ts, t, pos, yaw)
            bag.write("/lidar_points", cloud, cloud.header.stamp)
            n_scan += 1

    with open(os.path.join(out_dir, "ground_truth.tum"), "w") as fh:
        for i in range(0, len(t), 10):
            q_z, q_w = np.sin(yaw[i] / 2.0), np.cos(yaw[i] / 2.0)
            fh.write("%.6f %.6f %.6f %.6f 0 0 %.9f %.9f\n"
                     % (T0 + t[i], pos[i, 0], pos[i, 1], pos[i, 2], q_z, q_w))
    with open(os.path.join(out_dir, "uwb_coverage.txt"), "w") as fh:
        fh.write("%.3f\n" % uwb_last_x)
    print("[sim] duration %.1f s, path %.1f m, %d scans, %d UWB msgs (coverage until x=%.1f m)"
          % (t[-1], np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1)), n_scan, n_uwb, uwb_last_x))


if __name__ == "__main__":
    main()
