#!/usr/bin/env python3
"""Synthetic 4D-radar odometry test for Radar4VoxMap.

Builds a static urban-like scene (irregular facades, poles, parked cars), drives a
vehicle along a curved, slightly hilly path at 10 Hz and simulates a 4D imaging radar
(VoD point format: x, y, z, v_r, v_r_compensated, RCS, time) with range/angle/Doppler
noise, RCS, moving objects and clutter. Each scan is published to the running
radar_4_vox_map_ros node, which is waited on synchronously (no dropped frames).
The estimated pose is compared with ground truth: ATE (RMSE), RPE over 100 m
(KITTI-style drift %), and yaw drift.
"""
import sys, time, math, os
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseStamped

rng = np.random.default_rng(7)
N_FRAMES = int(sys.argv[1]) if len(sys.argv) > 1 else 300
DT = 0.1
RAMP = float(os.environ.get('SYN_RAMP', '4.0')) or 1e-9

# ---------------- ground-truth trajectory ----------------
def trajectory(n):
    pos = np.zeros((n, 3)); yaw = np.zeros(n); vel = np.zeros((n, 3)); pitch = np.zeros(n)
    p = np.zeros(3); th = 0.0
    for k in range(n):
        t = k * DT
        v = (7.0 + 1.5 * math.sin(0.15 * t)) * min(1.0, t / RAMP)  # starts from rest
        w = min(1.0, t / RAMP) * 0.12 * math.sin(0.25 * t) + (0.25 if 12 < t < 18 else 0.0)  # includes a ~90 deg turn
        vz = min(1.0, t / RAMP) * 0.15 * math.sin(0.1 * t)
        pos[k] = p; yaw[k] = th
        vel[k] = [v * math.cos(th), v * math.sin(th), vz]
        pitch[k] = -math.atan2(vz, v)
        p = p + vel[k] * DT
        th += w * DT
    return pos, yaw, pitch, vel

def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def roty(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

pos, yaw, pitch, vel = trajectory(N_FRAMES)
R_gt = [rotz(yaw[k]) @ roty(pitch[k]) for k in range(N_FRAMES)]

# ---------------- static scene ----------------
def build_scene():
    # dense path for scene construction (extends beyond the driven part)
    P, Y, _, _ = trajectory(N_FRAMES + 150)
    pts, rcs = [], []
    seg_len = 0
    for side in (+1, -1):
        depth, height = 0.0, 6.0
        for k in range(0, len(P), 2):
            if k % 30 == 0:
                depth = rng.uniform(-2.0, 3.0)          # facade setbacks every ~20 m
                height = rng.uniform(2.5, 9.0)          # building heights (gives vertical structure)
            if rng.random() < 0.08:                     # gaps (side streets)
                continue
            n = np.array([-math.sin(Y[k]), math.cos(Y[k]), 0.0])
            base = P[k] + side * (9.0 + depth) * n
            for _ in range(5):
                along = np.array([math.cos(Y[k]), math.sin(Y[k]), 0]) * rng.uniform(-0.7, 0.7)
                pts.append(base + along + [0, 0, rng.uniform(-1.5, height - 1.5)])
                rcs.append(rng.normal(5.0, 4.0))
            # curb / ground returns
            if rng.random() < 0.5:
                pts.append(P[k] + side * rng.uniform(3.5, 4.5) * n + [0, 0, -1.6]); rcs.append(rng.normal(-5.0, 3.0))
        # poles / trees / signs at irregular spacing and heights
        k = 0
        while k < len(P):
            n = np.array([-math.sin(Y[k]), math.cos(Y[k]), 0.0])
            base = P[k] + side * rng.uniform(5.0, 7.5) * n
            top = rng.uniform(0.0, 5.0)
            for h in np.linspace(-1.5, top, 6):
                pts.append(base + [0, 0, h]); rcs.append(rng.normal(12.0, 3.0))
            if rng.random() < 0.4:                      # tree crown / sign plate
                for _ in range(8):
                    pts.append(base + rng.normal(0, 0.8, 3) + [0, 0, top + 1.0]); rcs.append(rng.normal(3.0, 3.0))
            k += int(rng.integers(6, 22))
        # parked cars (box clusters) at irregular spacing
        k = 5
        while k < len(P):
            n = np.array([-math.sin(Y[k]), math.cos(Y[k]), 0.0])
            base = P[k] + side * 4.5 * n
            for _ in range(20):
                pts.append(base + rng.uniform([-2.2, -0.9, -1.5], [2.2, 0.9, 0.0])); rcs.append(rng.normal(15.0, 4.0))
            k += int(rng.integers(15, 50))
    return np.array(pts), np.array(rcs)

scene, scene_rcs = build_scene()

# moving objects: other cars driving in world frame
movers = [dict(p0=pos[min(40, N_FRAMES - 1)] + [0, -3.0, 0], v=np.array([9.0, 0.5, 0.0])),
          dict(p0=pos[min(120, N_FRAMES - 1)] + [3.0, 3.0, 0], v=np.array([-6.0, 1.0, 0.0])),
          dict(p0=pos[min(200, N_FRAMES - 1)] + [-10.0, 2.5, 0], v=np.array([0.0, 5.0, 0.0]))]

MAX_R, MAX_AZ, MAX_EL = 60.0, math.radians(60), math.radians(14)

def make_scan(k):
    R, p, v = R_gt[k], pos[k], vel[k]
    v_body = R.T @ v
    local = (scene - p) @ R                      # world -> sensor
    r = np.linalg.norm(local, axis=1)
    az = np.arctan2(local[:, 1], local[:, 0]); el = np.arcsin(local[:, 2] / np.maximum(r, 1e-6))
    m = (r > 1.0) & (r < MAX_R) & (np.abs(az) < MAX_AZ) & (np.abs(el) < MAX_EL)
    idx = np.nonzero(m)[0]
    if len(idx) > 260:
        idx = rng.choice(idx, 260, replace=False)
    loc, rr, rc = local[idx], r[idx], scene_rcs[idx]
    dop = -(loc @ v_body) / rr
    out = [np.column_stack([loc, dop, rc])]
    # moving objects
    for mv in (movers if os.environ.get('SYN_MOVERS', '1') == '1' else []):
        c = mv['p0'] + mv['v'] * k * DT
        blob = c + rng.uniform([-2, -0.9, -1.5], [2, 0.9, 0.0], size=(12, 3))
        lb = (blob - p) @ R; lr = np.linalg.norm(lb, axis=1)
        laz = np.arctan2(lb[:, 1], lb[:, 0])
        sel = (lr < MAX_R) & (np.abs(laz) < MAX_AZ) & (lr > 1.0)
        if sel.any():
            lb, lr = lb[sel], lr[sel]
            rel_v = R.T @ (mv['v'] - v)
            ld = (lb @ rel_v) / lr
            out.append(np.column_stack([lb, ld, rng.normal(10, 3, len(lb))]))
    # clutter / multipath ghosts
    nc = int(os.environ.get('SYN_CLUTTER', '15'))
    cr = rng.uniform(3, MAX_R, nc); caz = rng.uniform(-MAX_AZ, MAX_AZ, nc); cel = rng.uniform(-MAX_EL, MAX_EL, nc)
    cl = np.column_stack([cr * np.cos(cel) * np.cos(caz), cr * np.cos(cel) * np.sin(caz), cr * np.sin(cel)])
    # 2/3 multipath-like ghosts (Doppler consistent with the static world for their direction,
    # spatially random), 1/3 with uniformly random Doppler
    cdop = -(cl @ v_body) / cr + rng.normal(0, 0.3, nc)
    rnd = rng.random(nc) < 1.0 / 3.0
    cdop[rnd] = rng.uniform(-10, 10, rnd.sum())
    out.append(np.column_stack([cl, cdop, rng.normal(-5, 3, nc)]))
    pts = np.vstack(out)
    # sensor noise in polar coordinates
    r = np.linalg.norm(pts[:, :3], axis=1)
    az = np.arctan2(pts[:, 1], pts[:, 0]) + rng.normal(0, math.radians(0.3), len(pts))
    el = np.arcsin(pts[:, 2] / r) + rng.normal(0, math.radians(0.8), len(pts))
    r = r + rng.normal(0, 0.05, len(pts))
    xyz = np.column_stack([r * np.cos(el) * np.cos(az), r * np.cos(el) * np.sin(az), r * np.sin(el)])
    dop = pts[:, 3] + rng.normal(0, 0.05, len(pts))
    return np.column_stack([xyz, dop, dop, pts[:, 4], np.zeros(len(pts))]).astype(np.float32)

FIELDS = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in
          enumerate(['x', 'y', 'z', 'v_r', 'v_r_compensated', 'RCS', 'time'])]

def to_msg(arr, stamp):
    m = PointCloud2()
    m.header.stamp = stamp; m.header.frame_id = 'radar'
    m.height = 1; m.width = len(arr); m.fields = FIELDS
    m.is_bigendian = False; m.point_step = 28; m.row_step = 28 * len(arr); m.is_dense = True
    m.data = arr.tobytes()
    return m

est = {}
def cb(msg):
    q = msg.pose.orientation
    est[msg.header.stamp.to_nsec()] = (np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]),
                                       np.array([q.x, q.y, q.z, q.w]))

def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

def main():
    rospy.init_node('synthetic_radar_eval')
    pub = rospy.Publisher('/radar/points', PointCloud2, queue_size=100)
    rospy.Subscriber('/radar_4_vox_map/estimated_pose', PoseStamped, cb, queue_size=100)
    t0 = time.time()
    while pub.get_num_connections() == 0:
        if time.time() - t0 > 30:
            print('[demo] ERROR: radar_4_vox_map node did not subscribe'); print('[demo] RESULT: FAIL'); sys.exit(1)
        time.sleep(0.2)
    time.sleep(1.0)
    print(f'[demo] scene: {len(scene)} static scatterers; trajectory {N_FRAMES} frames, '
          f'{np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1)):.1f} m, yaw change {math.degrees(yaw[-1]):.1f} deg')
    base = rospy.Time(1000.0)
    stamps, npts, dropped = [], [], 0
    for k in range(N_FRAMES):
        st = base + rospy.Duration(k * DT)
        scan = make_scan(k); npts.append(len(scan))
        pub.publish(to_msg(scan, st)); stamps.append(st.to_nsec())
        t1 = time.time()
        while st.to_nsec() not in est and time.time() - t1 < 10.0 and not rospy.is_shutdown():
            time.sleep(0.002)
        if st.to_nsec() not in est:
            dropped += 1
        if k % 50 == 0 and st.to_nsec() in est:
            p = est[st.to_nsec()][0]
            gt = R_gt[0].T @ (pos[k] - pos[0])
            print(f'[demo] frame {k:4d}: est ({p[0]:8.2f},{p[1]:8.2f},{p[2]:6.2f})  gt ({gt[0]:8.2f},{gt[1]:8.2f},{gt[2]:6.2f})')
    # ---- evaluation ----
    ok = [k for k in range(N_FRAMES) if stamps[k] in est]
    T0inv_R = R_gt[0].T
    gt_p = np.array([T0inv_R @ (pos[k] - pos[0]) for k in ok])
    gt_R = [T0inv_R @ R_gt[k] for k in ok]
    es_p = np.array([est[stamps[k]][0] for k in ok])
    es_R = [quat_to_R(est[stamps[k]][1]) for k in ok]
    # express estimate relative to its own first pose
    E0R, E0p = es_R[0], es_p[0]
    es_p = (es_p - E0p) @ E0R; es_R = [E0R.T @ r for r in es_R]
    err = np.linalg.norm(es_p - gt_p, axis=1)
    ate = math.sqrt(np.mean(err ** 2))
    # KITTI-style RPE over 100 m segments (step 10 frames)
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gt_p, axis=0), axis=1))])
    t_err, r_err = [], []
    for i in range(0, len(ok), 10):
        j = np.searchsorted(dist, dist[i] + 100.0)
        if j >= len(ok):
            break
        dg = gt_R[i].T @ (gt_p[j] - gt_p[i]); de = es_R[i].T @ (es_p[j] - es_p[i])
        Rg = gt_R[i].T @ gt_R[j]; Re = es_R[i].T @ es_R[j]
        Rd = Rg.T @ Re
        t_err.append(np.linalg.norm(dg - de) / 100.0 * 100)
        r_err.append(math.degrees(math.acos(max(-1, min(1, (np.trace(Rd) - 1) / 2)))) / 100.0)
    def yaw_of(Rm): return math.atan2(Rm[1, 0], Rm[0, 0])
    yaw_drift = math.degrees(abs((yaw_of(es_R[-1]) - yaw_of(gt_R[-1]) + math.pi) % (2 * math.pi) - math.pi))
    # constant-velocity dead-reckoning baseline would be meaningless here; report raw numbers
    print(f'[demo] frames processed: {len(ok)}/{N_FRAMES} (dropped {dropped}); points/scan mean {np.mean(npts):.0f}')
    print(f'[demo] path length {dist[-1]:.1f} m; final position error {err[-1]:.2f} m ({100 * err[-1] / dist[-1]:.2f} % of path)')
    print(f'[demo] ATE RMSE {ate:.3f} m, max {err.max():.3f} m; final yaw error {yaw_drift:.2f} deg')
    if t_err:
        print(f'[demo] RPE(100 m): trans {np.mean(t_err):.2f} %, rot {np.mean(r_err):.4f} deg/m over {len(t_err)} segments')
    np.savetxt('/tmp/radar4voxmap_traj.txt', np.column_stack([gt_p, es_p]), fmt='%.4f',
               header='gt_x gt_y gt_z est_x est_y est_z')
    passed = dropped == 0 and (100 * err[-1] / dist[-1]) < 5.0 and (not t_err or np.mean(t_err) < 5.0)
    print(f'[demo] RESULT: {"PASS" if passed else "FAIL"}')
    sys.exit(0 if passed else 1)

if __name__ == '__main__':
    main()
