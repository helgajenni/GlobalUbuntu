#!/usr/bin/env python3
"""
USV Path Planning Node — lss_autonomy
RRT* + G2CBS C^2 + ILOS + PID Taylor 4-DOF + LMPC

Diintegrasikan ke dalam workspace LSS_01 dari usv_ros (helgajenni/usv_ros).
Simulasi berjalan sepenuhnya di ruang koordinat lokal (meter).
Waypoint misi diambil dari ROS Parameter Server (/mission/start, /mission/waypoint, /mission/goal).
"""
import sys
import os
from time import time

# Pastikan modul sibling (usv_dynamics, ilos_pid_controller, lmpc_controller)
# bisa diimport dari direktori scripts yang sama
_SCRIPTS_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)

import rospy
import numpy as np
import math
import random
import csv
import json
import matplotlib.pyplot as plt

from geometry_msgs.msg import Pose2D, PoseStamped, Point, Twist
from nav_msgs.msg import Path
from std_msgs.msg import Int32, Float64, String, Bool
from visualization_msgs.msg import Marker, MarkerArray

from usv_dynamics import USVDynamics
from ilos_pid_controller import USVController
from lmpc_controller import LMPCController


# ================================================================
#  G2CBS — C² Cubic Bezier Spline
# ================================================================

def _natural_spline_M(t_arr, y_arr):
    n = len(y_arr)
    if n <= 2:
        return np.zeros(n)
    h = np.diff(t_arr)
    A = np.zeros((n, n))
    d = np.zeros(n)
    A[0, 0] = 1.0
    A[-1, -1] = 1.0
    for i in range(1, n - 1):
        A[i, i-1] = h[i-1]
        A[i, i]   = 2.0 * (h[i-1] + h[i])
        A[i, i+1] = h[i]
        d[i] = 6.0 * ((y_arr[i+1] - y_arr[i]) / h[i]
                      - (y_arr[i] - y_arr[i-1]) / h[i-1])
    return np.linalg.solve(A, d)


def smooth_path_g2cbs_c2(raw_path, n_per_seg=40):
    keep = np.r_[True, np.linalg.norm(np.diff(raw_path, axis=0), axis=1) > 1e-8]
    P = raw_path[keep]
    if len(P) <= 2:
        return P
    n = len(P)
    t_arr = np.zeros(n)
    for i in range(1, n):
        t_arr[i] = t_arr[i-1] + np.linalg.norm(P[i] - P[i-1])
    if t_arr[-1] < 1e-9:
        return P
    h  = np.diff(t_arr)
    Mx = _natural_spline_M(t_arr, P[:, 0])
    My = _natural_spline_M(t_arr, P[:, 1])
    sx = np.diff(P[:, 0]) / h
    sy = np.diff(P[:, 1]) / h
    mx = np.zeros(n); my = np.zeros(n)
    mx[0] = sx[0]  - h[0] * (2*Mx[0]  + Mx[1])  / 6.0
    my[0] = sy[0]  - h[0] * (2*My[0]  + My[1])  / 6.0
    for i in range(1, n - 1):
        mx[i] = 0.5 * (sx[i-1] + h[i-1]*(Mx[i-1] + 2*Mx[i]) / 6.0
                       + sx[i]  - h[i]  *(2*Mx[i] + Mx[i+1]) / 6.0)
        my[i] = 0.5 * (sy[i-1] + h[i-1]*(My[i-1] + 2*My[i]) / 6.0
                       + sy[i]  - h[i]  *(2*My[i] + My[i+1]) / 6.0)
    mx[-1] = sx[-1] + h[-1] * (Mx[-2] + 2*Mx[-1]) / 6.0
    my[-1] = sy[-1] + h[-1] * (My[-2] + 2*My[-1]) / 6.0
    tau = np.linspace(0, 1, n_per_seg).reshape(-1, 1)
    segments = []
    for i in range(n - 1):
        hi = h[i]
        b0 = P[i]; b3 = P[i+1]
        b1 = b0 + (hi / 3.0) * np.array([mx[i],   my[i]])
        b2 = b3 - (hi / 3.0) * np.array([mx[i+1], my[i+1]])
        pts = ((1-tau)**3*b0 + 3*(1-tau)**2*tau*b1
               + 3*(1-tau)*tau**2*b2 + tau**3*b3)
        segments.append(pts[1:] if i > 0 else pts)
    result = np.vstack(segments)
    keep2  = np.r_[True, np.linalg.norm(np.diff(result, axis=0), axis=1) > 1e-8]
    return result[keep2]


def downsample_path(path, min_dist=3.0):
    if len(path) < 3:
        return path
    res = [path[0]]
    for pt in path[1:-1]:
        if np.linalg.norm(pt - res[-1]) > min_dist:
            res.append(pt)
    res.append(path[-1])
    return np.array(res)


def smooth_path_chaikin(path, iterations=4):
    if len(path) < 3:
        return path
    curr_path = path
    for _ in range(iterations):
        smoothed = [curr_path[0]]
        for i in range(len(curr_path) - 1):
            p0 = curr_path[i]; p1 = curr_path[i+1]
            smoothed.extend([0.75*p0 + 0.25*p1, 0.25*p0 + 0.75*p1])
        smoothed.append(curr_path[-1])
        curr_path = np.array(smoothed)
    return curr_path


def compute_path_curvature(path):
    n = len(path)
    if n < 3:
        return np.zeros(n)
    x, y = path[:, 0], path[:, 1]
    d = np.maximum(np.sqrt(np.diff(x)**2 + np.diff(y)**2), 1e-12)
    s = np.r_[0, np.cumsum(d)]
    xp  = np.zeros(n); yp  = np.zeros(n)
    xpp = np.zeros(n); ypp = np.zeros(n)
    for i in range(1, n - 1):
        h1 = s[i]-s[i-1]; h2 = s[i+1]-s[i]
        xp[i]  = (x[i+1]*h1**2 + x[i]*(h2**2-h1**2) - x[i-1]*h2**2) / (h1*h2*(h1+h2))
        yp[i]  = (y[i+1]*h1**2 + y[i]*(h2**2-h1**2) - y[i-1]*h2**2) / (h1*h2*(h1+h2))
        xpp[i] = 2*(x[i+1]*h1 - x[i]*(h1+h2) + x[i-1]*h2) / (h1*h2*(h1+h2))
        ypp[i] = 2*(y[i+1]*h1 - y[i]*(h1+h2) + y[i-1]*h2) / (h1*h2*(h1+h2))
    xp[0]  = (x[1]-x[0])/(s[1]-s[0]);     yp[0]  = (y[1]-y[0])/(s[1]-s[0])
    xp[-1] = (x[-1]-x[-2])/(s[-1]-s[-2]); yp[-1] = (y[-1]-y[-2])/(s[-1]-s[-2])
    xpp[0] = xpp[1];  ypp[0]  = ypp[1]
    xpp[-1]= xpp[-2]; ypp[-1] = ypp[-2]
    den = np.maximum((xp**2 + yp**2)**1.5, 1e-9)
    return (xp*ypp - yp*xpp) / den


def repair_path_obstacles(path, obs, margin):
    path = path.copy()
    for _ in range(30):
        any_fixed = False
        for i in range(1, len(path) - 1):
            for o in obs:
                dx   = path[i, 0] - o[0]; dy = path[i, 1] - o[1]
                dist = math.hypot(dx, dy); excl = o[2] + margin
                if dist < excl:
                    if dist < 1e-6: dx, dy, dist = 1.0, 0.0, 1.0
                    path[i, 0] = o[0] + excl * dx / dist
                    path[i, 1] = o[1] + excl * dy / dist
                    any_fixed  = True
        if not any_fixed:
            break
    return path


# ================================================================
#  RRT* Global Path Planner
# ================================================================

def is_collision_free(p1, p2, obs, margin):
    dist  = math.hypot(p2[0]-p1[0], p2[1]-p1[1])
    steps = max(20, int(dist / 0.5))
    for s in np.linspace(0, 1, steps):
        px = p1[0] + s*(p2[0]-p1[0]); py = p1[1] + s*(p2[1]-p1[1])
        for o in obs:
            if math.hypot(px-o[0], py-o[1]) < (o[2]+margin):
                return False
    return True


def shortcut_path(path, obs, margin, n_iter=600, max_shortcut_m=15.0, fixed_idx=None):
    path = list(path)
    protected = set(fixed_idx) if fixed_idx else set()
    for _ in range(n_iter):
        if len(path) < 3: break
        i = random.randint(0, len(path) - 3)
        j = random.randint(i + 2, min(i + 20, len(path) - 1))
        if protected.intersection(range(i + 1, j)):
            continue
        dist_ij = np.linalg.norm(np.array(path[j]) - np.array(path[i]))
        if dist_ij <= max_shortcut_m and is_collision_free(
                np.array(path[i]), np.array(path[j]), obs, margin):
            removed = j - i - 1
            protected = {p if p <= i else p - removed
                         for p in protected if p < i + 1 or p >= j}
            path = path[:i+1] + path[j:]
    return np.array(path)


def rrt_star(start_pt, goal_pt, obs, map_sz, rrt_p, margin):
    nodes   = [np.array(start_pt)]
    parents = [0]
    costs   = [0.0]
    for _ in range(rrt_p['maxIter']):
        if random.random() < rrt_p['goalBias']:
            sample = np.array(goal_pt)
        else:
            sample = np.array([random.uniform(0, map_sz[1]),
                               random.uniform(0, map_sz[0])])
        dists   = np.linalg.norm(np.array(nodes) - sample, axis=1)
        n_idx   = np.argmin(dists); nearest = nodes[n_idx]
        dir_vec = sample - nearest; dist = np.linalg.norm(dir_vec)
        new_pt  = nearest + rrt_p['stepSize']*(dir_vec/dist) if dist > rrt_p['stepSize'] else sample
        if not (0 <= new_pt[0] <= map_sz[1] and 0 <= new_pt[1] <= map_sz[0]): continue
        if not is_collision_free(nearest, new_pt, obs, margin): continue
        dists_new   = np.linalg.norm(np.array(nodes) - new_pt, axis=1)
        near_idx    = np.where(dists_new <= rrt_p['rewireRad'])[0]
        best_parent = n_idx
        best_cost   = costs[n_idx] + np.linalg.norm(new_pt - nodes[n_idx])
        for ni in near_idx:
            c = costs[ni] + np.linalg.norm(new_pt - nodes[ni])
            if c < best_cost and is_collision_free(nodes[ni], new_pt, obs, margin):
                best_parent = ni; best_cost = c
        nodes.append(new_pt); parents.append(best_parent); costs.append(best_cost)
        new_i = len(nodes) - 1
        for ni in near_idx:
            nc = costs[new_i] + np.linalg.norm(nodes[ni] - new_pt)
            if nc < costs[ni] and is_collision_free(new_pt, nodes[ni], obs, margin):
                parents[ni] = new_i; costs[ni] = nc
        if np.linalg.norm(new_pt - goal_pt) < rrt_p['goalTol']: break
    dists_goal = np.linalg.norm(np.array(nodes) - goal_pt, axis=1)
    goal_idx   = np.argmin(dists_goal)
    path = [np.array(goal_pt)]; idx = goal_idx
    while idx != 0:
        path.append(nodes[idx]); idx = parents[idx]
    path.append(np.array(start_pt)); path.reverse()
    return np.array(path)


# ================================================================
#  LOGGING & PLOT
# ================================================================

def save_and_plot_results(log_data):
    # Simpan CSV dan plot ke home directory
    home_dir = os.path.expanduser("~")
    csv_path  = os.path.join(home_dir, "usv_simulation_results.csv")
    plot_path = os.path.join(home_dir, "usv_performance_lmpc.png")

    with open(csv_path, mode='w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Time','Psi_deg','Psi_err_deg','CTE_m',
                    'Surge_u','Sway_v','Yaw_Rate_r_deg',
                    'Yaw_Torque_TN','Roll_phi_deg','Roll_Rate_p_deg',
                    'Mode','Obs_MinDist_m'])
        for row in log_data:
            w.writerow(row)

    t        = [r[0]  for r in log_data]
    psi      = [r[1]  for r in log_data]
    psi_err  = [r[2]  for r in log_data]
    cte      = [r[3]  for r in log_data]
    u_log    = [r[4]  for r in log_data]
    v_log    = [r[5]  for r in log_data]
    r_log    = [r[6]  for r in log_data]
    tn_log   = [r[7]  for r in log_data]
    phi_log  = [r[8]  for r in log_data]
    p_log    = [r[9]  for r in log_data]
    mode_arr = [r[10] for r in log_data]
    obs_dist = [r[11] for r in log_data]

    cte_arr = np.array(cte)
    rospy.loginfo("=== ANALISIS ERROR ===")
    rospy.loginfo(f"Max |CTE|  : {np.max(np.abs(cte_arr)):.3f} m")
    rospy.loginfo(f"MAE CTE    : {np.mean(np.abs(cte_arr)):.3f} m")
    rospy.loginfo(f"RMSE CTE   : {np.sqrt(np.mean(cte_arr**2)):.3f} m")
    n_lmpc = sum(1 for m in mode_arr if m != 'GLOBAL')
    rospy.loginfo(f"LMPC aktif : {n_lmpc}/{len(mode_arr)} steps "
                  f"({100*n_lmpc/max(len(mode_arr),1):.1f}%)")
    rospy.loginfo(f"CSV  → {csv_path}")
    rospy.loginfo(f"Plot → {plot_path}")

    mode_color = {
        'GLOBAL':      'lightblue',
        'LMPC_AVOID':  'lightyellow',
        'LMPC_RETURN': 'lightsalmon',
    }

    def shade_modes(ax, t_arr, m_arr):
        if len(t_arr) < 2: return
        i0 = 0
        for i in range(1, len(m_arr)):
            if m_arr[i] != m_arr[i-1] or i == len(m_arr)-1:
                c = mode_color.get(m_arr[i0], 'white')
                ax.axvspan(t_arr[i0], t_arr[min(i, len(t_arr)-1)],
                           alpha=0.25, color=c, zorder=0)
                i0 = i

    def make_plot(ax, t_arr, y_arr, m_arr, title, color='steelblue',
                  hline=None, hline_label=None, hline_color='r'):
        shade_modes(ax, t_arr, m_arr)
        ax.plot(t_arr, y_arr, color=color, linewidth=1.2, zorder=2)
        if hline is not None:
            ax.axhline(y=hline, color=hline_color, linestyle='--',
                       linewidth=1, label=hline_label, zorder=1)
            if hline_label: ax.legend(fontsize=7)
        ax.set_title(title, fontsize=9)
        ax.set_xlabel('t [s]', fontsize=8)
        ax.grid(True, alpha=0.4)

    import matplotlib.patches as mpatches
    fig, axs = plt.subplots(3, 4, figsize=(22, 12))
    fig.suptitle('USV States Performance — LMPC + ILOS', fontsize=13)

    make_plot(axs[0,0], t, psi,     mode_arr, 'Heading ψ [deg]')
    make_plot(axs[0,1], t, psi_err, mode_arr, 'Heading Error [deg]', color='green')
    make_plot(axs[0,2], t, cte,     mode_arr, 'Cross-Track Error [m]', color='purple')

    shade_modes(axs[0,3], t, mode_arr)
    axs[0,3].plot(t, obs_dist, color='darkred', linewidth=1.2, zorder=2)
    axs[0,3].axhline(y=1.0, color='red',    linestyle='--', label='d_safe=1.0m')
    axs[0,3].axhline(y=2.5, color='orange', linestyle='--', label='d_warn=2.5m')
    axs[0,3].legend(fontsize=7)
    axs[0,3].set_title('Min Obstacle Distance [m]', fontsize=9)
    axs[0,3].set_xlabel('t [s]', fontsize=8)
    axs[0,3].grid(True, alpha=0.4)

    make_plot(axs[1,0], t, u_log, mode_arr, 'Surge u [m/s]',
              hline=1.5, hline_label='u_target=1.5')
    make_plot(axs[1,1], t, v_log, mode_arr, 'Sway v [m/s]',       color='cyan')
    make_plot(axs[1,2], t, r_log, mode_arr, 'Yaw Rate r [deg/s]', color='green')

    mode_num = [0 if m=='GLOBAL' else (1 if m=='LMPC_AVOID' else 2) for m in mode_arr]
    axs[1,3].fill_between(t, mode_num, step='post', alpha=0.6, color='orange')
    axs[1,3].set_yticks([0, 1, 2])
    axs[1,3].set_yticklabels(['GLOBAL', 'AVOID', 'RETURN'], fontsize=8)
    axs[1,3].set_title('Mode Timeline', fontsize=9)
    axs[1,3].set_xlabel('t [s]', fontsize=8)
    axs[1,3].grid(True, alpha=0.4)

    make_plot(axs[2,0], t, tn_log,  mode_arr, 'Yaw Torque TN [Nm]', color='purple')
    make_plot(axs[2,1], t, phi_log, mode_arr, 'Roll φ [deg]')
    make_plot(axs[2,2], t, p_log,   mode_arr, 'Roll Rate p [deg/s]', color='cyan')

    legend_els = [
        mpatches.Patch(facecolor='lightblue',   alpha=0.5, label='GLOBAL (RRT* + ILOS)'),
        mpatches.Patch(facecolor='lightyellow', alpha=0.5, label='LMPC_AVOID'),
        mpatches.Patch(facecolor='lightsalmon', alpha=0.5, label='LMPC_RETURN'),
    ]
    axs[2,3].axis('off')
    axs[2,3].legend(handles=legend_els, loc='center', fontsize=11,
                    title='Mode Legend', title_fontsize=12)

    plt.tight_layout()
    plt.savefig(plot_path, dpi=150, bbox_inches='tight')
    rospy.loginfo(f"Plot disimpan: {plot_path}")
    plt.show()


def get_obstacle_states(dyn_obs, t):
    obs_list = []
    for o in dyn_obs:
        ox = o['x0'] + o['vx'] * t
        oy = o['y0'] + o['vy'] * t
        obs_list.append((ox, oy, o['r'], o['vx'], o['vy']))
    return obs_list


def compute_auto_dyn_obs(full_path, U0_target, obs_r=0.25, map_sz=None,
                          fractions=(0.33, 0.67), side_dist=10.0):
    """
    Hitung posisi & kecepatan obstacle dinamis otomatis dari path RRT*.
    Dipakai untuk SIMULASI agar obstacle selalu ada di jalur USV,
    tidak peduli WP mana yang dipakai.

    Obs1 → dari sisi KIRI path  (fraksi 33% panjang path)
    Obs2 → dari sisi KANAN path (fraksi 67% panjang path)
    → dua arah berbeda, jaminan collision course tanpa LMPC.

    Args:
        full_path : np.array (N,2) — path hasil RRT*+smoothing
        U0_target : float — kecepatan target USV [m/s]
        obs_r     : float — radius obstacle [m]
        map_sz    : [yMax, xMax] — batas peta untuk clamp posisi
        fractions : (f1, f2) — posisi along path (0.0–1.0)
        side_dist : float — jarak awal obstacle dari jalur [m]
    Returns:
        list of dict: [{'x0','y0','r','vx','vy'}, ...]
    """
    if map_sz is None:
        map_sz = [100.0, 100.0]

    diffs   = np.diff(full_path, axis=0)
    seg_len = np.linalg.norm(diffs, axis=1)
    arc_len = np.concatenate([[0.0], np.cumsum(seg_len)])
    total   = arc_len[-1]

    dyn_obs = []
    sides   = ['kiri', 'kanan']

    for i, (frac, side) in enumerate(zip(fractions, sides)):
        idx = int(np.searchsorted(arc_len, frac * total))
        idx = max(1, min(idx, len(full_path) - 2))

        px, py = float(full_path[idx][0]), float(full_path[idx][1])

        # Tangent path (unit vector)
        dx = float(full_path[idx+1][0] - full_path[idx-1][0])
        dy = float(full_path[idx+1][1] - full_path[idx-1][1])
        n  = math.hypot(dx, dy) or 1.0
        tx, ty = dx/n, dy/n

        # Normal: kiri=CCW, kanan=CW terhadap arah gerak USV
        nx, ny = (-ty, tx) if side == 'kiri' else (ty, -tx)

        # Posisi awal obstacle — clamp dalam peta
        x0 = float(np.clip(px + nx * side_dist, 0.5, map_sz[1] - 0.5))
        y0 = float(np.clip(py + ny * side_dist, 0.5, map_sz[0] - 0.5))

        # Waktu USV tiba di crossing point
        # max(..., 0.1) diganti 1e-9: di GPS-deg U0_target~8e-6 deg/s, bukan 0.1!
        # Clamp 0.1 membuat t_usv=0.03s (salah), harusnya 370s → timing tabrakan meleset.
        t_usv    = float(arc_len[idx]) / max(U0_target, 1e-9)
        real_dist = math.hypot(x0 - px, y0 - py)

        # Kecepatan obs: tiba di crossing point BERSAMAAN USV → timing tabrakan tepat.
        # speed = real_dist / t_usv  (bukan kecepatan USV!)
        # Fallback U0_target hanya jika t_usv sangat kecil (edge case).
        speed_adj = (real_dist / t_usv) if t_usv > 0.5 else U0_target

        dvx = px - x0; dvy = py - y0
        dv  = math.hypot(dvx, dvy) or 1.0
        vx  = speed_adj * dvx / dv
        vy  = speed_adj * dvy / dv

        dyn_obs.append({'x0': round(x0, 3), 'y0': round(y0, 3), 'r': obs_r,
                        'vx': round(vx, 4),  'vy': round(vy, 4)})
        rospy.loginfo(
            f"[AutoDynObs] Obs{i+1} ({side}): "
            f"start=({x0:.2f},{y0:.2f}) v=({vx:.3f},{vy:.3f}) "
            f"→ crossing=({px:.2f},{py:.2f}) t_usv={t_usv:.1f}s"
        )

    return dyn_obs


def publish_dynamic_obstacles(pub, dyn_obs, t, frame_id="map"):
    ma = MarkerArray()
    for idx, o in enumerate(dyn_obs):
        ox = o['x0'] + o['vx'] * t
        oy = o['y0'] + o['vy'] * t
        m = Marker()
        m.header.frame_id = frame_id; m.header.stamp = rospy.Time.now()
        m.ns = "dynamic_obstacles"; m.id = idx
        m.type = Marker.CYLINDER; m.action = Marker.ADD
        m.pose.position.x = ox; m.pose.position.y = oy
        m.pose.position.z = 0.1; m.pose.orientation.w = 1.0
        m.scale.x = o['r']*2; m.scale.y = o['r']*2; m.scale.z = 0.2
        m.color.r = 1.0; m.color.g = 0.2; m.color.b = 0.2; m.color.a = 0.85
        ma.markers.append(m)
        label = Marker()
        label.header.frame_id = frame_id; label.header.stamp = rospy.Time.now()
        label.ns = "dynamic_obstacles_label"; label.id = idx + 100
        label.type = Marker.TEXT_VIEW_FACING; label.action = Marker.ADD
        label.pose.position.x = ox; label.pose.position.y = oy
        label.pose.position.z = 0.5; label.pose.orientation.w = 1.0
        label.scale.z = 0.4
        label.color.r = 1.0; label.color.g = 1.0; label.color.b = 1.0; label.color.a = 1.0
        label.text = f"DYN{idx+1}"
        ma.markers.append(label)
    pub.publish(ma)


# ================================================================
#  WEB UI WAYPOINT READER
# ================================================================

def try_get_webui_waypoints(timeout=8.0):
    """
    Coba ambil waypoint dari web UI via /waypoints/mission_1/in (topik latched).
    Mengembalikan list of (x, y) jika berhasil, atau None jika timeout.
    Memerlukan minimal 2 titik waypoint.
    """
    try:
        rospy.loginfo(f"Menunggu waypoint dari web UI di /waypoints/mission_1/in "
                      f"(timeout={timeout:.0f}s)...")
        msg = rospy.wait_for_message('/waypoints/mission_1/in', Path, timeout=timeout)
        if len(msg.poses) < 2:
            rospy.logwarn(f"Waypoint dari web UI hanya {len(msg.poses)} titik "
                          f"(minimal 2). Gunakan sim_params.yaml.")
            return None
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        rospy.loginfo(f"Menerima {len(pts)} waypoint dari web UI: {pts}")
        return pts
    except rospy.ROSException:
        rospy.loginfo("Tidak ada waypoint dari web UI (timeout). "
                      "Gunakan sim_params.yaml.")
        return None


# ================================================================
#  MAIN ROS LOOP
# ================================================================

def main_ros_loop():
    rospy.init_node('usv_core_node', anonymous=False)

    pub_pose      = rospy.Publisher('/usv/pose',              Pose2D,      queue_size=10)
    pub_path      = rospy.Publisher('/usv/planned_path',      Path,        queue_size=1, latch=True)
    pub_raw       = rospy.Publisher('/usv/raw_path',          Path,        queue_size=1, latch=True)
    pub_dyn_obs   = rospy.Publisher('/usv/dynamic_obstacles', MarkerArray, queue_size=1)
    pub_local_ref = rospy.Publisher('/usv/local_ref_path',    Path,        queue_size=1)
    pub_local_opt = rospy.Publisher('/usv/local_opt_path',    Path,        queue_size=1)
    pub_junction  = rospy.Publisher('/usv/wp_junction_idx',  Int32,       queue_size=1, latch=True)
    pub_tf_pose   = rospy.Publisher('/tf_simple/pose',       Point,       queue_size=10)
    pub_tf_yaw    = rospy.Publisher('/tf_simple/yaw',        Float64,     queue_size=10)
    pub_state     = rospy.Publisher('/autonomy/mission_manager/state', String, queue_size=5, latch=True)
    pub_mode      = rospy.Publisher('/autonomy/mission_manager/mode',  String, queue_size=5, latch=True)
    pub_cmd       = rospy.Publisher('/autonomy/pathfollowing',          Twist,  queue_size=1)
    pub_dist      = rospy.Publisher('/autonomy/mission_manager/distance_to_wp', Float64, queue_size=1)
    pub_wp_reach   = rospy.Publisher('/autonomy/mission_manager/wp_reached',     String,  queue_size=10)
    pub_static_obs = rospy.Publisher('/usv/static_obstacles',  MarkerArray, queue_size=1, latch=True)
    pub_telemetry  = rospy.Publisher('/telemetry/nav_status',  String,      queue_size=10)
    pub_cte        = rospy.Publisher('/usv/cte',              Float64,     queue_size=10)
    pub_ctrl_state = rospy.Publisher('/usv/ctrl_state',        String,      queue_size=10)
    pub_path_json  = rospy.Publisher('/usv/planned_path_json', String,      queue_size=1, latch=True)
    pub_raw_json   = rospy.Publisher('/usv/raw_path_json',     String,      queue_size=1, latch=True)
    pub_dyn_obs_json = rospy.Publisher('/usv/dyn_obs_json',   String,      queue_size=1)
    pub_pos_source   = rospy.Publisher('/usv/pos_source',     String,      queue_size=1)

    # Hapus param lama dari sesi sebelumnya agar rviz_visualizer tidak baca nilai stale
    for _p in ['/usv/webui_mode', '/usv/coord_shift', '/usv/actual_start',
               '/usv/actual_goal', '/usv/actual_via']:
        if rospy.has_param(_p):
            rospy.delete_param(_p)

    # ── Kontrol Start/Stop dari Web UI ───────────────────────────
    _ctrl = {'running': False, 'restart': False, 'speed': None,
             'static_obs': [], 'dyn_obs_live': [],
             'webui_waypoints': None}   # diisi callback saat /waypoints/mission_1/in tiba

    def _cmd_cb(msg):
        cmd = msg.data.lower().strip()
        if cmd == 'start':
            _ctrl['running'] = True
            pub_state.publish(String(data='running'))
            rospy.loginfo("[WebUI] START → simulasi dimulai")
        elif cmd == 'stop':
            _ctrl['running'] = False
            pub_state.publish(String(data='stopped'))
            pub_cmd.publish(Twist())   # hentikan motor seketika dari state apapun
            rospy.loginfo("[WebUI] STOP → simulasi dihentikan")
        elif cmd == 'restart':
            _ctrl['running'] = False
            _ctrl['restart'] = True
            pub_state.publish(String(data='restarting'))
            rospy.loginfo("[WebUI] RESTART → node akan restart")

    rospy.Subscriber('/autonomy/mission_manager/state_cmd', String, _cmd_cb)

    # ── Speed dari Web UI slider ──────────────────────────────────────
    def _speed_cb(msg):
        val = float(msg.data)
        if val > 0.0:
            _ctrl['speed'] = float(np.clip(val, 0.1, 2.0))
            rospy.loginfo_throttle(5.0,
                "[WebUI] Speed target: %.2f m/s", _ctrl['speed'])
        else:
            _ctrl['speed'] = None
            rospy.loginfo("[WebUI] Speed reset ke default sim_params")

    # ── Obstacle statis dari Web UI ───────────────────────────────────
    def _static_obs_cb(msg):
        try:
            _obs = json.loads(msg.data)
            _ctrl['static_obs'] = [(float(o['x']), float(o['y']), float(o['r']))
                                    for o in _obs]
            # Simpan ke rosparam agar persisten jika node di-restart
            rospy.set_param('/mission/static_obstacles',
                            [[o[0], o[1], o[2]] for o in _ctrl['static_obs']])
            rospy.loginfo("[WebUI] %d static obstacle diterima:", len(_ctrl['static_obs']))
            for _i, _o in enumerate(_ctrl['static_obs']):
                rospy.loginfo("  Obs%d: pos=(%.2f, %.2f)  r=%.2f m",
                              _i + 1, _o[0], _o[1], _o[2])
        except Exception as _e:
            rospy.logwarn("[WebUI] Gagal parse /mission/static_obstacles: %s", str(_e))

    # ── Obstacle dinamis dari kamera (hardware) atau manual (sim) ────────
    # Format JSON: [{"x":..,"y":..,"r":..,"vx":..,"vy":..}, ...]
    # Hardware : dikirim oleh obstacle_avoidance.py setelah estimasi posisi dari kamera
    # Simulasi : bisa dikirim manual via rostopic pub untuk override YAML
    def _dyn_obs_cb(msg):
        try:
            _obs = json.loads(msg.data)
            _ctrl['dyn_obs_live'] = [
                {'x0': float(o['x']),  'y0': float(o['y']),
                 'r':  float(o.get('r', 0.25)),
                 'vx': float(o.get('vx', 0.0)), 'vy': float(o.get('vy', 0.0))}
                for o in _obs
            ]
            rospy.loginfo_throttle(2.0,
                "[DynObs] %d dynamic obstacle diterima dari kamera/sensor",
                len(_ctrl['dyn_obs_live']))
        except Exception as _e:
            rospy.logwarn("[DynObs] Gagal parse /mission/dynamic_obstacles: %s", str(_e))

    rospy.Subscriber('/autonomy/mission_manager/speed', Float64, _speed_cb)
    rospy.Subscriber('/mission/static_obstacles',        String,  _static_obs_cb)
    rospy.Subscriber('/mission/dynamic_obstacles',       String,  _dyn_obs_cb)

    # Subscriber waypoint — terima latched topic segera saat node start atau saat Send to ROS
    def _wp_incoming_cb(msg):
        if len(msg.poses) >= 2:
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            _ctrl['webui_waypoints'] = pts
            rospy.loginfo("[WP] %d waypoint diterima dari web UI", len(pts))

    rospy.Subscriber('/waypoints/mission_1/in', Path, _wp_incoming_cb)

    # Restore obstacle statis dari rosparam (persisten antar restart node)
    _obs_saved = rospy.get_param('/mission/static_obstacles', [])
    if _obs_saved:
        _ctrl['static_obs'] = [(float(o[0]), float(o[1]), float(o[2]))
                                for o in _obs_saved]
        rospy.loginfo("[Restore] %d static obstacle dari rosparam",
                      len(_ctrl['static_obs']))

    # Planning dilakukan dulu sebelum Start agar path terlihat di web UI
    pub_state.publish(String(data='idle'))

    hardware_mode = rospy.get_param('~hardware_mode', False)
    _gps = {'x': None, 'y': None, 'yaw': None}
    # Dead reckoning: aktif saat GPS freeze
    # blend: 0.0=full DR, 1.0=full GPS — ramp naik saat GPS recovery
    # max_dr_duration: batas waktu DR sebelum posisi dianggap tidak reliable
    GPS_STALE_THRESHOLD = float(rospy.get_param('~gps_stale_threshold', 0.5))
    MAX_DR_DURATION     = float(rospy.get_param('~max_dr_duration', 30.0))
    _gps_ts = {'t': 0.0}
    _dr     = {'active': False, 'blend': 1.0, 'duration': 0.0, 'reliable': True}
    # Flag obstacle — saat True, path_planning BERHENTI publish ke /autonomy/pathfollowing
    # agar tidak bentrok dengan obstacle_avoidance.py yang publish ke topik yang sama.
    # 'last_seen': timestamp terakhir kali obstacle = True (untuk auto-timeout)
    _obstacle = {'detected': False, 'last_seen': 0.0}

    if hardware_mode:
        def _pose_cb(msg):
            _gps['x'] = msg.x; _gps['y'] = msg.y
            _gps_ts['t'] = time()   # catat waktu update GPS
        def _yaw_cb(msg):  _gps['yaw'] = msg.data
        def _obs_cb(msg):
            _obstacle['detected'] = msg.data
            if msg.data:
                _obstacle['last_seen'] = time()   # catat kapan terakhir detected
                rospy.loginfo_throttle(2.0, "[HW Mode] Obstacle detected — "
                                       "path_planning pause, obstacle_avoidance aktif")
        rospy.Subscriber('/tf_simple/pose',        Point,   _pose_cb)
        rospy.Subscriber('/tf_simple/yaw',         Float64, _yaw_cb)
        rospy.Subscriber('/autonomy/obstacle_status', Bool, _obs_cb)
        rospy.loginfo("[HW Mode] Aktif — posisi kapal dari GPS (/tf_simple/pose)")

    random.seed(10); np.random.seed(10)

    # ── Tunggu waypoint dari web UI (klik "Send to ROS") ─────────
    # Subscriber sudah aktif di atas — tinggal tunggu callback mengisi _ctrl['webui_waypoints'].
    # Latched topic: jika sudah ada WP sebelumnya, callback langsung terpanggil tanpa klik ulang.
    rospy.loginfo("=" * 50)
    rospy.loginfo("Menunggu waypoint dari web UI — klik 'Send to ROS'")
    rospy.loginfo("=" * 50)
    _wp_wait_rate = rospy.Rate(10)
    while not rospy.is_shutdown() and _ctrl['webui_waypoints'] is None:
        if _ctrl['restart']:
            rospy.signal_shutdown("restart")
            return
        _wp_wait_rate.sleep()
    webui_pts = _ctrl['webui_waypoints']
    margin    = rospy.get_param('/safety_margin', 1.5)

    if webui_pts is not None:
        # Koordinat dari web UI (D8 ITS local frame, bisa negatif)
        # → geser ke ruang positif dengan margin 5m
        all_pts = np.array(webui_pts, dtype=float)
        WMAP_MARGIN = 5.0
        x_min, y_min = all_pts.min(axis=0)
        x_max, y_max = all_pts.max(axis=0)
        shift    = np.array([x_min - WMAP_MARGIN, y_min - WMAP_MARGIN])
        all_pts -= shift
        map_size = [float(y_max - y_min + 2 * WMAP_MARGIN),
                    float(x_max - x_min + 2 * WMAP_MARGIN)]
        # Obstacle statis dari web UI (D8 ITS local → algo space via shift)
        _obs_d8 = _ctrl['static_obs']
        if _obs_d8:
            obs = [[float(o[0]) - float(shift[0]),
                    float(o[1]) - float(shift[1]),
                    float(o[2])] for o in _obs_d8]
            rospy.loginfo("Static obstacles (algo space): %s",
                          str([[round(v, 2) for v in o] for o in obs]))
        else:
            obs = []
        start        = list(all_pts[0])
        goal         = list(all_pts[-1])
        via_pts      = [list(pt) for pt in all_pts[1:-1]]
        _webui_shift = shift   # Simpan untuk konversi balik ke D8 ITS frame
        rospy.loginfo(f"Sumber misi : WEB UI  | shift={shift.tolist()}")
        rospy.loginfo(f"  start={[round(v,2) for v in start]}, "
                      f"goal={[round(v,2) for v in goal]}, "
                      f"via={len(via_pts)} titik, map={map_size}")
    else:
        # Default dari sim_params.yaml
        start   = rospy.get_param('/mission/start',    [1.0,  8.0])
        _wp_def = rospy.get_param('/mission/waypoint', [25.0, 20.0])
        goal    = rospy.get_param('/mission/goal',     [48.0, 13.0])
        map_size = rospy.get_param('/map/size',        [33.0, 50.0])
        obs_raw  = rospy.get_param('/map/obstacles',   [])
        obs      = [list(o) for o in obs_raw]
        via_pts      = [_wp_def]
        _webui_shift = None   # Tidak ada konversi balik ke D8 ITS
        rospy.loginfo("Sumber misi : sim_params.yaml")

    rrt_cfg = rospy.get_param('/rrt', {})
    rrt_p = {
        'maxIter':   int(rrt_cfg.get('maxIter',  800)),
        'stepSize':  float(rrt_cfg.get('stepSize', 1.0)),
        'goalBias':  float(rrt_cfg.get('goalBias', 0.15)),
        'goalTol':   float(rrt_cfg.get('goalTol',  1.0)),
        'rewireRad': float(rrt_cfg.get('rewireRad',3.0)),
    }

    # ── RRT* multi-segment: tiap segmen di-smooth independen ─────────
    # Chaikin + G2CBS keduanya mempertahankan endpoint persis → path dijamin
    # melewati tepat setiap WP tanpa perlu warp atau snap tambahan.
    all_mission_pts = [start] + via_pts + [goal]
    rospy.loginfo(f"=== RRT* planning: {len(all_mission_pts)-1} segmen ===")

    raw_seg_list        = []
    smooth_seg_list     = []   # untuk navigasi (tanpa titik pertama pada seg 1+)
    full_smooth_segs    = []   # segmen penuh termasuk endpoint (untuk display)

    for _si in range(len(all_mission_pts) - 1):
        _seg_s = all_mission_pts[_si]
        _seg_g = all_mission_pts[_si + 1]
        rospy.loginfo(f"=== RRT* Segmen {_si+1}: {[round(v,2) for v in _seg_s]} → "
                      f"{[round(v,2) for v in _seg_g]} ===")
        _seg_raw = rrt_star(_seg_s, _seg_g, obs, map_size, rrt_p, margin)
        raw_seg_list.append(_seg_raw if _si == 0 else _seg_raw[1:])

        rospy.loginfo(f"  Repair → Shortcut → Downsample → Chaikin → G2CBS (segmen {_si+1})")
        _rep  = repair_path_obstacles(_seg_raw, obs, margin)
        _sc   = shortcut_path(_rep, obs, margin, n_iter=800, max_shortcut_m=8.0)
        _down = downsample_path(_sc, min_dist=2.5)
        if len(_down) < 4:
            _slen = float(np.linalg.norm(np.array(_seg_g) - np.array(_seg_s)))
            _n    = max(6, int(_slen / 1.0) + 2)
            _down = np.linspace(np.array(_seg_s, dtype=float),
                                np.array(_seg_g, dtype=float), _n)
        _chai = smooth_path_chaikin(_down, iterations=4)
        _sm   = smooth_path_g2cbs_c2(_chai, n_per_seg=50)
        _sm   = repair_path_obstacles(_sm, obs, margin * 0.7)

        # Paksa endpoint tepat di WP (repair bisa sedikit menggeser)
        _sm[0]  = np.array(_seg_s, dtype=float)
        _sm[-1] = np.array(_seg_g, dtype=float)
        full_smooth_segs.append(_sm)                             # simpan penuh untuk display
        smooth_seg_list.append(_sm if _si == 0 else _sm[1:])

    raw_path_all = np.vstack(raw_seg_list)
    full_path    = np.vstack(smooth_seg_list)

    # Downsample ke 0.3m → ~100-200 titik; lalu Chaikin 2x untuk haluskan kink di junction
    # Urutan ini penting: downsample dulu agar Chaikin tidak meledak ke 99K titik
    full_path = downsample_path(full_path, min_dist=0.3)
    _fp_start = full_path[0].copy()
    _fp_end   = full_path[-1].copy()
    full_path = smooth_path_chaikin(full_path, iterations=2)
    full_path[0]  = _fp_start
    full_path[-1] = _fp_end

    # Repair final pada sambungan antar segmen, lalu snap via-point kembali
    full_path = repair_path_obstacles(full_path, obs, margin * 0.7)
    for _vp in via_pts:
        _vp_arr = np.array(_vp, dtype=float)
        full_path[int(np.argmin(np.linalg.norm(full_path - _vp_arr, axis=1)))] = _vp_arr

    path_curv = compute_path_curvature(full_path)
    _win      = min(500, len(path_curv) // 4)
    path_curv = np.convolve(np.abs(path_curv), np.ones(_win) / _win, mode='same')
    n_wp      = len(full_path)

    raw_len    = float(np.sum(np.linalg.norm(np.diff(raw_path_all, axis=0), axis=1)))
    smooth_len = float(np.sum(np.linalg.norm(np.diff(full_path,    axis=0), axis=1)))
    rospy.loginfo("=" * 45)
    rospy.loginfo(f"  Total RRT* raw     : {raw_len:.2f} m")
    rospy.loginfo(f"  Total G2CBS smooth : {smooth_len:.2f} m")
    rospy.loginfo(f"  Jumlah titik jalur : {n_wp}")
    rospy.loginfo("=" * 45)

    def _make_path_msg(pts):
        msg = Path(); msg.header.frame_id = "map"; msg.header.stamp = rospy.Time.now()
        for pt in pts:
            ps = PoseStamped()
            ps.pose.position.x = float(pt[0]); ps.pose.position.y = float(pt[1])
            msg.poses.append(ps)
        return msg

    pub_path.publish(_make_path_msg(full_path))
    pub_raw.publish(_make_path_msg(raw_path_all))

    # Publish path dalam D8 ITS local coords → web UI (Leaflet map display)
    # Hanya saat webui mode agar koordinat cocok dengan referensi GPS web UI
    _fp_d8 = None
    _rp_d8 = None
    if _webui_shift is not None:
        _ws = _webui_shift
        # Tampilkan full_path — path yang sama persis diikuti USV (Chaikin-smoothed, no kink)
        _fp_disp = full_path
        _fp_d8   = [[round(float(pt[0] + float(_ws[0])), 3),
                     round(float(pt[1] + float(_ws[1])), 3)] for pt in _fp_disp]
        # Raw RRT* path — jumlahnya sudah sedikit, kirim semua
        _rp_d8   = [[round(float(pt[0] + float(_ws[0])), 3),
                     round(float(pt[1] + float(_ws[1])), 3)] for pt in raw_path_all]
        pub_path_json.publish(String(data=json.dumps(_fp_d8)))
        pub_raw_json.publish(String(data=json.dumps(_rp_d8)))
        rospy.loginfo("Path → web UI: smooth=%d pts, raw=%d pts",
                      len(_fp_d8), len(_rp_d8))

    # Path sudah terlihat di web UI — sekarang tunggu tombol Start
    auto_start = rospy.get_param('~auto_start', False)
    if auto_start:
        _ctrl['running'] = True
        pub_state.publish(String(data='running'))
        rospy.loginfo("Auto-start aktif → simulasi langsung dimulai (mode RViz)")
    else:
        pub_state.publish(String(data='ready'))
        rospy.loginfo("=" * 50)
        rospy.loginfo("Path siap di web UI. Tekan 'Start' untuk mulai.")
        rospy.loginfo("=" * 50)
        # Refresh webui_pts setelah planning selesai — cegah WP yang datang SAAT planning
        # (latched re-deliver atau user klik Send to ROS saat RRT* jalan) dianggap "baru"
        webui_pts = _ctrl['webui_waypoints']
        _rate_idle = rospy.Rate(5)
        while not rospy.is_shutdown() and not _ctrl['running']:
            if _ctrl['restart']:
                rospy.signal_shutdown("restart")
                return
            # Jika user Send to ROS lagi dengan WP berbeda → auto restart untuk re-plan
            if _ctrl['webui_waypoints'] is not None and _ctrl['webui_waypoints'] != webui_pts:
                rospy.loginfo("[WP] Waypoint baru terdeteksi — restart untuk re-planning...")
                rospy.signal_shutdown("replan")
                return
            _rate_idle.sleep()

    if rospy.is_shutdown():
        return

    # Publish junction index (indeks full_path terdekat ke via_pts pertama)
    if via_pts:
        _junc_arr = np.linalg.norm(full_path - np.array(via_pts[0]), axis=1)
        pub_junction.publish(Int32(data=int(np.argmin(_junc_arr))))

    # Inisialisasi dynamics & heading awal
    dynamics = USVDynamics()
    # Hitung heading awal dari path (dipakai juga untuk sim_start_offset)
    look_idx = min(1 + 12, n_wp - 1)
    dx_init  = full_path[look_idx][0] - full_path[1][0]
    dy_init  = full_path[look_idx][1] - full_path[1][1]
    dynamics.state[2] = math.atan2(dy_init, dx_init)
    # Posisi awal: tepat di WP1, atau di-offset ke belakang untuk melihat gerakan menuju WP1
    # sim_start_offset hanya berlaku di simulasi (hardware selalu pakai GPS)
    _sim_offset = float(rospy.get_param('/ctrl/sim_start_offset', 0.0))
    if not hardware_mode and _sim_offset > 0.0:
        dynamics.state[0] = float(start[0]) - _sim_offset * math.cos(dynamics.state[2])
        dynamics.state[1] = float(start[1]) - _sim_offset * math.sin(dynamics.state[2])
        rospy.loginfo(f"[SIM] Posisi awal {_sim_offset:.1f}m sebelum WP1 → "
                      f"({dynamics.state[0]:.2f}, {dynamics.state[1]:.2f}), "
                      f"heading={math.degrees(dynamics.state[2]):.1f}°")
    else:
        dynamics.state[0] = float(start[0])
        dynamics.state[1] = float(start[1])

    # Dynamic obstacles — kosongkan jika pakai web UI waypoints
    if webui_pts is not None:
        DYN_OBS = []
        # Set params untuk rviz_visualizer (konversi ke float agar bisa di-marshal)
        rospy.set_param('/usv/webui_mode',   True)
        rospy.set_param('/usv/actual_start', [float(v) for v in start])
        rospy.set_param('/usv/actual_goal',  [float(v) for v in goal])
        rospy.set_param('/usv/actual_via',   [[float(v) for v in pt] for pt in via_pts])
        rospy.set_param('/map/size',         [float(v) for v in map_size])
        rospy.set_param('/usv/coord_shift',  [float(shift[0]), float(shift[1])])
        rospy.loginfo("=== WebUI Mode: RRT* + ILOS + PID + LMPC aktif ===")
        if obs:
            rospy.loginfo("=== %d Static Obstacle akan dihindari oleh RRT* ===", len(obs))

        # Publish static obstacle markers ke RViz (/usv/static_obstacles)
        if obs:
            _obs_ma = MarkerArray()
            for _oi, _o in enumerate(obs):
                _m = Marker()
                _m.header.frame_id = "map"
                _m.header.stamp    = rospy.Time.now()
                _m.ns = "webui_static_obs"; _m.id = _oi
                _m.type = Marker.CYLINDER;  _m.action = Marker.ADD
                _m.pose.position.x    = float(_o[0])
                _m.pose.position.y    = float(_o[1])
                _m.pose.position.z    = 0.15
                _m.pose.orientation.w = 1.0
                _m.scale.x = float(_o[2]) * 2
                _m.scale.y = float(_o[2]) * 2
                _m.scale.z = 0.3
                _m.color.r = 1.0; _m.color.g = 0.5
                _m.color.b = 0.0; _m.color.a = 0.85
                _obs_ma.markers.append(_m)
            pub_static_obs.publish(_obs_ma)
            rospy.loginfo("Published %d obstacle markers → /usv/static_obstacles (RViz)",
                          len(obs))
    else:
        dyn_obs_cfg = rospy.get_param('/dynamic_obstacles', [])
        DYN_OBS = [
            {'x0': float(o['x0']), 'y0': float(o['y0']),
             'r':  float(o['r']),  'vx': float(o['vx']), 'vy': float(o['vy'])}
            for o in dyn_obs_cfg
        ]
        rospy.set_param('/usv/webui_mode', False)

        rospy.loginfo(f"=== Dynamic Obstacles (YAML): {len(DYN_OBS)} ===")

    # ── Auto Dynamic Obs: hitung dari path RRT* (berlaku web UI & YAML) ──
    # auto_dyn_obs=true → obstacle otomatis dari path, collision course terjamin
    # auto_dyn_obs=false → pakai DYN_OBS dari YAML (manual)
    _auto_dyn = rospy.get_param('/auto_dyn_obs', False)
    if _auto_dyn and not hardware_mode:
        _U0_sim = float(rospy.get_param('/ctrl/U0_target', 0.9))

        if _webui_shift is not None:
            # Web UI GPS mode: koordinat dalam derajat (°), bukan meter.
            # 1° lintang ≈ 111 000 m → scale semua param fisik ke degree units.
            _GPS_M = 111000.0
            DYN_OBS = compute_auto_dyn_obs(
                full_path,
                U0_target = _U0_sim  / _GPS_M,  # m/s  → deg/s
                obs_r     = 0.25     / _GPS_M,  # 0.25m → deg
                map_sz    = map_size,
                fractions = (0.33, 0.67),
                side_dist = 100.0    / _GPS_M)  # 100 m → deg  (~0.5-0.7 m/s, terlihat jelas)
            for _o in DYN_OBS:
                _o['r_m'] = 0.25   # radius display dalam meter (untuk Leaflet)
        else:
            # YAML meter mode: koordinat sudah dalam meter, pakai langsung
            DYN_OBS = compute_auto_dyn_obs(
                full_path, _U0_sim, obs_r=0.25, map_sz=map_size,
                fractions=(0.33, 0.67), side_dist=10.0)
            for _o in DYN_OBS:
                _o['r_m'] = 0.25

        rospy.loginfo("=== Auto DynObs (%s): %d obstacle ===",
                      'GPS-deg' if _webui_shift is not None else 'meter', len(DYN_OBS))
    else:
        for _o in DYN_OBS:
            _o['r_m'] = _o.get('r', 0.25)  # YAML: r sudah meter

    for i, o in enumerate(DYN_OBS):
        _ru = 'deg' if (_webui_shift is not None and _auto_dyn) else 'm'
        rospy.loginfo(f"  Obs{i+1}: start=({o['x0']:.6f},{o['y0']:.6f}) "
                      f"v=({o['vx']:.6f},{o['vy']:.6f}) r_display={o.get('r_m',o['r']):.2f}m")

    lmpc_cfg    = rospy.get_param('/lmpc', {})
    usv_p       = rospy.get_param('/usv',  {})
    lmpc_params = dict(lmpc_cfg)
    for k in ['A2', 'A12', 'A16', 'A18', 'A19']:
        if usv_p.get(k) is not None:
            lmpc_params[k] = float(usv_p[k])

    lmpc = LMPCController(lmpc_params)
    rospy.loginfo(f"=== LMPC Initialized: N={lmpc.N}, Nc={lmpc.Nc}, "
                  f"d_safe={lmpc.d_safe}m, d_warn={lmpc.d_warn}m ===")

    current_mode  = 'GLOBAL'
    mode_log_list = []
    min_dist_obs  = 999.0
    cte           = 0.0
    psi_e         = 0.0

    controller = USVController()
    controller.psi_d_filtered = dynamics.state[2]

    dt             = 0.05
    rate           = rospy.Rate(1.0 / dt)
    t              = 0.0
    wp_idx         = 1
    in_terminal    = False
    goal_reached   = False   # flag agar tidak repeat publish saat USV sudah di goal
    # Track semua WP: start (WP1) + via_pts (WP2,...) → goal dicatat terpisah
    # Dengan ini: WP1=start, WP2=via, WP3=goal → sesuai tampilan Web UI & wp_monitor
    _track_pts     = [list(start)] + [list(pt) for pt in via_pts]
    _via_track_idx = 0
    # Track posisi TERDEKAT ke via-point (bukan saat pertama masuk radius)
    _wp_min = {'inside': False, 'dist': float('inf'),
               'x': None, 'y': None, 't': None}
    _goal_min_dist = float('inf')   # tracking jarak minimum ke goal sepanjang misi

    ctrl_cfg    = rospy.get_param('/ctrl', {})
    WP_RADIUS   = float(ctrl_cfg.get('WP_RADIUS',   2.0))
    GOAL_TOL    = float(ctrl_cfg.get('GOAL_TOL',    2.0))
    # GOAL_RADIUS: zona terminal menuju goal (mulai ramp-down kecepatan).
    # Terpisah dari WP_RADIUS agar via-point detection tidak ikut membesar.
    # Harus > GOAL_TOL supaya ada ruang ramp-down sebelum berhenti.
    GOAL_RADIUS = float(ctrl_cfg.get('GOAL_RADIUS', 3.0))

    log_data = []
    dist_goal = math.hypot(dynamics.state[0] - goal[0], dynamics.state[1] - goal[1])

    if hardware_mode:
        if _webui_shift is None:
            rospy.logwarn("[HW Mode] hardware_mode tanpa Web UI waypoints — "
                          "pastikan koordinat GPS sinkron dengan sim_params!")
        rospy.loginfo("[HW Mode] Menunggu GPS pertama...")
        _hw_wait = rospy.Rate(10)
        _gps_wait_timeout = 3.0    # tunggu maksimal 3 detik (cepat masuk main loop)
        _gps_wait_start   = time()
        while not rospy.is_shutdown() and (_gps['x'] is None or _gps['yaw'] is None):
            if time() - _gps_wait_start > _gps_wait_timeout:
                rospy.logwarn("[HW Mode] GPS timeout — gunakan posisi dummy (0,0) untuk test")
                if _gps['x']   is None: _gps['x'] = 0.0
                if _gps['y']   is None: _gps['y'] = 0.0
                if _gps['yaw'] is None: _gps['yaw'] = 0.0
                break
            _hw_wait.sleep()

        if not rospy.is_shutdown():
            _sx = _webui_shift[0] if _webui_shift is not None else 0.0
            _sy = _webui_shift[1] if _webui_shift is not None else 0.0
            dynamics.state[0] = _gps['x'] - _sx
            dynamics.state[1] = _gps['y'] - _sy
            dynamics.state[2] = _gps['yaw']
            rospy.loginfo(f"[HW Mode] GPS aktif: algo_pos=({dynamics.state[0]:.2f}, "
                          f"{dynamics.state[1]:.2f}), yaw={math.degrees(dynamics.state[2]):.1f}°")

    rospy.loginfo("=== Memulai Simulasi 4-DOF USV ===")

    while not rospy.is_shutdown():
        # Cek perintah Stop/Restart dari web UI
        if _ctrl['restart']:
            pub_state.publish(String(data='idle'))
            rospy.signal_shutdown("restart")
            return
        if not _ctrl['running']:
            pub_state.publish(String(data='stopped'))
            pub_cmd.publish(Twist())   # pastikan motor berhenti saat stopped
            rate.sleep()
            continue

        if hardware_mode and _gps['x'] is not None and _gps['y'] is not None:
            _sx = _webui_shift[0] if _webui_shift is not None else 0.0
            _sy = _webui_shift[1] if _webui_shift is not None else 0.0
            gps_age = time() - _gps_ts['t']
            if gps_age < GPS_STALE_THRESHOLD:
                # GPS fresh: blend posisi DR → GPS secara halus (recovery 1 detik)
                _dr['blend'] = min(1.0, _dr['blend'] + dt / 1.0)
                alpha = _dr['blend']
                gps_x = _gps['x'] - _sx
                gps_y = _gps['y'] - _sy
                dynamics.state[0] = alpha * gps_x + (1.0 - alpha) * dynamics.state[0]
                dynamics.state[1] = alpha * gps_y + (1.0 - alpha) * dynamics.state[1]
                if _dr['active']:
                    _dr['active']    = False
                    _dr['duration']  = 0.0
                    _dr['reliable']  = True
                    rospy.loginfo("[DR] GPS kembali (age=%.2fs) — koreksi posisi ke GPS", gps_age)
            else:
                # GPS freeze: aktifkan dead reckoning
                if not _dr['active']:
                    _dr['active'] = True
                    _dr['blend']  = 0.0
                    rospy.logwarn("[DR] GPS freeze (%.1fs) — dead reckoning aktif", gps_age)
                # Posisi dipropagasi oleh dynamics.step() di bawah (setelah cmd dikirim)
        if hardware_mode and _gps['yaw'] is not None:
            dynamics.state[2] = _gps['yaw']   # kompas tetap dipakai meski GPS pos freeze

        state = dynamics.state
        x, y, psi, phi, u, v, r, p = state

        MAX_SIM_TIME = float(ctrl_cfg.get('max_sim_time', 70.0))
        if t >= MAX_SIM_TIME:
            rospy.logwarn(f">>> TIMEOUT {MAX_SIM_TIME:.0f}s pada t={t:.1f}s | "
                          f"pos=({x:.1f},{y:.1f}) | dist_goal={dist_goal:.2f}m")
            if hardware_mode:
                # Hardware: jangan shutdown — motor berhenti, node tetap hidup
                pub_cmd.publish(Twist())
                pub_state.publish(String(data='stopped'))
                _ctrl['running'] = False
                rospy.logwarn("[HW] Timeout — motor berhenti. Tekan Restart untuk misi baru.")
            else:
                dynamics.step(np.array([0.0, 0.0, 0.0, 0.0]), dt)
                pub_pose.publish(Pose2D(x=dynamics.state[0], y=dynamics.state[1],
                                       theta=dynamics.state[2]))
                save_and_plot_results(log_data)
                rospy.signal_shutdown("Timeout")
                break

        dist_goal = math.hypot(x - goal[0], y - goal[1])
        if dist_goal < _goal_min_dist:
            _goal_min_dist = dist_goal
        # Guard t > 10.0: cegah false positive GPS drift di detik-detik awal
        if dist_goal < GOAL_TOL and t > 10.0 and not goal_reached:
            goal_reached = True
            rospy.loginfo(f">>> GOAL TERCAPAI pada t = {t:.1f}s")
            _shift_g = _webui_shift if _webui_shift is not None else np.array([0.0, 0.0])
            _tgt_gx  = round(float(goal[0] + _shift_g[0]), 3)
            _tgt_gy  = round(float(goal[1] + _shift_g[1]), 3)
            _act_gx  = round(float(x + _shift_g[0]), 3)
            _act_gy  = round(float(y + _shift_g[1]), 3)
            pub_wp_reach.publish(String(data=json.dumps({
                'wp_index':    len(via_pts) + 2,   # +2 karena start (WP1) ikut dihitung
                'method':      'normal',            # goal selalu "normal" — masuk GOAL_TOL
                'target_x':    _tgt_gx,
                'target_y':    _tgt_gy,
                'actual_x':    _act_gx,
                'actual_y':    _act_gy,
                'error_x':     round(_act_gx - _tgt_gx, 3),
                'error_y':     round(_act_gy - _tgt_gy, 3),
                'error_dist':  round(float(_goal_min_dist), 3),
                'elapsed_time': round(float(t), 1),
                'timestamp':   rospy.Time.now().to_sec(),
            })))
            if hardware_mode:
                # Hardware: motor berhenti, node tetap hidup — tidak restart ke PATH READY
                pub_cmd.publish(Twist())
                pub_state.publish(String(data='stopped'))
                _ctrl['running'] = False
                rospy.loginfo("[HW] Goal tercapai — motor berhenti. Tekan Restart untuk misi baru.")
            else:
                dynamics.step(np.array([0.0, 0.0, 0.0, 0.0]), dt)
                pub_pose.publish(Pose2D(x=dynamics.state[0], y=dynamics.state[1],
                                       theta=dynamics.state[2]))
                save_and_plot_results(log_data)
                rospy.signal_shutdown("Selesai")
                break

        # Tracking semua via-point — catat posisi TERDEKAT (minimum distance)
        # Mendukung 2 mode deteksi:
        #   [normal] kapal masuk zona WP_RADIUS lalu keluar → catat titik terdekat
        #   [bypass] kapal lebih dekat ke WP berikutnya → WP ini otomatis dilewati
        #            Guard t > 5.0s: cegah bypass palsu akibat GPS drift saat idle
        _shift = _webui_shift if _webui_shift is not None else np.array([0.0, 0.0])
        while _via_track_idx < len(_track_pts):
            _cur_via = _track_pts[_via_track_idx]
            dist_wp  = math.hypot(x - _cur_via[0], y - _cur_via[1])

            # Selalu update posisi terdekat yang pernah dicapai
            if dist_wp < _wp_min['dist']:
                _wp_min.update({'dist': dist_wp, 'x': x, 'y': y, 't': t})

            if dist_wp < WP_RADIUS:
                if not _wp_min['inside']:
                    # Pertama masuk radius: reset controller untuk segmen berikutnya
                    _wp_min['inside'] = True
                    controller.beta_hat = 0.0
                    controller.eInt_psi = 0.0
                    controller.eInt_u   = 0.0

            # Deteksi: normal (masuk+keluar zona) atau bypass (lebih dekat ke WP berikutnya)
            _nxt_idx  = _via_track_idx + 1
            _nxt_pt   = _track_pts[_nxt_idx] if _nxt_idx < len(_track_pts) else goal
            _dist_nxt = math.hypot(x - _nxt_pt[0], y - _nxt_pt[1])

            _normal_exit = _wp_min['inside'] and dist_wp > _wp_min['dist'] + 0.3
            _bypass      = (not _wp_min['inside']) and (_dist_nxt < dist_wp) and (t > 5.0) and (_wp_min['dist'] < WP_RADIUS * 2.5)

            if _normal_exit or _bypass:
                _bx = _wp_min['x']; _by = _wp_min['y']
                _bd = _wp_min['dist']; _bt = _wp_min['t']
                _label = "bypass" if _bypass else "normal"
                rospy.loginfo(f">>> WP {_via_track_idx+1}/{len(_track_pts)} "
                              f"[{_label}] t={_bt:.1f}s dist_min={_bd:.3f}m")
                _tgt_d8x = round(float(_cur_via[0] + _shift[0]), 3)
                _tgt_d8y = round(float(_cur_via[1] + _shift[1]), 3)
                _act_d8x = round(float(_bx + _shift[0]), 3)
                _act_d8y = round(float(_by + _shift[1]), 3)
                pub_wp_reach.publish(String(data=json.dumps({
                    'wp_index':    _via_track_idx + 1,
                    'method':      _label,   # "normal" = masuk zona, "bypass" = dilewati
                    'target_x':    _tgt_d8x,
                    'target_y':    _tgt_d8y,
                    'actual_x':    _act_d8x,
                    'actual_y':    _act_d8y,
                    'error_x':     round(_act_d8x - _tgt_d8x, 3),
                    'error_y':     round(_act_d8y - _tgt_d8y, 3),
                    'error_dist':  round(float(_bd) if math.isfinite(_bd) else 999.0, 3),
                    'elapsed_time': round(float(_bt), 1),
                    'timestamp':   rospy.Time.now().to_sec(),
                })))
                _via_track_idx += 1
                _wp_min = {'inside': False, 'dist': float('inf'),
                           'x': None, 'y': None, 't': None}
            else:
                break  # masih tracking WP ini, tunggu iterasi berikutnya

        search_end = min(wp_idx + 100, n_wp)
        dists_near = [math.hypot(full_path[i][0]-x, full_path[i][1]-y)
                      for i in range(wp_idx, search_end)]
        new_idx    = wp_idx + int(np.argmin(dists_near))
        if new_idx >= wp_idx:
            wp_idx = new_idx

        curv_now  = abs(path_curv[min(wp_idx, len(path_curv)-1)])
        lookahead = max(3.0, 5.0 - 2.0 * curv_now)
        idx_next  = wp_idx
        for i in range(wp_idx, n_wp):
            if math.hypot(full_path[i][0]-x, full_path[i][1]-y) >= lookahead:
                idx_next = i; break
        if idx_next == wp_idx:
            idx_next = min(wp_idx + 30, n_wp - 1)

        wp_prev = full_path[wp_idx]
        wp_next = full_path[idx_next]

        # U0_target: pakai speed dari slider web UI jika ada, fallback ke sim_params
        _U0_cfg     = float(ctrl_cfg.get('U0_target',       0.5))
        U0_target   = (_ctrl['speed'] if _ctrl['speed'] is not None else _U0_cfg)
        curv_thresh = float(ctrl_cfg.get('U0_curv_thresh', 0.08))
        # curv_speed skala proporsional dengan U0_target (jaga rasio dari sim_params)
        _U0_curv_base = float(ctrl_cfg.get('U0_curv_speed', 0.35))
        _U0_base      = max(float(ctrl_cfg.get('U0_target',  0.5)), 0.01)
        curv_speed    = max(0.05, U0_target * (_U0_curv_base / _U0_base))
        curv_end    = min(wp_idx + 120, n_wp)
        future_curv = float(np.max(np.abs(path_curv[wp_idx:curv_end]))) \
                      if wp_idx < curv_end else 0.0

        if dist_goal < GOAL_RADIUS and not in_terminal:
            in_terminal = True
            controller.beta_hat = 0.0
            controller.eInt_psi = 0.0
            controller.eInt_u   = 0.0

        if dist_goal < GOAL_TOL:
            target_U0 = 0.0
            controller.eInt_u = 0.0
        elif in_terminal:
            # Ramp-down: kecepatan turun dari GOAL_RADIUS (mulai) ke GOAL_TOL (berhenti)
            target_U0 = max(0.0, U0_target * math.sqrt(
                max(0.0, dist_goal - GOAL_TOL) / max(1e-3, GOAL_RADIUS)))
        elif dist_goal < 10.0:
            target_U0 = max(0.0, U0_target * math.sqrt(
                max(0.0, dist_goal - GOAL_TOL) / 10.0))
        elif future_curv > curv_thresh:
            target_U0 = curv_speed
        else:
            target_U0 = U0_target

        # ── LMPC + ILOS ────────────────────────────────────────────
        # Hardware mode: update DYN_OBS dari kamera (live data via /mission/dynamic_obstacles)
        # Simulasi    : DYN_OBS sudah di-set dari YAML atau auto_dyn_obs
        if hardware_mode and _ctrl['dyn_obs_live']:
            DYN_OBS = _ctrl['dyn_obs_live']

        obs_now = get_obstacle_states(DYN_OBS, t)
        obs_status, min_dist_obs = lmpc.check_obstacles(state, obs_now)

        # LMPC aktif di SIMULASI maupun HARDWARE:
        # - Simulasi  : _webui_shift is None  → obs dari YAML / auto_dyn_obs
        # - Hardware  : _webui_shift not None → obs dari kamera (/mission/dynamic_obstacles)
        #   Syarat hardware: harus ada obs live dari kamera (DYN_OBS tidak kosong)
        _lmpc_disable = rospy.get_param('/lmpc_disable', False)
        _has_dyn_obs  = bool(DYN_OBS)
        lmpc_should_activate = (
            not _lmpc_disable
            and _has_dyn_obs
            and t > 4.0
            and dist_goal > float(ctrl_cfg.get('GOAL_TOL', 1.5)) * 2
            and (
                obs_status in ['WARN', 'CRITICAL']
                or (current_mode != 'GLOBAL' and min_dist_obs < lmpc.d_exit)
            )
        )

        psi_lmpc = None
        TX_lmpc  = None

        if lmpc_should_activate:
            static_obs_for_lmpc = [
                (float(o[0]), float(o[1]), float(o[2]), 0.0, 0.0) for o in obs
            ]
            Tcmd_lmpc, lmpc_mode, lmpc_info = lmpc.solve(
                state      = state,
                wp_prev    = wp_prev,
                wp_next    = wp_next,
                obstacles  = obs_now,
                target_u   = target_U0,
                full_path  = full_path,
                wp_idx     = wp_idx,
                dist_goal  = dist_goal,
                static_obs = static_obs_for_lmpc,
            )
            if Tcmd_lmpc is not None:
                psi_lmpc = lmpc_info.get('psi_opt')
                TX_lmpc  = float(Tcmd_lmpc[0])
                if 'ref_traj' in lmpc_info and 'opt_traj' in lmpc_info:
                    pub_local_ref.publish(_make_path_msg(lmpc_info['ref_traj']))
                    pub_local_opt.publish(_make_path_msg(lmpc_info['opt_traj']))
                if len(mode_log_list) == 0 or mode_log_list[-1][1] != lmpc_mode:
                    mode_log_list.append((t, lmpc_mode, min_dist_obs))
                    side_str = lmpc_info.get('avoid_side', 'N/A')
                    if lmpc_mode == 'LMPC_AVOID':
                        rospy.logwarn(
                            f"[t={t:.1f}s] HINDARI | sisi={side_str} | "
                            f"obs_dist={min_dist_obs:.2f}m")
                    elif lmpc_mode == 'LMPC_RETURN':
                        rospy.loginfo(
                            f"[t={t:.1f}s] RETURN ke jalur | "
                            f"obs_dist={min_dist_obs:.2f}m")

        if psi_lmpc is not None:
            controller.psi_d_filtered = float(psi_lmpc)
            if lmpc_mode == 'LMPC_AVOID':
                controller.filt_r = 0.0

        Tcmd, cte, psi_e, psi_d = controller.compute_control(
            state, wp_prev, wp_next, dt, t, dist_goal, target_U0,
            lmpc_mode=current_mode)

        if TX_lmpc is not None:
            Tcmd[0]      = float(np.clip(TX_lmpc, lmpc.TX_min, lmpc._TX_SOLVER_MAX))
            current_mode = lmpc_mode
        else:
            prev_mode    = current_mode
            current_mode = 'GLOBAL'
            if prev_mode != 'GLOBAL':
                lmpc.reset()
                controller.eInt_psi *= 0.3
                controller.filt_r = 0.0
                _psi_path = math.atan2(
                    float(wp_next[1]) - float(wp_prev[1]),
                    float(wp_next[0]) - float(wp_prev[0]))
                _psi_now  = float(state[2])
                _delta    = (_psi_path - _psi_now + math.pi) % (2*math.pi) - math.pi
                _psi_reset = _psi_now + float(np.clip(_delta, -math.radians(15), math.radians(15)))
                controller.psi_d_filtered = _psi_reset
                mode_log_list.append((t, 'GLOBAL', min_dist_obs))
                rospy.loginfo(
                    f"[t={t:.1f}s] KEMBALI KE GLOBAL | obs_dist={min_dist_obs:.2f}m")

        # Publish mode ke web UI setiap iterasi
        pub_mode.publish(String(data=current_mode))

        if hardware_mode:
            # ── Kirim m/s langsung ke differential_control ──
            # speed_to_pwm() mengharapkan m/s (0..max_speed_mps), bukan persentase.
            # U0_max di YAML berfungsi sebagai cap keamanan.
            MAX_SPD    = float(ctrl_cfg.get('U0_max', 1.0))
            speed_norm = float(np.clip(target_U0, 0.0, MAX_SPD))

            # Rudder menggunakan psi_e (heading error, radians), BUKAN Tcmd[3]=TK (torsi roll)
            # Skala: error max ±20° → defleksi rudder max ±40°
            PSI_E_MAX    = math.radians(20.0)   # batas clamp error heading dari controller
            RUDDER_MAX   = math.radians(float(ctrl_cfg.get('rudder_max_deg', 40.0)))
            rudder_angle = float(np.clip(psi_e, -PSI_E_MAX, PSI_E_MAX)) \
                           * (RUDDER_MAX / PSI_E_MAX)

            # Auto-timeout obstacle flag: jika sudah >2 detik tidak ada deteksi baru,
            # anggap obstacle sudah lewat dan path_planning kembali aktif.
            # Ini mencegah path_planning stuck-pause jika pesan False dari YOLO hilang/terlambat.
            _OBS_TIMEOUT = 2.0
            if _obstacle['detected'] and (time() - _obstacle['last_seen']) > _OBS_TIMEOUT:
                _obstacle['detected'] = False
                rospy.loginfo("[HW Mode] Obstacle timeout %.1fs — path_planning resume",
                              _OBS_TIMEOUT)

            # Jika obstacle terdeteksi → JANGAN publish, biarkan obstacle_avoidance.py
            # yang mengambil kendali via topik yang sama (/autonomy/pathfollowing).
            if _obstacle['detected']:
                pass   # obstacle_avoidance.py sedang aktif, path_planning diam dulu
            else:
                cmd_msg = Twist()
                cmd_msg.linear.x  = speed_norm    # m/s langsung (0..U0_max)
                cmd_msg.angular.z = rudder_angle  # radians, ±RUDDER_MAX (sudut kemudi fisik)
                pub_cmd.publish(cmd_msg)

            # Publish control state → monitoring_publisher.py (hardware mode)
            # Data ini digabung ke /telemetry/nav_status agar ter-record oleh web_ui
            _ctrl_state_data = {
                'psi_d_deg':  round(math.degrees(psi_d), 1),
                'psi_e_deg':  round(math.degrees(psi_e), 2),
                'rudder_deg': round(math.degrees(rudder_angle), 1),
                'target_v':   round(float(target_U0), 2),
                'goal_dist':  round(float(dist_goal), 2),
                'obs_dist':   round(float(min_dist_obs)
                                    if math.isfinite(min_dist_obs) else 999.0, 2),
                'dr_active':  bool(_dr['active']),
            }
            pub_ctrl_state.publish(String(data=json.dumps(_ctrl_state_data)))

            # Dead reckoning: propagasi posisi saat GPS freeze
            if _dr['active']:
                _dr['duration'] += dt
                if _dr['duration'] <= MAX_DR_DURATION:
                    # DR masih dalam batas waktu — posisi masih bisa dipercaya
                    dynamics.step(Tcmd, dt)
                    U0_MAX_HW = float(ctrl_cfg.get('U0_max', 1.5))
                    if dynamics.state[4] > U0_MAX_HW:
                        dynamics.state[4] = U0_MAX_HW
                    PHI_CLAMP_HW = math.radians(20)
                    if abs(dynamics.state[3]) > PHI_CLAMP_HW:
                        dynamics.state[3] = math.copysign(PHI_CLAMP_HW, dynamics.state[3])
                        dynamics.state[7] *= 0.5
                    if not _dr['reliable']:
                        _dr['reliable'] = True
                else:
                    # DR melebihi batas — posisi tidak reliable, beku di titik terakhir DR
                    if _dr['reliable']:
                        _dr['reliable'] = False
                        rospy.logwarn_throttle(5.0,
                            "[DR] Durasi DR %.1fs > max %.1fs — posisi tidak reliable, "
                            "beku di estimasi terakhir. Tunggu GPS kembali.",
                            _dr['duration'], MAX_DR_DURATION)
        else:
            dynamics.step(Tcmd, dt)

            U_MAX_HARD = 1.0
            if dynamics.state[4] > U_MAX_HARD:
                dynamics.state[4] = U_MAX_HARD

            PHI_CLAMP = math.radians(20)
            if abs(dynamics.state[3]) > PHI_CLAMP:
                dynamics.state[3] = math.copysign(PHI_CLAMP, dynamics.state[3])
                dynamics.state[7] *= 0.5

        # Republish smooth path setiap 5 detik agar selalu tampil di web UI
        # (termasuk saat running dan setelah respawn/reconnect)
        if _fp_d8 is not None and int(t / 5.0) != int((t - dt) / 5.0):
            pub_path_json.publish(String(data=json.dumps(_fp_d8)))
            if _rp_d8 is not None:
                pub_raw_json.publish(String(data=json.dumps(_rp_d8)))

        # Log posisi setiap 5 detik sepanjang simulasi
        # Frame: GPS-local space (sama dengan Web UI) jika webui_mode, else algorithm space
        if _webui_shift is not None:
            _xl = x + float(_webui_shift[0])
            _yl = y + float(_webui_shift[1])
        else:
            _xl, _yl = x, y
        rospy.loginfo_throttle(5.0, f"[POS] t={t:.1f}s x={_xl:.2f} y={_yl:.2f} "
                                    f"dist_goal={dist_goal:.2f}m")
        log_data.append([
            t,
            math.degrees(psi),
            math.degrees(psi_e),
            cte,
            u, v,
            math.degrees(r),
            Tcmd[2],
            math.degrees(phi),
            math.degrees(p),
            current_mode,
            min_dist_obs,
        ])

        pub_pose.publish(Pose2D(x=dynamics.state[0],
                                y=dynamics.state[1],
                                theta=dynamics.state[2]))

        # Publish posisi obs dinamis saat ini → web UI (dalam koordinat D8 ITS / GPS + algo x,y)
        if DYN_OBS and _webui_shift is not None:
            _ws = _webui_shift
            _dyn_json = [
                {'lat': round(float(o['x0'] + o['vx']*t + _ws[0]), 6),
                 'lng': round(float(o['y0'] + o['vy']*t + _ws[1]), 6),
                 'x':   round(float(o['x0'] + o['vx']*t), 6),
                 'y':   round(float(o['y0'] + o['vy']*t), 6),
                 'vx':  round(float(o['vx']), 6),
                 'vy':  round(float(o['vy']), 6),
                 'r':   float(o.get('r_m', o['r'])),  # meter untuk Leaflet circle
                 'id':  i}
                for i, o in enumerate(DYN_OBS)
            ]
            pub_dyn_obs_json.publish(String(data=json.dumps(_dyn_json)))

        # Publish posisi ke web UI (simulasi saja; hardware pakai boat_tf.py)
        if not hardware_mode and _webui_shift is not None:
            _d8x = dynamics.state[0] + _webui_shift[0]
            _d8y = dynamics.state[1] + _webui_shift[1]
            pub_tf_pose.publish(Point(x=_d8x, y=_d8y, z=0.0))
            pub_tf_yaw.publish(Float64(data=float(dynamics.state[2])))

        # Publish telemetry simulasi → NavigationMonitor web UI (Record Data bisa bekerja)
        # Di hardware, monitoring_publisher.py yang handle pakai data MAVROS asli
        # Publish CTE ke topik dedicated — dipakai oleh Web UI (simulasi & hardware)
        pub_cte.publish(Float64(data=float(cte)))

        # Tentukan sumber posisi untuk logging & CSV
        if hardware_mode:
            if _dr['active']:
                _pos_src = 'DR_uncertain' if not _dr['reliable'] else 'DR'
            else:
                _pos_src = 'GPS'
        else:
            _pos_src = 'SIM'
        pub_pos_source.publish(String(data=_pos_src))

        if not hardware_mode:
            _psi_e_max  = math.radians(20.0)
            _rudder_max = math.radians(float(ctrl_cfg.get('rudder_max_deg', 40.0)))
            _rudder_sim = float(np.clip(psi_e, -_psi_e_max, _psi_e_max)) \
                          * (_rudder_max / _psi_e_max)
            _tel = {
                'sog':          round(float(u),                        2),
                'cog':          round(float(math.degrees(psi)) % 360,  1),
                'heading':      round(float(math.degrees(psi)) % 360,  1),
                'ground_speed': round(float(math.hypot(u, v)),         2),
                'surge':        round(float(u),                        3),
                'sway':         round(float(v),                        3),
                'cte':          round(float(cte),                      3),
                'roll':         round(float(math.degrees(phi)),        1),
                'pitch':        0.0,
                'yaw':          round(float(math.degrees(psi)),        1),
                'mode':         current_mode,
                'obs_dist':     round(float(min_dist_obs) if math.isfinite(min_dist_obs) else 999.0, 2),
                'sim_t':        round(float(t), 1),
                'pos_source':   _pos_src,
                'psi_d_deg':    round(math.degrees(psi_d),       1),
                'psi_e_deg':    round(math.degrees(psi_e),       2),
                'rudder_deg':   round(math.degrees(_rudder_sim), 1),
                'target_v':     round(float(target_U0),          2),
                'goal_dist':    round(float(dist_goal),          2),
                'dr_active':    False,
            }
            pub_telemetry.publish(String(data=json.dumps(_tel)))

        # Publish jarak ke WP saat ini yang sedang dikejar
        # _track_pts = [start, via...], _via_track_idx: WP1→WP2→... lalu goal
        if _via_track_idx < len(_track_pts):
            _tgt_wp = _track_pts[_via_track_idx]
        else:
            _tgt_wp = goal
        pub_dist.publish(Float64(data=math.hypot(x - _tgt_wp[0], y - _tgt_wp[1])))

        publish_dynamic_obstacles(pub_dyn_obs, DYN_OBS, t)
        t += dt
        rate.sleep()


if __name__ == '__main__':
    try:
        main_ros_loop()
    except rospy.ROSInterruptException:
        pass
