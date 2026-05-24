#!/usr/bin/env python3
"""
WP Monitor — tampilkan tabel akumulasi WP reached (target, actual, error, waktu tempuh)
Jalankan di terminal terpisah SEBELUM menekan Start:
  python3 wp_monitor.py
"""
import rospy
import json
import os
from std_msgs.msg import String


COL = {
    'reset':  '\033[0m',
    'header': '\033[1;36m',
    'row':    '\033[0m',
    'good':   '\033[1;32m',
    'warn':   '\033[1;33m',
    'bad':    '\033[1;31m',
}

wp_log = []


def _color_err(val, warn=1.5, bad=3.0):
    if abs(val) < warn:
        return COL['good']
    elif abs(val) < bad:
        return COL['warn']
    return COL['bad']


def print_table():
    os.system('clear')
    print(COL['header'] +
          "╔══════╦═══════════════════════╦═══════════════════════╦══════════════════╦════════════╦══════════╗" +
          COL['reset'])
    print(COL['header'] +
          "║  WP  ║   Target (x, y)       ║   Actual (x, y)       ║  Error (x, y)    ║  Dist (m)  ║  t (s)   ║" +
          COL['reset'])
    print(COL['header'] +
          "╠══════╬═══════════════════════╬═══════════════════════╬══════════════════╬════════════╬══════════╣" +
          COL['reset'])

    for d in wp_log:
        cx = _color_err(d['error_x'])
        cy = _color_err(d['error_y'])
        cd = _color_err(d['error_dist'])
        et = d.get('elapsed_time', None)
        et_str = f"{et:>7.1f}" if et is not None else "    N/A"

        print(
            f"║ {d['wp_index']:^4} ║ "
            f"({d['target_x']:>9.3f},{d['target_y']:>9.3f}) ║ "
            f"({d['actual_x']:>9.3f},{d['actual_y']:>9.3f}) ║ "
            f"{cx}({d['error_x']:>+6.3f},{d['error_y']:>+6.3f}){COL['reset']} ║ "
            f"{cd}{d['error_dist']:>9.3f}{COL['reset']} ║"
            f"{et_str}s  ║"
        )

    print(COL['header'] +
          "╚══════╩═══════════════════════╩═══════════════════════╩══════════════════╩════════════╩══════════╝" +
          COL['reset'])
    print(f"\n  Total WP tercapai: {COL['good']}{len(wp_log)}{COL['reset']}")

    if wp_log:
        dists = [d['error_dist'] for d in wp_log]
        avg   = sum(dists) / len(dists)
        mx    = max(dists)
        times = [d['elapsed_time'] for d in wp_log if 'elapsed_time' in d]
        print(f"  Error jarak rata-rata : {_color_err(avg)}{avg:.3f} m{COL['reset']}")
        print(f"  Error jarak maksimum  : {_color_err(mx)}{mx:.3f} m{COL['reset']}")
        if times:
            print(f"  Waktu tempuh WP1      : {COL['header']}{times[0]:.1f} s{COL['reset']}")
            if len(times) > 1:
                intervals = [times[i] - times[i-1] for i in range(1, len(times))]
                avg_int   = sum(intervals) / len(intervals)
                print(f"  Interval antar WP     : {COL['header']}{avg_int:.1f} s{COL['reset']} (rata-rata)")

    print(f"\n  {COL['header']}Menunggu WP berikutnya...{COL['reset']}  (Ctrl+C untuk keluar)")


def cb(msg):
    try:
        d = json.loads(msg.data)
        wp_log.append(d)
        print_table()
    except Exception as e:
        rospy.logerr(f"Parse error: {e}")


def main():
    rospy.init_node('wp_monitor', anonymous=True)
    rospy.Subscriber('/autonomy/mission_manager/wp_reached', String, cb)
    print("WP Monitor siap — menunggu misi dimulai...")
    print("PENTING: jalankan monitor ini SEBELUM menekan Start di web UI.\n")
    rospy.spin()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
