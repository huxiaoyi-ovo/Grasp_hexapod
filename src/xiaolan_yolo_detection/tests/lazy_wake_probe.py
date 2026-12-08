#!/usr/bin/env python3
"""Wake-latency probe for the lazy perception chain (diagnostics only).

Launch the normal full_mission set, then run this against the same master and
start approach / spin_search runs (joystick LB, or the mission sequencer). For
each run it records, relative to the moment /grasp_hexapod/mode_status turns
"running" for spin_search/approach:
  first_status_s - first /xiaolan/perception_status message
  first_target_s - first /xiaolan/target with detected=true
  first_tag_s    - first /xiaolan/tag_detections (only with --tag)

The probe subscribes only small /xiaolan/* topics plus mode_status. Those
subscriptions themselves count as demand: during a run the BT node subscribes
the same topics anyway, so the measurement is representative. For idle-chain
CPU use resource_profile.py --proc-only instead (that mode subscribes nothing).

Manual usage (robot standing, joystick LB starts the runs):
  python3 src/xiaolan_yolo_detection/tests/lazy_wake_probe.py \
      --out /tmp/wake.json --runs 10
Pass --tag when the AprilTag detector may be stopped on demand (step 2).
"""
import argparse
import json
import sys
import threading
import time

import rospy
from grasp_hexapod_msgs.msg import ModeStatus
from xiaolan_yolo_detection.msg import PerceptionStatus, XiaolanTarget

DEMAND_MODES = ('spin_search', 'approach')


def pct(values, q):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(q * len(ordered)))]


class WakeProbe:
    def __init__(self, cooldown_s, tag):
        self.cooldown = cooldown_s
        self.lock = threading.Lock()
        self.runs = []
        self.incomplete = 0
        self.active = None
        self.last_start = -1e9
        self.subs = [
            rospy.Subscriber('/grasp_hexapod/mode_status', ModeStatus,
                             self.on_mode, queue_size=10),
            rospy.Subscriber('/xiaolan/perception_status', PerceptionStatus,
                             self.on_status, queue_size=10),
            rospy.Subscriber('/xiaolan/target', XiaolanTarget,
                             self.on_target, queue_size=10),
        ]
        if tag:
            from apriltag_ros.msg import AprilTagDetectionArray
            self.subs.append(rospy.Subscriber('/xiaolan/tag_detections',
                                              AprilTagDetectionArray,
                                              self.on_tag, queue_size=10))

    # --- mode_status drives the run windows ---------------------------------
    def on_mode(self, msg):
        now = time.monotonic()
        with self.lock:
            if msg.status == 'paused':
                # BT hold lease: the run is frozen, keep the window open.
                return
            if msg.mode in DEMAND_MODES and msg.status == 'running':
                if self.active is not None and self.active['mode'] == msg.mode:
                    return  # 1 Hz heartbeat of the same run
                self._finish_locked()  # preempted transition: close the old window
                if now - self.last_start < self.cooldown:
                    return
                self.last_start = now
                self.active = dict(mode=msg.mode, started_wall=time.time(),
                                   t0=now, first_status_s=None,
                                   first_target_s=None, first_tag_s=None)
                return
            # Terminal status (success/failed/preempted) or another mode.
            self._finish_locked()

    def _finish_locked(self):
        run = self.active
        self.active = None
        if run is None:
            return
        run.pop('t0', None)
        self.runs.append(run)

    # --- perception outputs ------------------------------------------------
    def on_status(self, msg):
        with self.lock:
            if self.active is not None and self.active['first_status_s'] is None:
                self.active['first_status_s'] = time.monotonic() - self.active['t0']

    def on_target(self, msg):
        with self.lock:
            if self.active is not None and msg.detected and self.active['first_target_s'] is None:
                self.active['first_target_s'] = time.monotonic() - self.active['t0']

    def on_tag(self, msg):
        with self.lock:
            if self.active is not None and msg.detections and self.active['first_tag_s'] is None:
                self.active['first_tag_s'] = time.monotonic() - self.active['t0']

    # --- reporting ---------------------------------------------------------
    def finished_count(self):
        with self.lock:
            return len(self.runs)

    def summarize(self):
        with self.lock:
            if self.active is not None:
                self.incomplete += 1
                self.active = None
            runs = list(self.runs)
        summary = {}
        for key in ('first_status_s', 'first_target_s', 'first_tag_s'):
            values = [run[key] for run in runs if run.get(key) is not None]
            summary[key] = dict(n=len(values),
                                p50_s=pct(values, .50),
                                p95_s=pct(values, .95))
        return dict(runs=runs, incomplete_windows=self.incomplete, summary=summary)

    def print_table(self, data):
        print('%-4s %-11s %10s %10s %10s' %
              ('run', 'mode', 'status_s', 'target_s', 'tag_s'))
        for index, run in enumerate(data['runs'], 1):
            def fmt(key):
                value = run.get(key)
                return '--' if value is None else '%.3f' % value
            print('%-4d %-11s %10s %10s %10s' %
                  (index, run['mode'], fmt('first_status_s'),
                   fmt('first_target_s'), fmt('first_tag_s')))
        print('== complete %d, incomplete windows %d ==' %
              (len(data['runs']), data['incomplete_windows']))
        for key, stats in data['summary'].items():
            p50 = '--' if stats['p50_s'] is None else '%.3f' % stats['p50_s']
            p95 = '--' if stats['p95_s'] is None else '%.3f' % stats['p95_s']
            print('%-16s n=%-3d p50 %s s  p95 %s s' % (key, stats['n'], p50, p95))

    def close(self):
        for sub in self.subs:
            sub.unregister()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True, help='output JSON path')
    ap.add_argument('--runs', type=int, default=10,
                    help='stop after N complete runs (0 = until Ctrl-C)')
    ap.add_argument('--cooldown-s', type=float, default=2.0,
                    help='minimum gap between run windows (mode_status heartbeats)')
    ap.add_argument('--tag', action='store_true',
                    help='also time the first tag detection')
    args = ap.parse_args(rospy.myargv(argv=sys.argv)[1:])
    if args.runs < 0:
        ap.error('--runs must be >= 0')
    if not rospy.core.is_initialized():
        rospy.init_node('lazy_wake_probe', disable_signals=True)
    probe = WakeProbe(args.cooldown_s, args.tag)
    rospy.loginfo('lazy_wake_probe: waiting for spin_search/approach runs '
                  '(probe subscriptions count as demand)')
    try:
        while not rospy.is_shutdown():
            if args.runs and probe.finished_count() >= args.runs:
                break
            time.sleep(.2)
    except KeyboardInterrupt:
        pass
    finally:
        probe.close()
    data = probe.summarize()
    with open(args.out, 'w') as handle:
        json.dump(data, handle, indent=1, sort_keys=True)
        handle.write('\n')
    probe.print_table(data)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
