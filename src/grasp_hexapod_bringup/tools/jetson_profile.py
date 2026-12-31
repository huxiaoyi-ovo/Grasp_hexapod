"""Profile simulated ROS 2 workloads on Jetson Humble. Reserve local domain 95."""
import argparse
import array
from collections import Counter
from contextlib import ExitStack, contextmanager
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time

from profile_summary import check, summarize

ROOT = Path(__file__).resolve().parents[3]
CACHE = ROOT / '.venv/engines'
PLAN = CACHE / 'native-ee628ba04254f7db-10.3.0-sm87-fp16/best.plan'
MODEL = ROOT / '.venv/models/xiaolan_4class_848.engine'
BACKENDS = 'tensorrt_native+segment1'


def verify():
    check(Path.cwd() == ROOT, 'run from the project root')
    board = Path('/proc/device-tree/model')
    check(os.uname().sysname == 'Linux' and os.uname().machine == 'aarch64'
          and board.is_file() and b'Jetson' in board.read_bytes(), 'requires a Jetson')
    check(os.getuid() != 0, 'run as the model owner without sudo')
    check(os.getenv('ROS_DISTRO') == 'humble' and os.getenv('ROS_VERSION') == '2'
          and os.getenv('ROS_LOCALHOST_ONLY') == '1', 'source ./ros2_env.bash first')
    for path, digest in (
            (PLAN, '5e8be89129988e8385af8274953a4e84c0a84b44caefcf574b6684a7f6ab7406'),
            (MODEL, '783be626507d37df37a6eca15f239b8b614030907e13f220c9145691d251bdd2')):
        check(path.resolve(strict=True) == path and path.is_file()
              and path.stat().st_uid == os.getuid()
              and hashlib.sha256(path.read_bytes()).hexdigest() == digest,
              f'untrusted engine: {path}')


@contextmanager
def direct_timestamps(executor, probe):
    # Humble callbacks lack MessageInfo. Intercept only the measured topics in the
    # spawned probe and let the normal executor dispatch the returned message.
    original = executor._take_subscription

    def take(sub):
        if sub is not probe.watch and sub is not probe.mode_watch:
            return original(sub)
        with sub.handle:
            result = sub.handle.take_message(sub.msg_type, sub.raw)
        if result is None:
            return None
        msg, meta = result
        source = meta['source_timestamp']
        received = meta['received_timestamp']
        taken = time.time_ns()
        check(0 < source <= received <= taken and taken-source < 5_000_000_000,
              'missing or invalid DDS source/receive timestamp')
        if sub is probe.mode_watch:
            if (msg.mode, msg.status, msg.message) == ('climb', 'preempted', 'preempted by home'):
                probe.home_cuts.append((msg.run, str(source)))
            return msg
        check(len(probe.dds) == len(probe.commands), 'DDS/callback mismatch')
        probe.dds.append((source, received, taken))
        return msg

    executor._take_subscription = take
    try:
        yield
    finally:
        executor._take_subscription = original


def drive(scenario, pipe):
    # The parent handles SSH disconnects and requests an orderly SIGINT shutdown.
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
                'ROS_SUPER_CLIENT', 'FASTDDS_BUILTIN_TRANSPORTS', 'SKIP_DEFAULT_XML'):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID='95', ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1',
                      OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', ROS2CLI_NO_DAEMON='1',
                      YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false',
                      YOLO_CONFIG_DIR=str(ROOT/'.venv/yolo'), MPLCONFIGDIR=str(ROOT/'.venv/mpl'),
                      TORCH_HOME=str(ROOT/'.venv/torch'))
    zero_copy = os.environ.setdefault('HEXAPOD_TRT_ZERO_COPY', '1')

    def mark(name, *values):
        pipe.send((time.monotonic(), name, *values))

    mark('start', scenario, BACKENDS)
    mark('environment', {'HEXAPOD_TRT_ZERO_COPY': zero_copy})
    from grasp_hexapod_bringup import mission_acceptance as m
    import numpy as np
    from geometry_msgs.msg import PointStamped
    from xiaolan_yolo_detection.msg import XiaolanDetection
    from xiaolan_ros.camera import stamp_ns

    for package in ('grasp_hexapod_bringup', 'xiaolan_yolo_detection', 'hexapod_perception',
                    'grasp_hexapod_bt', 'grasp_hexapod_bt_control', m.SENSORS, 'grasp_hexapod_servo'):
        check(Path(m.get_package_prefix(package)).resolve().is_relative_to(ROOT / 'install'),
              f'wrong overlay: {package}')
    os.environ.update(m.local_environment(True))

    class Probe(m.Acceptance):
        mode_watch = None

        def create_subscription(self, msg_type, topic, callback, qos_profile, **kw):
            if topic != 'rm_des':
                sub = super().create_subscription(msg_type, topic, callback, qos_profile, **kw)
                if scenario == 'entry20' and topic == m.MODE:
                    self.mode_watch = sub
                return sub

            def target(msg):
                self.callbacks.append(time.monotonic())
                callback(msg)

            self.watch = super().create_subscription(msg_type, topic, target, qos_profile, **kw)
            return self.watch

        def create_timer(self, period, callback, *args, **kwargs):
            if period != .095:
                return super().create_timer(period, callback, *args, **kwargs)

            def front():
                if self.front:
                    index = (len(self.offered) - self.level_start) // 15
                    self.rgb.data = self.light[index % len(self.light)]
                    self.counts['front_input'] += 1
                    stamp = self.get_clock().now()
                    self.offered.append(stamp.nanoseconds)
                    self.images.publish(stamp.to_msg(), True, False)

            def dock():
                self.counts['dock_input'] += 1
                self.images.publish(self.get_clock().now().to_msg(), False, True)

            super().create_timer(.1, dock)
            return super().create_timer(1/15, front)

        def configure(self, ns, direct):
            super().configure(ns, direct)
            self.callbacks, self.dds, self.offered, self.infer = [], [], [], []
            self.home_cuts = []
            self.level_start = 0
            ci, depth_ci, rgb, depth, box = [msg for _, msg in self.images.front]
            bottom = self.images.dock[-1][1]
            check(ci is depth_ci and (rgb.width, rgb.height, box.center_u) == (640, 480, 320)
                  and (bottom.width, bottom.height) == (1280, 720), 'unexpected image fixture')
            image = np.full((480, 848, 3), 255, np.uint8)
            image[:, 104:744] = np.frombuffer(rgb.data, np.uint8).reshape(480, 640, 3)
            ci.width = rgb.width = depth.width = box.image_width = 848
            ci.k[2] = 424.
            box.bbox_x += 104
            box.center_u += 104
            rgb.step, depth.step = 3*848, 2*848
            depth.data = np.full((480, 848), 440, '<u2').tobytes()
            self.rgb = rgb
            levels = (255,) if scenario == 'fixed' else (255, 191, 127, 159, 223)
            self.light = [array.array('B', ((image.astype(np.uint16)*v+127)//255)
                                      .astype(np.uint8).tobytes()) for v in levels]
            mark('light', *levels)
            mark('rates', rgb.width, rgb.height, 15, bottom.width, bottom.height, 10)

        def detection(self, msg):
            stamp = stamp_ns(msg)
            self.infer.append((time.monotonic(), 'tensorrt_native', msg.reason,
                               round(msg.inference_ms, 3), round((self.now()-stamp)/1e6, 3), str(stamp)))

        def segmentation(self, msg):
            data = json.loads(msg.data)
            stamp = data.get('source_stamp_ns')
            reason = data.get('reason', 'ok')
            self.counts['seg_status'] += 1
            if reason in ('ok', 'NO_SEGMENT'):
                check(stamp and data.get('inference_ms', -1) >= 0, 'missing segmentation timing')
            flags = (data['xiaolan_position_valid'], data.get('xiaolan_position_reason') == 'LOW_CONFIDENCE',
                     data['board_valid'], data['board_position_valid'])
            for key, flag in zip(('seg_position', 'seg_weak', 'seg_board', 'seg_board_position'), flags):
                self.counts[key] += int(flag)
            self.counts['seg_pose'] += int(data['xiaolan_valid'])
            self.infer.append((time.monotonic(), 'segment1', reason,
                               round(data.get('inference_ms', -1), 4),
                               round((self.now()-stamp)/1e6, 3) if stamp else 0,
                               str(stamp) if stamp else None, *map(int, flags)))

        def add_inference(self, backend):
            # Only input images cross namespaces. Model outputs never feed the mission.
            ns = self.ns + '/cost_' + backend
            topics = ['camera/color/image_raw']
            if backend == 'segment1':
                package, node = 'hexapod_perception', 'perception_node'
                topics.extend(['camera/depth/image_raw', 'camera/color/camera_info'])
                params = [f'model_path:={MODEL}', 'trust_model:=true', 'device:=cuda:0',
                          'segmentation_backend:=tensorrt_native', 'output_frame:=camera_color_optical_frame']
                self.create_subscription(m.String, ns+'/hexapod_perception/status', self.segmentation, 10)
                self.create_subscription(PointStamped, ns+'/hexapod_perception/xiaolan_position',
                                         lambda _: self.counts.update(['seg_points']), 10)
            else:
                package, node = 'xiaolan_yolo_detection', 'xiaolan_yolo_node'
                params = ['backend:=tensorrt_native', f'engine_cache_dir:={CACHE}']
                self.create_subscription(XiaolanDetection, ns+'/xiaolan/detection', self.detection, 10)
            args = [str(Path(m.get_package_prefix(package))/'lib'/package/node),
                    '--ros-args', '-r', '__ns:='+ns, '-r', '/tf:=tf', '-r', '/tf_static:=tf_static']
            for param in params:
                args.extend(['-p', param])
            for topic in topics:
                args.extend(['-r', f'{topic}:={self.ns}/{topic}'])
            mark('inference_start', backend)
            self.start(args)
            success = ('NO_DETECTION', 'DETECTED', 'NO_SEGMENT', 'ok')
            self.wait(lambda: sum(x[1] == backend and x[2] in success for x in self.infer) >= 6,
                      45. if backend == 'segment1' else 16.)
            mark('inference_ready', backend)

        def log(self, *parts):
            if parts[0] in ('send', 'BT', 'report', 'cleanup', 'namespace'):
                mark(*parts)
            if str(parts[0]).startswith('PASS'):
                mark('pass', parts[0], len(self.commands), dict(self.counts))

        def status(self, msg):
            size = len(self.history)
            super().status(msg)
            if size != len(self.history):
                mark('mode', msg.run, msg.mode, msg.status, msg.message, len(self.dds), str(time.time_ns()))
                check(msg.status != 'failed' or msg.message == 'ABORT', f'mode fault: {msg.message}')

        def issue(self, op):
            if op == 'RECOVER':
                self.level_start = len(self.offered)
            mark('command', op, len(self.offered), self.counts['dock_input'])
            super().issue(op)

        def reports(self, expected):
            super().reports(expected)
            mark('reports', expected[-1], len(expected))

        def call(self, mode):
            return self.client.call_async(m.SwitchMode.Request(target_mode=mode))

        def home(self, interrupted=None):
            home = self.call('home')
            self.wait(home.done, 20.)
            check(home.result().success, home.result().message)
            if interrupted is not None:
                self.wait(interrupted.done)
                reply = interrupted.result()
                check(not reply.success and 'preempted by home' in reply.message, reply.message)

        def exercise(self):
            if scenario in ('fixed', 'variable'):
                self.mission()
                return
            self.home()
            if scenario == 'entry20':
                for i in range(20):
                    self.delay(.25 + (i % 5)*.006)
                    before = self.mode.run
                    mark('entry', i, len(self.commands), len(self.offered))
                    f = self.call('climb')
                    self.wait(lambda: f.done() or (self.mode.run > before and self.mode.mode == 'climb'
                                                   and self.mode.message == 'climb:prep'), 5.)
                    check(not f.done() and self.mode.status == 'running', 'climb prep not reached')
                    self.delay(.35)
                    self.home(f)
            else:
                self.walking = True
                self.delay(.25)
                f = self.call('walk')
                self.wait(lambda: self.mode.mode == 'walk' and self.mode.status == 'running')
                self.delay(1.)
                mark('activity', 'walk_hold', len(self.offered), self.counts['dock_input'])
                first = len(self.commands)
                self.delay(20.)
                check(not f.done() and len(set(self.commands[first:])) > 10, 'walk not active')
                mark('activity', 'finishWalk', len(self.offered), self.counts['dock_input'],
                     len(self.commands)-first)
                self.home(f)
                self.walking = False
            mark('pass', scenario, len(self.commands), dict(self.counts))

        def dump(self):
            check(len(self.callbacks) == len(self.commands) == len(self.dds) > 1, 'missing DDS records')
            for i in range(0, len(self.offered), 70):
                mark('rgb_inputs', list(map(str, self.offered[i:i+70])))
            for i in range(0, len(self.infer), 40):
                ref = time.monotonic()
                mark('vision_times', [[round((v[0]-ref)*1e6), *v[1:]] for v in self.infer[i:i+40]])
            origin = self.dds[0][0]
            mark('dds_anchor', str(origin), str(time.time_ns()))
            for run, source in self.home_cuts:
                mark('home_cut_dds', run, source)
            for i in range(0, len(self.dds), 40):
                mark('dds_exact', [[x-origin for x in row] for row in self.dds[i:i+40]])
            for i in range(0, len(self.dds), 128):
                chunk = self.dds[i:i+128]
                mark('delays', [round((c-s)/1000) for s, r, c in chunk],
                     [round((r-s)/1000) for s, r, c in chunk])
                ref = time.monotonic()
                mark('times', [round((t-ref)*1e6) for t in self.callbacks[i:i+128]])

    direct = scenario in ('walk20', 'entry20')
    with ExitStack() as stack:
        m.rclpy.init(args=[])
        stack.callback(m.rclpy.try_shutdown)
        probe = Probe(direct)
        stack.callback(probe.destroy_node)
        stack.callback(probe.close)
        stack.enter_context(direct_timestamps(m.rclpy.get_global_executor(), probe))
        try:
            for backend in BACKENDS.split('+'):
                probe.add_inference(backend)
            mark('bringup')
            probe.startup(direct)
            check(len(probe.ports) == 4, 'expected four PTYs')
            mark('ready')
            probe.delay(7.)
            mark('exercise', BACKENDS)
            probe.exercise()
            mark('post')
            probe.delay(2.)
        finally:
            mark('stop')
        probe.dump()
    mark('done')


def telemetry(stream, readings):
    fields = [re.compile(pattern) for pattern in
              (r'RAM (\d+)/', r'GR3D_FREQ (\d+)%', r'VDD_IN (\d+)mW', r' cpu@([\d.]+)C',
               r' gpu@([\d.]+)C', r' tj@([\d.]+)C', r'VDD_CPU_GPU_CV (\d+)mW')]
    for line in stream:
        readings.append((time.monotonic(), *(float(m[1]) if (m := p.search(line)) else None
                                              for p in fields)))


def frequencies():
    values = []
    for filename in ('devices/system/cpu/cpufreq/policy0/scaling_cur_freq',
                     'devices/system/cpu/cpufreq/policy4/scaling_cur_freq',
                     'class/devfreq/17000000.gpu/cur_freq', 'devices/system/cpu/online'):
        try:
            raw = (Path('/sys')/filename).read_text().strip()
            values.append(raw if filename.endswith('online')
                          else float(raw)/(1e6 if filename.endswith('/cur_freq') else 1e3))
        except (OSError, ValueError):
            values.append(None)
    return values


def memory(psutil):
    vm, swap = psutil.virtual_memory(), psutil.swap_memory()
    return [round(vm.available/2**20, 1), round(swap.used/2**20, 1), swap.sin//1024, swap.sout//1024]


def process_name(proc):
    argv = proc.cmdline()
    name = Path(argv[0]).name
    if name.startswith('python') and len(argv) > 1:
        name = Path(argv[1]).name
    return 'launch' if name == 'ros2' and 'launch' in argv else name


def sample_processes(psutil, alive, names, last, memory_cache, dt, index):
    data = {}
    for pid in alive:
        try:
            cpu = time.clock_gettime_ns((~pid << 3) | 2)
            if (index+pid) % 8 == 0 or pid not in memory_cache:
                with open(f'/proc/{pid}/smaps_rollup') as f:
                    memory_cache[pid] = next(int(s.split()[1])/1024 for s in f if s.startswith('Pss:'))
        except (ProcessLookupError, FileNotFoundError):
            continue
        except (OSError, ValueError, StopIteration):
            # A launch descendant can exit between the CPU clock and PSS reads.
            try:
                if psutil.Process(pid).status() == psutil.STATUS_ZOMBIE:
                    continue
            except psutil.NoSuchProcess:
                continue
            raise
        usage = 100 * (cpu-last.get(pid, 0))/1e9/dt
        last[pid] = cpu
        totals = data.setdefault(names[pid], [0., 0.])
        totals[0] += max(usage, 0.)
        totals[1] += memory_cache[pid]
    return {name: [round(x, 2) for x in pair] for name, pair in data.items()}


def section(psutil, scenario, epoch, emit, monitor, readings):
    def stamp():
        return round(time.monotonic()-epoch, 5)

    kind = scenario+'::'+BACKENDS if scenario else 'baseline'
    emit('begin', stamp(), kind, memory(psutil))
    child = None
    names, last, memory_cache = {}, {}, {}
    records, alive = [], []
    index = 0
    if scenario:
        ctx = mp.get_context('spawn')
        pipe, writer = ctx.Pipe(duplex=False)
        child = ctx.Process(target=drive, args=(scenario, writer))
        child.start()
        writer.close()
        names[child.pid] = 'input'

    def receive(timeout):
        if child and not pipe.closed and pipe.poll(timeout):
            try:
                t, tag, *args = pipe.recv()
            except EOFError:
                pipe.close()
                return
            emit('e', round(t-epoch, 5), tag, *args)
        elif not child or pipe.closed:
            time.sleep(timeout)

    start = previous = deadline = discover = time.monotonic()
    cost = time.process_time()
    try:
        psutil.cpu_percent()
        while child.is_alive() if child else time.monotonic()-start < 6.:
            deadline += .2
            while (remaining := deadline-time.monotonic()) > 0:
                receive(remaining)
            now = time.monotonic()
            check(now-start < 600, 'profile timeout')
            check(monitor.poll() is None, 'tegrastats exited early')
            if now > deadline+.2:
                deadline = now
            if child and now >= discover:
                alive = [child.pid]
                try:
                    for proc in psutil.Process(child.pid).children(recursive=True):
                        try:
                            if proc.pid not in names:
                                names[proc.pid] = process_name(proc)
                            alive.append(proc.pid)
                        except (psutil.NoSuchProcess, IndexError):
                            continue
                except psutil.NoSuchProcess:
                    pass
                discover = now + (.4 if now-start < 24 else 3.2)
            dt = now-previous
            usage = sample_processes(psutil, alive, names, last, memory_cache, dt, index)
            power = readings[-1] if readings else None
            sensors = [round(now-power[0], 3), *power[1:]] if power else [None]*8
            records.append([round(now-epoch, 5), round(dt, 5), psutil.cpu_percent(),
                            *memory(psutil)[:2], *sensors, usage])
            if index % 5 == 2:
                emit('e', stamp(), 'sample_freq', *frequencies())
            if len(records) >= 25:
                emit('r', records)
                records = []
            previous = now
            index += 1
    finally:
        if child:
            if child.is_alive():
                os.kill(child.pid, signal.SIGINT)
            until = time.monotonic()+16
            while not pipe.closed and time.monotonic() < until:
                receive(.1)
            child.join(timeout=1)
            if child.is_alive():
                child.kill()
                child.join()
            pipe.close()
    if records:
        emit('r', records)
    code = child.exitcode if child else 0
    emit('end', stamp(), kind, memory(psutil), code,
         round(100*(time.process_time()-cost)/(time.monotonic()-start), 2), Counter(names.values()), index)
    check(code == 0, f'driver exited {code}')
    check(readings and time.monotonic()-readings[-1][0] < 2 and readings[-1][3] is not None,
          'missing tegrastats power samples')


def run(scenario, stream):
    import psutil

    def emit(*row):
        print(json.dumps(row, separators=(',', ':'), allow_nan=False), file=stream, flush=True)

    epoch = time.monotonic()
    emit('system', os.uname().machine, psutil.cpu_count(), psutil.virtual_memory().total//1024,
         len(os.sched_getaffinity(0)), time.strftime('%Y-%m-%d %H:%M:%S'))
    emit('profile', 3, scenario, 95)
    readings = []
    monitor = subprocess.Popen(['stdbuf', '-oL', 'tegrastats', '--interval', '173'],
                               stdout=subprocess.PIPE, text=True, start_new_session=True)
    try:
        reader = threading.Thread(target=telemetry, args=(monitor.stdout, readings), daemon=True)
        reader.start()
        for name in (None, scenario, None):
            section(psutil, name, epoch, emit, monitor, readings)
    finally:
        monitor.terminate()
        try:
            monitor.wait(timeout=4)
        except subprocess.TimeoutExpired:
            monitor.kill()
            monitor.wait()
            raise
        reader.join(timeout=2)
        monitor.stdout.close()
    emit('complete', round(time.monotonic()-epoch, 5), len(readings))


def interrupted(signum, frame):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    raise KeyboardInterrupt


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', required=True, choices=('fixed', 'variable', 'walk20', 'entry20'))
    parser.add_argument('--output', required=True, type=Path, help='new JSONL path, never overwritten')
    args = parser.parse_args()
    verify()
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)
    with args.output.open('x', encoding='utf-8') as stream:
        try:
            run(args.scenario, stream)
            results = summarize(args.output)
            for backend, data in results['vision'].items():
                check(data['returned'] and data['inference_ms'], f'no timed returns: {backend}')
            print(f"Validated {results['frames']} inputs in {args.output}")
        except BaseException as error:
            print(json.dumps(['halt', args.scenario, type(error).__name__, str(error)]), file=stream)
            raise
