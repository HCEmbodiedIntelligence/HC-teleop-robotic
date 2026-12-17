"""Own dataset projection in a separate interpreter, never the control gate."""
from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import threading


class DatasetTopicProcess:
    def __init__(self, config, domain_id, node_name):
        self.config = dict(config)
        self.domain_id = int(domain_id)
        self.node_name = node_name
        self.process = None
        self.reader = None
        self.ready = threading.Event()
        self.error = ''

    def start(self):
        env = os.environ.copy()
        # Preserve the selected domain and DDS transport configuration. The
        # explicit project path also supports launching server.py directly.
        env['ROS_DOMAIN_ID'] = str(self.domain_id)
        root = str(Path(__file__).resolve().parents[3])
        env['PYTHONPATH'] = os.pathsep.join(filter(None, [root, env.get('PYTHONPATH', '')]))
        self.process = subprocess.Popen(
            [sys.executable, '-u', '-m', 'middleware.core.recording.dataset_worker'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1,
            env=env,
        )
        self.reader = threading.Thread(target=self._read_status, name='dataset-worker-status', daemon=True)
        self.reader.start()
        try:
            self.process.stdin.write(json.dumps(dict(config=self.config, domain_id=self.domain_id,
                                                    node_name=self.node_name), allow_nan=False)+'\n')
            self.process.stdin.flush()
            if not self.ready.wait(5.):
                raise RuntimeError('dataset projection process did not become ready')
            self.check()
        except Exception:
            self.close()
            raise

    def _read_status(self):
        for line in self.process.stdout:
            try:
                message = json.loads(line)
            except ValueError:
                continue
            if message.get('state') == 'error':
                self.error = message.get('error', 'dataset projection failed')
                self.ready.set()
            elif message.get('state') == 'ready':
                self.ready.set()
        if not self.ready.is_set():
            self.error = 'dataset projection process exited before readiness'
            self.ready.set()

    def check(self):
        if self.error:
            raise RuntimeError(self.error)
        if self.process is None or self.process.poll() is not None:
            raise RuntimeError('dataset projection process exited')

    def close(self):
        process = self.process
        if process is None:
            return
        # EOF also stops the child if the parent unexpectedly exits. Only this
        # owned child may be terminated; never signal by process name or group.
        try:
            process.stdin.close()
        except (OSError, ValueError):
            pass
        try:
            process.wait(timeout=3.)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2.)
        if self.reader is not None:
            self.reader.join(timeout=1.)
        process.stdout.close()
        self.process = None


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from .dataset_topics import DatasetTopics
    from ..control.qos_event_observer import QosEventObserver
    from ..control.ros_executor import create_single_threaded_executor
    request = json.loads(sys.stdin.readline())
    if hasattr(os, 'sched_setaffinity'):
        try:
            online_raw = Path('/sys/devices/system/cpu/online').read_text(encoding='utf-8').strip()
            online = set()
            for part in online_raw.split(','):
                part = part.strip()
                if not part:
                    continue
                if '-' in part:
                    a, b = (int(x) for x in part.split('-', 1))
                    online.update(range(a, b + 1))
                else:
                    online.add(int(part))
            spec = os.environ.get('HC_DATASET_CPUS', '').strip().lower()
            target = set()
            if spec and spec not in {'auto', 'off', 'none', 'false'}:
                for part in spec.split(','):
                    part = part.strip()
                    if not part:
                        continue
                    if '-' in part:
                        a, b = (int(x) for x in part.split('-', 1))
                        target.update(range(a, b + 1))
                    else:
                        target.add(int(part))
                target &= online
            elif len(online) >= 12 and 7 in online:
                target = {7}
            if target:
                os.sched_setaffinity(0, target)
        except OSError:
            pass
    if hasattr(os, 'setpriority') and hasattr(os, 'PRIO_PROCESS'):
        try:
            os.setpriority(os.PRIO_PROCESS, 0, -3)
        except OSError:
            pass
    domain = int(request['domain_id'])
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    stopped = threading.Event()
    stop_guard = None
    # Start the lifetime guard before ROS initialization, so startup failures
    # or a disappearing parent never leave a detached projection publisher.
    def parent_lifetime():
        sys.stdin.read()
        stopped.set()
        guard = stop_guard
        if guard is not None:
            try:
                guard.trigger()
            except Exception:
                pass
    threading.Thread(target=parent_lifetime, name='dataset-parent-lifetime', daemon=True).start()
    node = None
    executor = None
    qos_observer = None
    import fcntl
    try:
        with open('/tmp/hc_fastrtps_participant.lock', 'a+') as _participant_lock:
            fcntl.flock(_participant_lock.fileno(), fcntl.LOCK_EX)
            rclpy.init(args=[], domain_id=domain)
            node = rclpy.create_node(request['node_name'], enable_rosout=False, start_parameter_services=False)
        executor = create_single_threaded_executor(SingleThreadedExecutor)
        executor.add_node(node)
        stop_guard = node.create_guard_condition(lambda: None)
        projection = DatasetTopics(node, request['config'])
        qos_observer = QosEventObserver([node])
        qos_observer.start()
        import gc
        gc.collect()
        if hasattr(gc, 'freeze'):
            gc.freeze()
        gc.set_threshold(200000, 100, 100)
        print(json.dumps(dict(state='ready', pid=os.getpid())), flush=True)
        while not stopped.is_set():
            before = projection.callbacks_handled
            executor.spin_once(timeout_sec=0.02)
            if projection.callbacks_handled != before or getattr(executor, '_cb_iter', None) is not None:
                for _ in range(128):
                    if stopped.is_set():
                        break
                    step_before = projection.callbacks_handled
                    executor.spin_once(timeout_sec=0.0)
                    if projection.callbacks_handled == step_before and getattr(executor, '_cb_iter', None) is None:
                        break
    except Exception as error:
        print(json.dumps(dict(state='error', error=f'{type(error).__name__}: {error}')), flush=True)
        raise
    finally:
        if qos_observer is not None:
            try:
                qos_observer.close()
            except Exception:
                pass
        if executor is not None:
            executor.shutdown(timeout_sec=1.)
            if node is not None:
                executor.remove_node(node)
        if node is not None and stop_guard is not None:
            try:
                node.destroy_guard_condition(stop_guard)
            except Exception:
                pass
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
