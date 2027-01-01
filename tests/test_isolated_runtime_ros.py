"""Real spawned control/observer integration, restricted to localhost domain 231."""
import asyncio
import os
import time

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('std_msgs.msg')

from middleware.core.app import MiddlewareRuntime
from middleware.core.config import ConfigStore, validate_config


@pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID') != '231' or
                    os.environ.get('ROS_LOCALHOST_ONLY') != '1',
                    reason='isolated ROS integration requires localhost domain 231')
def test_runtime_uses_spawned_authority_and_keeps_observer_health(tmp_path, monkeypatch):
    monkeypatch.setenv('HC_RUNTIME_MODE', 'teleop')
    monkeypatch.setenv('HC_MANAGED_CONTROL', '0')
    monkeypatch.delenv('HC_STARTUP_STABLE_SEC', raising=False)
    monkeypatch.setenv('HC_REQUIRED_SENSOR_TOPICS', '/test/required')
    monkeypatch.delenv('HC_ROBOT_NAME', raising=False)
    monkeypatch.delenv('HC_ISOLATED_CONTROL_PROCESS', raising=False)
    config = validate_config({'robot_profiles': {'active': ''}, 'vr': {'enabled': False},
        'camera': {'enabled': True, 'source': 'ros', 'topic': '/test/camera/compressed'},
        'safety': {'stop_on_startup': False},
        'ros': {'enabled': True, 'domain_id': 231,
            'isolated_control_process': True,
            'recording': {'directory': str(tmp_path/'records')},
            'subscriptions': [{'topic': '/test/isolated_observer', 'type': 'std_msgs/msg/String',
                               'outputs': ['websocket']},
                              {'topic': '/observation/joint_states', 'type': 'sensor_msgs/msg/JointState',
                               'outputs': []},
                              {'topic': '/test/required', 'type': 'std_msgs/msg/String',
                               'enabled': True, 'outputs': ['record']}]},
        'uploads': {'queue_directory': str(tmp_path/'uploads')}})
    runtime = MiddlewareRuntime(config, tmp_path)
    from aiohttp.test_utils import TestClient, TestServer
    import middleware.core.app as app_module
    monkeypatch.setenv('HC_MIDDLEWARE_LOG_DIR', str(tmp_path/'logs'))
    monkeypatch.setattr(app_module, 'MiddlewareRuntime', lambda *a: runtime)
    store = ConfigStore(tmp_path/'config.yaml')
    store.save(config)

    async def check():
        app = app_module.create_app(store)
        async with TestClient(TestServer(app)) as client:
            status = runtime.ros.status()
            assert status['state'] == 'running'
            assert status['isolated_control_process'] is True
            assert status['control_process']['pid'] != os.getpid()
            assert status['command_mux']['output_enabled'] is False
            assert runtime.ros.ownership.snapshot()['state'] == 'OFF'
            response = await client.get('/api/control/ownership')
            assert response.status == 200
            assert (await response.json())['state'] == 'OFF'
            deadline = time.monotonic()+5
            while time.monotonic() < deadline:
                assert runtime.ros.publish('/test/isolated_observer', 'std_msgs/msg/String', {'data': 'observer'})
                await asyncio.sleep(.05)
                if runtime.ros.status()['topic_health']['/test/isolated_observer']['has_data']:
                    break
            assert runtime.ros.status()['topic_health']['/test/isolated_observer']['has_data']
            assert (await client.post('/api/safety/resume', json={})).status == 409
            assert not runtime.ros.status()['command_mux']['output_enabled']
            import rclpy
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Bool, String

            node = rclpy.create_node('isolated_startup_feedback')
            ready = node.create_publisher(Bool, '/status/hardware/ready', 10)
            feedback = node.create_publisher(JointState, '/observation/joint_states', 10)
            sensor = node.create_publisher(String, '/test/required', 10)
            connected = True

            async def send_feedback():
                while True:
                    ready.publish(Bool(data=enabled()))  # Locked hardware emits a false heartbeat.
                    sensor.publish(String(data='ready'))
                    if connected:
                        msg = JointState(name=['test_axis'], position=[0.0])
                        msg.header.stamp = node.get_clock().now().to_msg()
                        feedback.publish(msg)
                    await asyncio.sleep(.01)

            async def wait_for(predicate):
                deadline = time.monotonic() + 18
                while time.monotonic() < deadline and not predicate():
                    await asyncio.sleep(.05)
                assert predicate(), runtime.startup_readiness.status()

            def enabled():
                return runtime.ros.status()['command_mux']['output_enabled']

            async def resume():
                response = await client.post('/api/safety/resume', json={'reason': 'localhost test explicit resume'})
                assert response.status == 202, await response.text()
                assert (await response.json())['accepted'] is True
                await wait_for(enabled)

            task = asyncio.create_task(send_feedback())
            try:
                started = time.monotonic()
                await wait_for(lambda: runtime.startup_readiness.status()['ready'])
                assert time.monotonic() - started >= 10
                camera = runtime.camera.status()
                assert camera['state'] == 'running' and camera['video_pid'] != os.getpid()
                assert camera['peers'] == 0 and not camera['video_process_stale']
                status = await client.get('/api/status')
                assert (await status.json())['startup_readiness']['ready']
                await asyncio.to_thread(runtime.recording_ros.prepare_recording)
                await asyncio.sleep(.25)
                assert runtime.startup_readiness.status()['ready']
                assert not enabled()
                await resume()
                connected = False
                await wait_for(lambda: not enabled() and not runtime.startup_readiness.status()['ready'])
                assert (await client.post('/api/safety/resume', json={})).status == 409
                connected = True
                started = time.monotonic()
                await wait_for(lambda: runtime.startup_readiness.status()['ready'])
                assert time.monotonic() - started >= 10
                assert not enabled()
                await resume()
                response = await client.post('/api/safety/stop', json={'reason': 'localhost test stop'})
                assert response.status == 202
                await wait_for(lambda: not enabled())
            finally:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
                node.destroy_node()
        core = runtime.ros._client.process
        assert core is None or not core.is_alive()
        assert runtime._control_commands is None
        assert runtime._record_commands is None

    asyncio.run(check())


@pytest.mark.skipif(os.environ.get('ROS_DOMAIN_ID') != '231' or
                    os.environ.get('ROS_LOCALHOST_ONLY') != '1',
                    reason='isolated ROS integration requires localhost domain 231')
def test_spawned_ownership_heartbeat_survives_blocked_manual_evidence():
    """Exercise the real child, IPC, parent ROS publisher and a late subscriber."""
    import json
    import threading
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from middleware.core.control.control_process import IsolatedRosBridge

    config = dict(enabled=True, domain_id=231, subscriptions=[], command_mux={'enabled': True})
    bridge = IsolatedRosBridge(config, lambda *_: None)
    client = bridge._client
    entered, release = threading.Event(), threading.Event()
    regular = client.on_observer_ros

    def stall(topic, payload):
        if topic == '/internal/control/action_evidence':
            entered.set()
            release.wait(5.)
        return regular(topic, payload)

    client.on_observer_ros = stall
    ctx = Context()
    rclpy.init(args=[], context=ctx)
    node = rclpy.create_node('isolated_ownership_listener', context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    frames = []
    try:
        bridge.start()
        assert client.process.pid != os.getpid()
        client.channels['observer_ros'].put(('/internal/control/action_evidence', {'command_seq': 1}))
        assert entered.wait(1.)
        start = time.time_ns()
        node.create_subscription(
            String, '/status/control/ownership', lambda msg: frames.append(json.loads(msg.data)),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
            fresh = [m for m in frames if m['published_stamp_ns'] > start]
            if len(fresh) >= 3 and fresh[-1]['published_stamp_ns'] - start >= 605_000_000:
                break
        else:
            pytest.fail(f'no live ownership stream during backlog: {len(frames)} samples')
        assert all(m['state'] == 'OFF' and 'motion_limits' in m for m in fresh)
        assert fresh[-1]['controller_instance_id'] == bridge.ownership.snapshot()['controller_instance_id']
        assert not bridge.status()['command_mux']['output_enabled']
        assert bridge.status()['control_process']['ownership_ros_published'] >= 3
    finally:
        release.set()
        bridge.stop()
        executor.shutdown()
        node.destroy_node()
        ctx.shutdown()
