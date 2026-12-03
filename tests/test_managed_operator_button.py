"""Cross the real anonymous IPC boundary with a fake authenticated server and fake motors."""
import asyncio
import time
from uuid import uuid4

from middleware.platform_device import managed_gateway as ipc
from test_vr_release_receipt import active_source, rig


def test_only_server_confirmed_operator_can_resume_voluntary_stop(monkeypatch):
    sid = str(uuid4())
    instance = str(uuid4())
    cfg = dict(mode="live", video_source="gateway", base_url="https://platform.invalid",
               name="test", max_lag_ms=200)
    monkeypatch.setenv("HC_TELEOP_ROBOT_TOKEN", "test-fixture")
    class FakePlatform:
        remaining = None

        def __init__(self, *args, **kwargs):
            pass

        async def __aenter__(self):
            return self

        async def __aexit__(self, *exc):
            pass

        async def sync(self, current, name, **fields):
            assert current == instance
            reply = {"session_id": sid}
            if self.remaining is not None:
                reply["lease_remaining_ms"] = self.remaining
            return reply

    monkeypatch.setattr(ipc, "RobotPlatform", FakePlatform)

    async def check():
        core, runtime = rig()
        runtime.vr = active_source(runtime)
        assert runtime.vr._release_owner(("192.0.2.7", 1111))
        assert not core.bridge._command_output_enabled
        owner = ipc.ManagedGateway(cfg, runtime)
        child = owner.start()
        try:
            async with ipc.GatewayClient(child.detach()) as channel:
                def event(key, edge, n, session=sid):
                    # Give the fake device a conservative lower sampling time bound.
                    return channel.operator_button(session,key,edge,n,time.monotonic()+0.199)
                await channel.sync(instance,"test",session_id=sid,answer="fake negotiated SDP")
                assert not (await event("A","up",1))[0]  # Old API omits lease duration.
                FakePlatform.remaining = 150
                await channel.sync(instance,"test")
                assert not (await event("A","up",1,str(uuid4())))[0]
                assert (await event("A","up",2))[0]
                assert (await event("B","up",3))[0]
                await asyncio.sleep(.005)
                assert (await event("A","down",4))[0]
                assert core.bridge._command_output_enabled
                assert not (await event("A","down",4))[0]
                assert (await event("B","down",5))[0]
                assert not core.bridge._command_output_enabled
                assert (await event("B","up",6))[0]
                assert (await event("A","up",7))[0]
                await asyncio.sleep(.005)
                assert (await event("A","down",8))[0]
                assert core.bridge._command_output_enabled
                FakePlatform.remaining = 5
                await channel.sync(instance,"test")
                await asyncio.sleep(.03)
                assert not core.bridge._command_output_enabled
                assert not (await event("A","up",9))[0]
        finally:
            await owner.close()

    asyncio.run(check())
