import asyncio
import json

import pytest
from pydantic import ValidationError

from armfarm_bench.config import Endpoint, StationConfig
from armfarm_bench.transport import ArmError, OperatorTransport


def endpoint():
    return Endpoint(
        transport="operator_local",
        operator_settings="/station/left/settings.json",
        operator_client_dir="/station/tools",
    )


def test_operator_profile_cannot_be_silently_selected():
    with pytest.raises(ValidationError, match="explicit operator backend"):
        StationConfig(station_id="test", endpoints={"left": endpoint(), "right": endpoint()})
    with pytest.raises(ValidationError):
        Endpoint(
            transport="operator_local",
            socket_path="/protected.sock",
            operator_settings="/settings",
            operator_client_dir="/tools",
        )
    StationConfig(
        station_id="test", backend="operator", endpoints={"left": endpoint(), "right": endpoint()}
    )


async def test_operator_transport_uses_fixed_program_and_data_only_stdin(monkeypatch):
    transport = OperatorTransport(endpoint(), "left")
    seen = []

    async def process(argv, wire):
        seen.append((argv, json.loads(wire)))
        return b'{"ok":true,"operation":"observe","request_id":"test","result":{"arm":"left"}}\n'

    monkeypatch.setattr(transport, "_process", process)
    result = await transport.request("observe", {}, "test", 1)
    assert result["arm"] == "left"
    assert seen[0][0][:6] == ["/usr/bin/sudo", "-n", "-u", "rbalakit", "-H", "/usr/bin/python3"]
    assert seen[0][0][-4:] == ["/station/left/settings.json", "/station/tools", "left", ""]
    assert seen[0][1] == {"operation": "observe", "request_id": "test"}
    for op, args in [
        ("enable", {}),
        ("move", {"operator_access": True}),
        ("move", {"arm": "right"}),
        ("move", {"operation": "disable"}),
    ]:
        with pytest.raises(ArmError):
            await transport.request(op, args, "test", 1)
    assert len(seen) == 1


async def test_native_state_queries_share_read_lock_but_not_motion_lock(monkeypatch):
    from armfarm_bench.station import Station

    station = Station(
        StationConfig(
            station_id="test",
            backend="operator",
            endpoints={"left": endpoint(), "right": endpoint()},
        )
    )
    concurrent_reads = 0
    motion_started, release_motion = asyncio.Event(), asyncio.Event()

    async def request(self, operation, values, request_id, timeout):
        nonlocal concurrent_reads
        if operation == "move":
            motion_started.set()
            await release_motion.wait()
            return {"reached": True}
        concurrent_reads += 1
        assert concurrent_reads == 1, "Native admission refuses racing reads"
        await asyncio.sleep(0.01)
        concurrent_reads -= 1
        return {"arm": self.arm}

    monkeypatch.setattr(OperatorTransport, "request", request)
    motion = asyncio.create_task(station.call("left", "move"))
    try:
        await motion_started.wait()
        states = await asyncio.wait_for(
            asyncio.gather(
                station.call("left", "observe"),
                station.call("right", "observe"),
                station.call("left", "capabilities"),
            ),
            1,
        )
        assert len(states) == 3 and not motion.done()
    finally:
        release_motion.set()
        await motion
