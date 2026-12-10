import asyncio
import json
import sys

import pytest

from armfarm_bench.config import Endpoint, StationConfig, TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.models import ScriptedDemo
from armfarm_bench.runner import run_trial
from armfarm_bench.transport import ArmError

pytestmark = pytest.mark.skipif(
    sys.platform == "win32", reason="Unix transport is qualified on Linux"
)


async def test_protected_wire_end_to_end_and_clean_marker(tmp_path):
    fake = FakeStation(0.04)
    servers = []
    endpoints = {}
    # Unix socket paths have a short OS limit; keep fixture names compact.
    import tempfile

    with tempfile.TemporaryDirectory(prefix="afb-") as directory:
        for side in ("left", "right"):

            async def handle(reader, writer, arm=side):
                try:
                    request = json.loads(await reader.readline())
                    operation, request_id = request.pop("operation"), request.pop("request_id")
                    assert "arm" not in request and "operator_access" not in request
                    try:
                        result = await fake.request(arm, operation, request, request_id, 5)
                        if operation == "capabilities":
                            result["simulation"] = False  # Loopback physical-protocol fixture only.
                        response = {"ok": True, "result": result}
                    except ArmError as exc:
                        response = {"ok": False, "error": exc.as_dict()}
                    response.update(operation=operation, request_id=request_id)
                    writer.write((json.dumps(response) + "\n").encode())
                    await writer.drain()
                finally:
                    writer.close()
                    await writer.wait_closed()

            socket_path = f"{directory}/{side}.sock"
            servers.append(await asyncio.start_unix_server(handle, path=socket_path))
            endpoints[side] = Endpoint(socket_path=socket_path)
        try:
            config = StationConfig(
                station_id="wire-fixture",
                endpoints=endpoints,
                external_watchdog_confirmed=True,
                expected_controller_revision="fake-v1",
            )
            trial = TrialConfig(task_id="wire-test", prompt="test", model="openai/fixture")
            _, summary = await run_trial(config, trial, tmp_path, model=ScriptedDemo())
            assert summary["status"] == "completed"
            assert summary["closeout_clean"]
            assert not (tmp_path / ".wire-fixture.unresolved.json").exists()
        finally:
            for server in servers:
                server.close()
                await server.wait_closed()
