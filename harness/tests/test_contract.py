import json

import pytest
from pydantic import ValidationError

from armfarm_bench.config import Endpoint, StationConfig, TrialConfig
from armfarm_bench.protocol import MoveArgs, tool_contract
from armfarm_bench.transport import ArmError, ProtectedTransport, decode_response


@pytest.mark.parametrize(
    "changes",
    [
        {"x_mm": True},
        {"x_mm": float("nan")},
        {"x_mm": float("inf")},
        {"arm": "both"},
        {"command": "echo unsafe"},
        {"orientation": "maintain", "spin_deg": 5.0},
    ],
)
def test_strict_motion_arguments(changes):
    with pytest.raises(ValidationError):
        MoveArgs.model_validate({"arm": "left", "x_mm": 1.0, "y_mm": 2.0, "z_mm": 3.0, **changes})


def test_contract_exposes_fixed_station_tools_without_code_or_authority_arguments():
    names = {t["name"] for t in tool_contract(True)}
    assert {
        "observe",
        "camera",
        "submit_plan",
        "submit_move",
        "submit_gripper",
        "stop",
        "project_pixel",
        "wait_events",
        "finish",
        "guide",
        "contract",
        "submit_go",
        "submit_nudge",
        "submit_rotate",
        "submit_park",
        "submit_plan_pair",
        "submit_stage_pair",
        "submit_execute_pair",
        "submit_gripper_pair",
        "submit_enable",
        "project_point",
        "annotate",
    } <= names
    assert not names & {"exec_command", "shell", "python", "read_file", "http", "ssh"}
    for tool in tool_contract(True):
        assert not set(tool["parameters"]["properties"]) & {
            "operator_confirmed",
            "operator_access",
            "path",
            "url",
            "code",
        }
    assert "project_pixel" not in {t["name"] for t in tool_contract(False)}


def test_refuses_unsupported_pair_mode_and_fake_physical_endpoints():
    with pytest.raises(ValidationError):
        StationConfig(station_id="x", backend="fake", motion_mode="coordinated_pair")
    with pytest.raises(ValidationError):
        StationConfig(
            station_id="x", backend="fake", endpoints={"left": Endpoint(socket_path="/test")}
        )
    with pytest.raises(ValidationError):
        TrialConfig(task_id="x", prompt="test", model="unknown/model")


def test_response_correlation_and_unknown_outcome():
    endpoint = Endpoint(socket_path="/protected/left.sock")
    raw = {"operation": "move", "request_id": "abc", "ok": True, "result": {"completed": True}}
    assert decode_response((json.dumps(raw) + "\n").encode(), "move", "abc", endpoint)["completed"]
    with pytest.raises(ArmError) as error:
        decode_response((json.dumps(raw) + "\n").encode(), "move", "different", endpoint)
    assert error.value.uncertain
    with pytest.raises(ArmError):
        decode_response(b'{"ok":true}', "move", "abc", endpoint)


async def test_transport_forbids_authority_and_admin_before_connect():
    transport = ProtectedTransport(Endpoint(socket_path="/does-not-exist"))
    for operation, values in [
        ("enable", {}),
        ("move", {"operator_access": True}),
        ("move", {"resource_id": "other"}),
        ("move", {"arm": "right"}),
    ]:
        with pytest.raises(ArmError) as error:
            await transport.request(operation, values, "id", 1)
        assert error.value.code in {"unsupported", "invalid_request", "operator_approval_required"}


def test_ssh_target_cannot_inject_options():
    with pytest.raises(ValidationError):
        Endpoint(
            transport="ssh",
            ssh_host="-oProxyCommand=bad",
            ssh_user="user",
            identity_file="/keys/key",
            known_hosts_file="/keys/hosts",
        )
