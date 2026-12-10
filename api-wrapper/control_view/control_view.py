"""Small, display-only views of native ArmFarm replies. Never used for control."""

from copy import deepcopy
import math

ALIASES = {
    "nudge-plan": "nudge_plan", "nudge": "nudge_move",
    "rotate-plan": "rotate_plan", "rotate": "rotate",
    "plan-pair": "plan_pair", "stop-pair": "stop_pair",
    "stage-pair": "stage_pair", "execute-pair": "execute_pair",
    "gripper-pair": "gripper_pair", "observe-pair": "observe_pair",
    "EnterParkingSpotAction": "park", "LeaveParkingSpotAction": "move",
}
ALERTS = ("error", "errors", "fault", "faults", "warning", "warnings")
OUTCOMES = (
    "planned", "executed", "reached", "outcome_unknown", "paused",
    "resume_required", "stop_generation", "expected_stop_generation",
    "recovery_required", "peer_recovery_required", "reset_required",
    "hold_confirmed", "confirmed", "requested", "disabled", "reset",
    "unpacked", "cancelled", "stopped", "needs_operator", "requires_inspection",
)
MOTIONS = {"move", "nudge_move", "rotate", "go", "gripper", "gripper_pair",
           "park", "unpack", "enable", "disable", "reset_broker", "stop", "stop_pair",
           "stage_pair", "execute_pair", "turn_start", "turn_end"}


def _copy_fields(out, source, fields):
    for key in fields:
        if key in source:
            out[key] = deepcopy(source[key])


def _alerts(out, source):
    for key in ALERTS:
        if source.get(key) not in (None, "", [], {}):
            out[key] = deepcopy(source[key])
    _copy_fields(out, source, OUTCOMES)
    # These nested flags are decisions, whereas the remaining provenance is not.
    for key in ("broker_reset", "clean_startup_policy", "recovery_assessment"):
        item = source.get(key)
        if isinstance(item, dict):
            if any(item.get(flag) is True for flag in
                   ("needed", "reset_required", "interrupted_session_recovery_required",
                    "peer_recovery_required")):
                out[key] = deepcopy(item)


def _state(out, source):
    state = source.get("session_state", source.get("state"))
    if state is not None:
        out["state"] = "parked" if state == "fold" else state


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _observation(source, positions):
    out = {}
    _state(out, source)
    out["fresh"] = source.get("fresh")
    motors = source.get("motors")
    complete = (isinstance(motors, list) and len(motors) == 7
                and all(isinstance(m, dict) for m in motors)
                and all(type(m.get("id")) is int for m in motors)
                and {m["id"] for m in motors} == set(range(1, 8))
                and all(m.get("connected") is True and type(m.get("status")) is int
                        and m["status"] in (0, 1) for m in motors))
    out["enabled_motors"] = (sum(m["status"] == 1 for m in motors)
                              if complete and source.get("fresh") is True else None)
    if not complete:
        out["feedback_complete"] = False
    if source.get("fresh") is not True:
        _copy_fields(out, source, ("age_seconds",))
    problems = []
    for motor in motors if isinstance(motors, list) else []:
        if not isinstance(motor, dict):
            continue
        if motor.get("faults") or motor.get("status") not in (0, 1) or motor.get("connected") is not True:
            problems.append({k: deepcopy(motor[k]) for k in
                             ("id", "name", "connected", "status", "faults", "current_a", "temperature_c")
                             if k in motor})
    if problems:
        out["motor_faults"] = problems
    _alerts(out, source)
    for key in ("motion_owner", "queue_position"):
        if source.get(key) is not None:
            out[key] = source[key]
    gripper = source.get("gripper")
    if isinstance(gripper, dict) and "opening" in gripper:
        out["gripper_opening"] = gripper["opening"]
    if positions:
        _copy_fields(out, source, ("joints_deg", "position_mm", "frame"))
    return out


def _preview(source, positions):
    out = {}
    _copy_fields(out, source, ("target", "fixed_stroke_mm", "preview_sha256", "stage_id"))
    _alerts(out, source)
    route, start = source.get("route"), source.get("start_rad")
    if (isinstance(route, list) and route and isinstance(start, list) and len(start) == 6
            and all(_finite(q) for q in start)
            and all(isinstance(p, list) and len(p) == 6 and all(_finite(q) for q in p) for p in route)):
        excursion = [max(abs(p[j] - start[j]) for p in route) for j in range(6)]
        endpoint = [abs(route[-1][j] - start[j]) for j in range(6)]
        out["route"] = {
            "waypoints": len(route),
            "max_joint_excursion_deg": [round(math.degrees(q), 3) for q in excursion],
            "extra_travel": any(a > b + math.radians(.5) for a, b in zip(excursion, endpoint)),
        }
    elif "route" in source:
        # An unfamiliar shape is not silently represented as a safe/empty route.
        out["route"] = deepcopy(route)
    elif "route_summary" in source:
        out["route_summary"] = deepcopy(source["route_summary"])
    if positions:
        _copy_fields(out, source, ("joint_deg", "start_rad"))
    _copy_fields(out, source, ("motion_envelope_receipt", "members", "scene_receipts"))
    return out


def compact_response(value, operation=None, arm=None, *, positions=False):
    """Project a reply without changing it; absent/stale data never becomes healthy."""
    if not isinstance(value, dict):
        return deepcopy(value)
    operation = ALIASES.get(operation or value.get("operation"), operation or value.get("operation"))
    known = operation in {"observe", "observe_pair", "capabilities", "plan", "nudge_plan", "rotate_plan", "plan_pair"} | MOTIONS
    if not known:
        return deepcopy(value)
    body = value.get("result") if isinstance(value.get("result"), dict) else value
    out = {}
    selected_arm = value.get("arm", body.get("arm", arm))
    if selected_arm is not None:
        out["arm"] = selected_arm
    if "ok" in value:
        out["ok"] = value["ok"]
    _copy_fields(out, value, ("request_id",))
    _copy_fields(out, body, ("request_id",))
    _state(out, value)
    _alerts(out, value)
    if value.get("ok") is False or value.get("error"):
        _copy_fields(out, value, ("request_id", "executed", "reached", "planned", "outcome_unknown"))
        # Preserve any nested recovery evidence accompanying a failure.
        if body is not value:
            out["result"] = deepcopy(body)
        return out
    if operation == "observe":
        out.update(_observation(body, positions))
    elif operation == "observe_pair":
        _copy_fields(out, body, ("complete",))
        out["members"] = {}
        for side, member in body.get("members", {}).items():
            if not isinstance(member, dict) or member.get("ok") is False:
                out["members"][side] = deepcopy(member)
            else:
                out["members"][side] = compact_response(member.get("observed", member), "observe", side, positions=positions)
    elif operation == "capabilities":
        _state(out, body)
        _copy_fields(out, body, ("operations", "modes", "cooperative", "concurrent_grippers",
                                "recovery_required", "rental_prepare_available", "rental_prepare_blocked"))
        _alerts(out, body)
    elif operation in ("plan", "nudge_plan", "rotate_plan", "plan_pair"):
        if "preview" in body:
            out["preview"] = compact_response(body["preview"], "plan", arm, positions=positions)
            _alerts(out, body)
        else:
            out.update(_preview(body, positions))
    else:
        _state(out, body)
        _alerts(out, body)
        _copy_fields(out, body, ("endpoint_error_deg", "opening", "stroke_mm", "actual_opening",
                                "completed", "current_limited", "contact_hold", "contact_acceptance",
                                "requires_lift_verification", "hold_target_met", "gripper_outcome",
                                "stage_id", "preview_sha256", "members", "motion_envelope_receipt"))
        if positions:
            _copy_fields(out, body, ("target", "joints_deg"))
        # Compound native helpers perform their normal observe/plan/action sequence.
        for key, op in (("preview", "plan"), ("receipt", operation), ("stop", "stop")):
            if isinstance(body.get(key), dict):
                out[key] = compact_response(body[key], op, arm, positions=positions)
    return out
