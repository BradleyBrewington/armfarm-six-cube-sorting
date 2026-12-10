from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

Arm = Literal["left", "right"]
Identifier = Annotated[str, Field(pattern=r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")]


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)


class Endpoint(Strict):
    transport: Literal["unix", "ssh", "operator_local"] = "unix"
    socket_path: str | None = None
    ssh_host: str | None = None
    ssh_user: str | None = None
    identity_file: str | None = None
    known_hosts_file: str | None = None
    resource_id: Identifier | None = None
    operator_settings: str | None = None
    operator_client_dir: str | None = None

    @model_validator(mode="after")
    def endpoint_valid(self):
        import re

        if self.transport == "operator_local":
            if any(
                (
                    self.socket_path,
                    self.ssh_host,
                    self.ssh_user,
                    self.identity_file,
                    self.known_hosts_file,
                    self.resource_id,
                )
            ):
                raise ValueError("Operator endpoints cannot also bind protected transports")
            if not all(
                p and p.startswith("/") for p in (self.operator_settings, self.operator_client_dir)
            ):
                raise ValueError("Operator endpoints require absolute settings and client paths")
            return self
        if self.operator_settings or self.operator_client_dir:
            raise ValueError("Operator fields require the explicit operator_local transport")
        if self.transport == "unix":
            if not self.socket_path or not self.socket_path.startswith("/"):
                raise ValueError("unix endpoint requires an absolute socket_path")
            if any((self.ssh_host, self.ssh_user, self.identity_file, self.known_hosts_file)):
                raise ValueError("SSH fields are not valid for unix endpoints")
        else:
            if self.socket_path:
                raise ValueError("socket_path is not valid for SSH endpoints")
            for value in (self.ssh_host, self.ssh_user):
                if not value or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", value):
                    raise ValueError("SSH host/user must be fixed names, not command arguments")
            for value in (self.identity_file, self.known_hosts_file):
                if not value or not Path(value).is_absolute():
                    raise ValueError("SSH identity and known-hosts paths must be absolute")
        return self


class StationConfig(Strict):
    schema_version: Literal[1] = 1
    station_id: Identifier
    backend: Literal["protected", "operator", "fake"] = "protected"
    motion_mode: Literal["station_serial"] = "station_serial"
    endpoints: dict[Arm, Endpoint] = Field(default_factory=dict)
    # A required independent operator/lease watchdog; this app is not a safety controller.
    external_watchdog_confirmed: bool = False
    expected_controller_revision: str | None = None
    rpc_timeout_s: float = Field(default=210.0, gt=0, le=600)
    read_timeout_s: float = Field(default=15.0, gt=0, le=60)
    max_observation_age_s: float = Field(default=2.0, gt=0, le=10)
    fake_motion_s: float = Field(default=0.25, ge=0, le=60)

    @model_validator(mode="after")
    def both_arms(self):
        if self.backend != "fake" and set(self.endpoints) != {"left", "right"}:
            raise ValueError("Supply endpoints for exactly left and right")
        if self.backend == "fake" and self.endpoints:
            raise ValueError("Fake mode never accepts physical endpoints")
        if any(
            (e.transport == "operator_local") != (self.backend == "operator")
            for e in self.endpoints.values()
        ):
            raise ValueError("Operator transport requires the explicit operator backend")
        return self


class Limits(Strict):
    wall_time_s: float | None = Field(default=None, gt=0)
    model_timeout_s: float = Field(default=90.0, gt=0, le=600)
    max_model_calls: int = Field(default=100, gt=0, le=1000)
    max_tool_calls: int = Field(default=200, gt=0, le=3000)
    max_actions: int = Field(default=60, gt=0, le=1000)
    max_images: int = Field(default=40, gt=0, le=1000)
    max_total_tokens: int | None = Field(default=None, gt=0)


class OperatorApproval(Strict):
    """One-use operator attestation, supplied in trusted trial configuration only."""

    arm: Arm
    operation: Literal["enable", "disable", "reset_broker", "super_reset", "resume"]
    expected_stop_generation: int = Field(ge=0)


class TrialConfig(Strict):
    allocation_id: Identifier | None = None
    task_id: Identifier
    prompt: str = Field(min_length=1, max_length=16000)
    model: str = Field(default="scripted/demo", min_length=1)
    reasoning_capture: Literal["summary", "not_requested"] = "summary"
    reasoning_effort: Literal["none", "minimal", "low", "medium", "high", "xhigh", "max"] | None = (
        None
    )
    max_output_tokens: int = Field(default=4096, gt=0, le=64000)
    limits: Limits = Field(default_factory=Limits)
    required_cameras: list[Literal["overhead", "wrist_left", "wrist_right"]] = Field(
        default_factory=lambda: ["overhead"]
    )
    require_projection: bool = False
    operator_approvals: list[OperatorApproval] = Field(default_factory=list, max_length=20)

    @model_validator(mode="after")
    def provider_valid(self):
        if self.model != "scripted/demo" and not self.model.startswith(
            ("openai/", "anthropic/", "google/")
        ):
            raise ValueError("Select an openai/, anthropic/, or google/ model")
        if self.reasoning_capture == "summary" and self.reasoning_effort == "none":
            raise ValueError("Summary capture requires reasoning; choose an effort other than none")
        return self


def load(path: str | Path, cls):
    return cls.model_validate(json.loads(Path(path).read_text(encoding="utf-8")))


def digest(value) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()
