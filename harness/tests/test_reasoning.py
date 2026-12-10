import json

import pytest
from inspect_ai.model import ContentReasoning
from pydantic import ValidationError

import armfarm_bench.models as models
from armfarm_bench.config import StationConfig, TrialConfig
from armfarm_bench.runner import run_trial


def test_capture_requires_enabled_reasoning():
    with pytest.raises(ValidationError, match="requires reasoning"):
        TrialConfig(task_id="test", prompt="test", reasoning_effort="none")


def test_unsupported_model_does_not_silently_drop_capture(monkeypatch):
    original = models.get_model

    def fixture_model(name, **kwargs):
        return original(name, api_key="fixture-key", **kwargs)

    monkeypatch.setattr(models, "get_model", fixture_model)
    with pytest.raises(ValueError, match="not supported"):
        models.InspectModel(TrialConfig(task_id="test", prompt="test", model="openai/gpt-4.1"))


def test_opaque_state_is_not_exported_as_readable_reasoning():
    output = models.tool_output("finish", {"summary": "Done"})
    output.message.content = [ContentReasoning(reasoning="opaque-secret", redacted=True)]
    record = models.reasoning_record(output, 1, "summary")
    assert record["status"] == "opaque_only"
    assert "opaque-secret" not in json.dumps(record)
    output.message.content[0].summary = "A provider-visible summary"
    record = models.reasoning_record(output, 1, "summary")
    assert record["status"] == "readable"
    assert record["blocks"][0]["text"] == "A provider-visible summary"
    assert output.message.content[0].reasoning == "opaque-secret"


async def test_reasoning_export_correlates_with_model_response(tmp_path):
    class ThinkingModel:
        async def generate(self, messages, contract):
            output = models.tool_output("finish", {"summary": "Done"}, "finish-1")
            output.message.content = [ContentReasoning(reasoning="Task already satisfied.")]
            return output

    path, result = await run_trial(
        StationConfig(station_id="test", backend="fake"),
        TrialConfig(task_id="test", prompt="test"),
        tmp_path,
        model=ThinkingModel(),
    )
    record = json.loads((path / "reasoning.jsonl").read_text())
    assert record["model_call"] == 1
    assert record["tool_call_ids"] == ["finish-1"]
    assert record["blocks"][0]["text"] == "Task already satisfied."
    assert result["reasoning_responses"]["readable"] == 1
