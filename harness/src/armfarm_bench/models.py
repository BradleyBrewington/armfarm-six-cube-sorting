import asyncio
import json

from inspect_ai.model import (
    ChatCompletionChoice,
    ChatMessageAssistant,
    ContentReasoning,
    GenerateConfig,
    ModelOutput,
    ModelUsage,
    get_model,
)
from inspect_ai.tool import ToolCall, ToolInfo


class InspectModel:
    def __init__(self, trial):
        capture = trial.reasoning_capture == "summary"
        provider = trial.model.split("/", 1)[0]
        effort = trial.reasoning_effort or ("medium" if capture else None)
        self.config = GenerateConfig(
            max_retries=0,
            timeout=trial.limits.model_timeout_s,
            max_tokens=trial.max_output_tokens,
            parallel_tool_calls=True,
            internal_tools=False,
            fallback_models=[],
            cache=False,
            batch=False,
            reasoning_effort=effort,
            reasoning_summary=("auto" if capture else "none") if provider == "openai" else None,
            reasoning_history="all",
        )
        model_args = {"responses_api": True} if capture and provider == "openai" else {}
        self.model = get_model(
            trial.model, config=self.config, memoize=False, streaming=False, **model_args
        )
        # These capability methods and wire mappings are pinned by the Inspect lock
        # and exercised by real adapter/SDK loopback tests. Never silently downgrade.
        checks = {
            "openai": "has_reasoning_options",
            "anthropic": "is_thinking_model",
            "google": "is_gemini_thinking",
        }
        if capture and not getattr(self.model.api, checks[provider])():
            raise ValueError(f"Reasoning summary capture is not supported by {trial.model}")
        self.reasoning_policy = {
            "capture": trial.reasoning_capture,
            "effort": effort,
            "history": "all",
            "provider_request": (
                {
                    "openai": "Responses API reasoning.summary=auto",
                    "anthropic": "thinking enabled/adaptive; display=summarized",
                    "google": "thinking_config.include_thoughts=true",
                }[provider]
                if capture
                else "no explicit summary request; returned metadata still retained"
            ),
            "output": "provider-exposed summaries; opaque state retained separately",
        }

    async def generate(self, messages, contract):
        # ToolInfo only describes functions. Inspect does not execute any tools here.
        tools = [ToolInfo.model_validate(item) for item in contract]
        return await self.model.generate(input=messages, tools=tools, cache=False)


def reasoning_record(output, call_index, capture):
    """Readable per-response export; opaque tokens remain in the original response."""
    content = output.message.content
    blocks = []
    for block in content if isinstance(content, list) else []:
        if not isinstance(block, ContentReasoning):
            continue
        # OpenAI stores encrypted state in redacted reasoning and readable text
        # in summary. Never present the encrypted field as a human-readable trace.
        text = block.summary or (block.reasoning if not block.redacted else "")
        blocks.append(
            {
                "text": text,
                "redacted": block.redacted,
                "has_opaque_state": bool(block.signature) or block.redacted,
            }
        )
    status = (
        "readable"
        if any(b["text"] for b in blocks)
        else ("opaque_only" if blocks else "not_returned")
    )
    return {
        "model_call": call_index,
        "model": output.model,
        "capture": capture,
        "status": status,
        "blocks": blocks,
        "tool_call_ids": [call.id for call in output.message.tool_calls or []],
        "reasoning_tokens": output.usage.reasoning_tokens if output.usage else None,
    }


def tool_output(name, arguments, call_id="test-call"):
    return ModelOutput(
        model="scripted/demo",
        choices=[
            ChatCompletionChoice(
                message=ChatMessageAssistant(
                    content="", tool_calls=[ToolCall(call_id, name, arguments)]
                ),
                stop_reason="tool_calls",
            )
        ],
        usage=ModelUsage(),
    )


class ScriptedDemo:
    """Exercises the real loop and tool protocol, with no provider calls."""

    def __init__(self):
        self.turn = 0

    async def generate(self, messages, contract):
        await asyncio.sleep(0)
        sequence = [
            ("observe", {"arm": "left"}),
            ("observe", {"arm": "right"}),
            ("camera", {"camera_id": "overhead"}),
            ("submit_move", {"arm": "right", "x_mm": 0.0, "y_mm": 0.0, "z_mm": 110.0}),
            ("submit_move", {"arm": "left", "x_mm": 0.0, "y_mm": 0.0, "z_mm": 110.0}),
        ]
        if self.turn < len(sequence):
            name, args = sequence[self.turn]
        else:
            pending = set()
            for message in messages:
                if not isinstance(message.content, str):
                    continue
                try:
                    data = json.loads(message.content)
                except ValueError:
                    continue
                if not isinstance(data, dict):
                    continue
                if data.get("status") == "submitted":
                    pending.add(data["job_id"])
                for event in data.get("events", []):
                    pending.discard(event.get("job_id"))
            name, args = (
                ("wait_events", {"timeout_s": 30.0})
                if pending
                else ("finish", {"summary": "Software-only two-arm scheduling demo completed."})
            )
        self.turn += 1
        return tool_output(name, args, f"demo-{self.turn}")
