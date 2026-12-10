"""Exercise real Inspect + provider SDK serialization against loopback-only fixtures.

These are protocol integration tests, not live model performance tests.
"""

import copy
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest
from inspect_ai.model import (
    ChatMessageSystem,
    ChatMessageTool,
    ChatMessageUser,
    ContentImage,
    ContentText,
)

import armfarm_bench.models as models
from armfarm_bench.config import TrialConfig
from armfarm_bench.fake import FakeStation
from armfarm_bench.protocol import SYSTEM_PROMPT, tool_contract


@pytest.mark.parametrize(
    "model_name", ["openai/gpt-5", "anthropic/claude-sonnet-4-5", "google/gemini-2.5-pro"]
)
@pytest.mark.parametrize("capture", ["summary", "not_requested"])
async def test_real_provider_adapter_tool_and_image_roundtrip(monkeypatch, model_name, capture):
    requests = []
    reasoning_text = "Inspect the latest camera image before choosing a target."
    signature = "c2lnbmVkLWZpeHR1cmU="

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            if "countTokens" in self.path or "count_tokens" in self.path:
                response = {"totalTokens": 10, "input_tokens": 10}
            else:
                requests.append((self.path, payload))
                name = "camera" if len(requests) == 1 else "finish"
                arguments = {"camera_id": "overhead"} if name == "camera" else {"summary": "test"}
                call_id = f"call-{len(requests)}"
                if model_name.startswith("openai/") and "responses" in self.path:
                    response = {
                        "id": "resp-" + call_id,
                        "object": "response",
                        "created_at": 1,
                        "status": "completed",
                        "model": "gpt-5",
                        "output": [
                            {
                                "id": "fc-" + call_id,
                                "type": "function_call",
                                "call_id": call_id,
                                "name": name,
                                "arguments": json.dumps(arguments),
                            }
                        ],
                        "usage": {"input_tokens": 10, "output_tokens": 5, "total_tokens": 15},
                    }
                elif model_name.startswith("openai/"):
                    response = {
                        "id": call_id,
                        "object": "chat.completion",
                        "created": 1,
                        "model": "gpt-5",
                        "choices": [
                            {
                                "index": 0,
                                "finish_reason": "tool_calls",
                                "message": {
                                    "role": "assistant",
                                    "content": None,
                                    "tool_calls": [
                                        {
                                            "id": call_id,
                                            "type": "function",
                                            "function": {
                                                "name": name,
                                                "arguments": json.dumps(arguments),
                                            },
                                        }
                                    ],
                                },
                            }
                        ],
                        "usage": {"prompt_tokens": 10, "completion_tokens": 5, "total_tokens": 15},
                    }
                elif model_name.startswith("anthropic/"):
                    response = {
                        "id": call_id,
                        "type": "message",
                        "role": "assistant",
                        "model": "claude-sonnet-4-5",
                        "content": [
                            {"type": "tool_use", "id": call_id, "name": name, "input": arguments}
                        ],
                        "stop_reason": "tool_use",
                        "stop_sequence": None,
                        "usage": {"input_tokens": 10, "output_tokens": 5},
                    }
                else:
                    response = {
                        "candidates": [
                            {
                                "content": {
                                    "role": "model",
                                    "parts": [{"functionCall": {"name": name, "args": arguments}}],
                                },
                                "finishReason": "STOP",
                            }
                        ],
                        "usageMetadata": {
                            "promptTokenCount": 10,
                            "candidatesTokenCount": 5,
                            "totalTokenCount": 15,
                        },
                        "modelVersion": "gemini-2.5-pro",
                    }
                if len(requests) == 1:
                    if model_name.startswith("openai/") and "responses" in self.path:
                        second = copy.deepcopy(response["output"][0])
                        second.update(
                            id="fc-second",
                            call_id="call-second",
                            name="observe",
                            arguments=json.dumps({"arm": "left"}),
                        )
                        response["output"].append(second)
                    elif model_name.startswith("openai/"):
                        second = {
                            "id": "call-second",
                            "type": "function",
                            "function": {
                                "name": "observe",
                                "arguments": json.dumps({"arm": "left"}),
                            },
                        }
                        response["choices"][0]["message"]["tool_calls"].append(second)
                    elif model_name.startswith("anthropic/"):
                        response["content"].append(
                            {
                                "type": "tool_use",
                                "id": "call-second",
                                "name": "observe",
                                "input": {"arm": "left"},
                            }
                        )
                    else:
                        response["candidates"][0]["content"]["parts"].append(
                            {"functionCall": {"name": "observe", "args": {"arm": "left"}}}
                        )
                if capture == "summary":
                    if model_name.startswith("openai/"):
                        response["output"].insert(
                            0,
                            {
                                "id": "rs-" + call_id,
                                "type": "reasoning",
                                "summary": [{"type": "summary_text", "text": reasoning_text}],
                                "encrypted_content": signature,
                            },
                        )
                    elif model_name.startswith("anthropic/"):
                        response["content"].insert(
                            0,
                            {
                                "type": "thinking",
                                "thinking": reasoning_text,
                                "signature": signature,
                            },
                        )
                    else:
                        response["candidates"][0]["content"]["parts"].insert(
                            0,
                            {
                                "text": reasoning_text,
                                "thought": True,
                            },
                        )
                        response["candidates"][0]["content"]["parts"][-1]["thoughtSignature"] = (
                            signature
                        )
            wire = json.dumps(response).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(wire)))
            self.end_headers()
            self.wfile.write(wire)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    original = models.get_model

    def local_model(name, **kwargs):
        return original(
            name, base_url=f"http://127.0.0.1:{server.server_port}", api_key="fixture-key", **kwargs
        )

    monkeypatch.setattr(models, "get_model", local_model)
    try:
        import base64

        model = models.InspectModel(
            TrialConfig(
                task_id="adapter-test", prompt="test", model=model_name, reasoning_capture=capture
            )
        )
        messages = [
            ChatMessageSystem(content=SYSTEM_PROMPT),
            ChatMessageUser(content="Use the camera."),
        ]
        contract = tool_contract(False)
        first = await model.generate(messages, contract)
        assert len(first.message.tool_calls) == 2
        assert first.message.tool_calls[0].function == "camera"
        call = first.message.tool_calls[0]
        second_call = first.message.tool_calls[1]
        assert second_call.function == "observe"
        encoded = base64.b64encode(FakeStation().jpeg).decode()
        messages += [
            first.message,
            ChatMessageTool(
                tool_call_id=call.id,
                function=call.function,
                content=[
                    ContentText(text='{"available":true}'),
                    ContentImage(image="data:image/jpeg;base64," + encoded),
                ],
            ),
            ChatMessageTool(
                tool_call_id=second_call.id,
                function=second_call.function,
                content='{"arm":"left","fresh":true}',
            ),
        ]
        second = await model.generate(messages, contract)
        assert second.message.tool_calls[0].function == "finish"
        assert len(requests) == 2

        def strings(value):
            if isinstance(value, str):
                yield value
            elif isinstance(value, dict):
                for item in value.values():
                    yield from strings(item)
            elif isinstance(value, list):
                for item in value:
                    yield from strings(item)

        # Google uses URL-safe base64; verify identical image bytes across wire encodings.
        image_bytes = base64.b64decode(encoded)
        found_image = False
        for value in strings(requests[1][1]):
            if value.startswith("data:image/"):
                value = value.split(",", 1)[1]
            try:
                found_image |= base64.urlsafe_b64decode(value) == image_bytes
            except (ValueError, UnicodeError):
                pass
        assert found_image
        assert "submit_move" in json.dumps(requests[0][1])
        assert "exec_command" not in json.dumps(requests[0][1])
        assert second.usage.total_tokens == 15
        if capture == "summary":
            record = models.reasoning_record(first, 1, capture)
            assert record["status"] == "readable"
            assert reasoning_text in [block["text"] for block in record["blocks"]]
            assert record["tool_call_ids"] == [call.id, second_call.id]
            body = requests[0][1]
            if model_name.startswith("openai/"):
                assert "responses" in requests[0][0]
                assert body["reasoning"]["summary"] == "auto"
                assert body["reasoning"]["effort"] == "medium"
                assert body["parallel_tool_calls"] is True
            elif model_name.startswith("anthropic/"):
                assert body["thinking"]["type"] == "enabled"
                assert body["thinking"]["display"] == "summarized"
                assert body["thinking"]["budget_tokens"] > 0
            else:
                thinking = body["generationConfig"]["thinkingConfig"]
                assert thinking.get("includeThoughts", thinking.get("include_thoughts")) is True
            assert signature in json.dumps(requests[1][1])
        assert "fresh" in json.dumps(requests[1][1])
        assert model.config.parallel_tool_calls is True
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
