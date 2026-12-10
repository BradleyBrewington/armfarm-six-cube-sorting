# Runtime architecture

Each station has an independent process and model conversation. All three deployed
instances use the same application image, tool definitions and experiment policy.
Station IDs, bindings and model selection are data, not per-station code branches.

```mermaid
flowchart LR
    Model[Provider model API] <--> Loop[Inspect-backed custom loop]
    Loop --> Tools[Typed allowlist]
    Tools --> Jobs[Application job executor]
    Jobs --> Left[Protected left binding]
    Jobs --> Right[Protected right binding]
    Left --> Controller[Station controller]
    Right --> Controller
    Jobs --> Events[Completion queue]
    Events --> Loop
    Tools --> Reads[Independent observation / camera / stop connections]
    Reads --> Controller
    Loop --> Evidence[Managed evidence bundle]
    Jobs --> Evidence
```

## Scheduling

Submission validates a fixed schema, records dependencies on outstanding jobs for
the affected arms, writes a durable record and returns an immediate receipt.
The executor's station lock serializes individual jobs; a native pair job holds it
while the station coordinates both arms. Failed predecessors cancel dependents.
It checks fresh
feedback immediately before dispatch. Reads and Stop do not take that lock.
The receipt is delivered to the model while the background task is running/queued.

A completed controller call queues a compact result keyed by application job ID
and the same controller request ID. The loop drains completion events before each
model request or inside wait_events. It preserves ordering and never reuses a closed
model tool-call ID to deliver a second response. Provider-specific reasoning and
signature blocks are carried forward unchanged.

Only one model generation is active per conversation. A fatal job outcome wakes
the loop, cancels a pending generation and initiates closeout. A monotonic overall
deadline, when configured, covers model and tool waits. Overall time and cumulative
token limits default to disabled; per-request timeouts and other caps remain.
OS/process failure protection remains with
the independent station watchdog. Normal closeout attempts both stops concurrently
and checks stationary feedback, without issuing home, disable or reset.

## Data and authority

The model sees task instructions, registered JSON schemas, compact API results,
verified inline camera images and completion events. It cannot choose connections,
station identities, credentials, output paths, Python code or controller settings.
The dispatcher, rather than a prompt instruction, enforces the tool allowlist.

The application trusts operator configuration, installed dependencies and the
protected API. It does not claim to sandbox malicious application code. A read-only,
unprivileged container limits incidental host access; the model itself has no code
execution tool. Tool responses and images are data, never interpolated into shell
commands or promoted into system instructions.

## Evidence and recovery

The JSONL journal retains model messages/responses, exact API payloads/results,
submission and dispatch receipts, events and delivery timestamps. Images are also
stored by SHA-256. Tool metadata is filtered only for model consumption; the original
result remains in the journal. Subscription credits do not change recorded usage.

A physical trial writes an unresolved marker before creating the model loop. Clean
closeout removes it. Crash/ambiguous outcomes retain it. No replay, automatic reset,
or implicit resume is attempted. Operator resolution is an explicit audit record,
not a hardware command. API-side exclusive leases are required even though a local
file lock also prevents two processes using the same station data directory.

## Validation levels

1. Unit and scheduler tests: software fixtures, including long movement latency,
   malformed tool input, cancellation races, deadline stops and corrupt camera chunks.
2. Provider protocol integration: actual Inspect adapters and provider SDKs against
   local HTTP fixtures; verify tool calls, results, exact image bytes and usage.
3. Linux/Windows application CI and restricted networkless container demonstration.
4. Operator-provisioned read-only doctor and later physical trials. Level 4 is not
   implied by passing software tests. No paid inference or physical movement is
   needed for levels 1–3.
