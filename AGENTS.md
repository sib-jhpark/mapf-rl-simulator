# MAPF-RL Simulator

Rust/Tokio virtual robots interpret orders, simulate motion and sensors, inject faults, infer locally and enforce safety. Use only versioned Core REST/WebSocket APIs. Never access Redis or PostgreSQL directly. Simulator has final authority to reject, slow or stop motion regardless of Core or policy requests.

## Runtime and policy

- Prefer clear names, small units and direct control flow. Avoid duplication and speculative abstractions, extensions or configuration. Handle errors at boundaries where recovery or context helps. Never mask bugs.
- Use separate modules for protocol, simulation state, inference, safety and time. Inject time and randomness. Identical scenarios, seeds, configurations, models and event sequences must replay deterministically without wall-clock dependence.
- Isolate ONNX inference, heavy collision checks, filesystem I/O and CPU-bound work from Tokio executors. Watch hot-loop allocations. Optimize only with measurements. Keep safety logic readable.
- Treat messages and artifacts as untrusted. Before Ready, validate schemas, versions, dimensions, ranges, checksums and compatibility. Handle disconnects, timeouts, malformed input, stale `orderUpdateId` and duplicates without panic or stale replay.
- Use explicit frames and units, centralize conversions and reject invalid or non-finite floats.
- Load only approved immutable packages with `model.onnx`, `manifest.json`, observation/action schemas, normalization and checksums. Before use verify policy ID/version, contract versions, I/O shapes, normalization parameters, checksum and minimum simulator version.
- Report active policy version. Fail safe on load or inference validation failure. Convert output to a candidate action. Always check permitted path, obstacle clearance, minimum separation, speed/acceleration limits, emergency stop and communication timeout deterministically, regardless of confidence.
- Flag trusted policy output, safety bypasses, nondeterminism or unrecorded seed/configuration, blocking async work, input-triggered panics and stale reconnect commands.

## Validation and commits

- Seed tests for kinematics, sensing, inference adapters, safety rejection and time. Cover crossings, narrow corridors, deadlocks, dynamic obstacles, packet delay/loss/duplication, reconnects, invalid artifacts, NaN/Infinity and inference timeout. Add contract tests against Core schemas and regression scenarios with stable metrics.
- Follow `Cargo.toml` and checked-in tooling. Report missing scaffold explicitly. Run narrow checks first, including focused `cargo test` as applicable. Before staging Rust, run `cargo fmt --check`, fix with `cargo fmt` and recheck. Run `cargo clippy` with configured flags when practical.
- Review the diff, split unrelated changes and propose exact files and message. Commit only approved files after user confirmation.

```text
type(scope): concise English summary

- type(scope): 제목의 한국어 번역.
- English detail.
- 한국어 세부 사항.
```

## Recommended Codex profile

Default to `gpt-5.6-sol` with `high` reasoning. Use `xhigh` for concurrency, determinism, policy-runtime compatibility and safety-critical reviews.
