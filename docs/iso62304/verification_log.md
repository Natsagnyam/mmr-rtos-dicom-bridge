# ISO 62304 Verification Record

- Timestamp (UTC): 2026-12-30T14:31:41Z
- Git Commit: 8d038e3
- Compiler: c++ (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0
- JUnit Report: tests/build/junit.xml
- PTY Loopback: PASSED (TargetCmd COBS + CRC32 + clamp)

| Date | Req ID | Commit | Artifact / Test | Result | Notes |
|---|---|---|---|---|---|
| 2026-12-30 | REQ-04 | 6a62154 | TelemetryBridge + PTY loopback (/dev/pts/1) | PASS | COBS+CRC32 polling, 250 ms LINK STALE / WATCHDOG status in window title |
