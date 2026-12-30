# ISO 62304 Traceability Matrix (Demo)

| Req ID | Requirement | Design Ref | Verification / Test | Safety Class |
| :--- | :--- | :--- | :--- | :--- |
| REQ-01 | Reject out-of-bounds target coordinates | `coord_transform.hpp` | `test_bounds_clamp` | Class B |
| REQ-02 | Deterministic lead-lag compensation with zero heap | `compensator.hpp` | `test_lead_lag_step` | Class B |
| REQ-03 | Detect CRC32/frame corruption on host-MCU link | `frame_codec.hpp` | `test_crc_reject` | Class B |
