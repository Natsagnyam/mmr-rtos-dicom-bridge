# mmr-rtos-dicom-bridge

Deterministic C++20 host-to-STM32 RTOS bridge prototype developed for regulated embedded systems and MRI-guided robotic intervention workflows (such as the Machnet Medical Robotics Senior Embedded C++ Software Engineer role). It pairs **COBS + IEEE CRC-32 framing**, **discrete lead-lag compensation**, **DICOM LPS-to-RAS coordinate transforms**, **static power-of-two ring buffers**, **GTest/CTest verification**, and **IEC 62304 traceability records**.

> **Scope & Safety Notice:** This repository is an engineering demonstration and verification harness—not a cleared medical device or clinical system.

---

## Table of Contents

1. [System Architecture](#system-architecture)
2. [Theory & Mathematical Models](#theory--mathematical-models)
   - [Discrete Lead-Lag Compensator](#discrete-lead-lag-compensator)
   - [Static Power-of-Two Ring Buffer & Cache Isolation](#static-power-of-two-ring-buffer--cache-isolation)
   - [COBS Framing & IEEE CRC-32](#cobs-framing--ieee-crc-32)
   - [DICOM Coordinate Systems & Rigid Transforms](#dicom-coordinate-systems--rigid-transforms)
   - [IEC 62304 Lifecycle & Safety Classification](#iec-62304-lifecycle--safety-classification)
3. [Repository Layout](#repository-layout)
4. [Build & Test Instructions](#build--test-instructions)
5. [Verified Test Results](#verified-test-results)
6. [Git & Release Hygiene](#git--release-hygiene)

---

## System Architecture

```text
+-------------------------------------------------------------------+
| Host Workstation (Ubuntu / Qt6 + OpenGLWidgets)                   |
|  - 3D ROI / needle-vector viewport                                |
|  - DICOM LPS -> RAS -> Robot workspace validation                 |
|  - TargetCmd / EStop framing & Telemetry audit logging            |
+---------------------------------+---------------------------------+
                                  | UART / USB-CDC (COBS + 0x00 + CRC32)
                                  v
+-------------------------------------------------------------------+
| STM32F302R8 (bldc-control-natska / Custom RTOS)                   |
|  - Phase-shifted tasks (RX parse, lead-lag control, TX telemetry) |
|  - Static power-of-two ring buffers (zero heap allocation)        |
|  - Bounds clamping, 250 ms watchdog, and E-stop latch             |
+-------------------------------------------------------------------+
Theory & Mathematical ModelsDiscrete Lead-Lag CompensatorThe compensator (firmware_bridge/compensator.hpp) implements a discrete-time pole-zero filter with explicit previous-input and previous-output state:$$y[k] = K \bigl(b_0 x[k] + b_1 x[k-1]\bigr) - a_1 y[k-1]$$In the Z-domain, this corresponds to:$$H(z) = K \frac{b_0 + b_1 z^{-1}}{1 + a_1 z^{-1}}$$In the interview context, lead-lag stages are used to shape phase margin and attenuate high-frequency command steps without integral windup or dynamic allocation.Static Power-of-Two Ring Buffer & Cache IsolationFor fixed-capacity capacity $N = 2^n$, modulo division is replaced by bitwise masking:$$\text{idx}_{\text{next}} = (\text{idx} + 1) \bmod 2^n = (\text{idx} + 1) \mathbin{\&} (2^n - 1)$$With one slot reserved to distinguish empty (head == tail) from full (((head + 1) & mask) == tail), usable capacity is $N - 1$. StaticRing<Pow2Capacity> enforces static_assert power-of-two sizing and alignas(64) placement on head_, tail_, and buf_ to reduce cache-line contention.(Engineering note for code reviews: in multi-core/RTOS production targets, pair cache-line isolation with explicit memory ordering/barriers or hardware-verified HAL primitives rather than relying on volatile alone, and keep distinct padding member names in C/C++ structs.)COBS Framing & IEEE CRC-32Wire layout (pre-COBS): [ver:1][msg_type:1][seq:2][payload_len:1][payload:N][crc32:4] (little-endian, N <= 32).CRC-32: Computed over ver .. payload using polynomial 0xEDB88320 (reflected IEEE 802.3).COBS + Delimiter: Encodes bytes so 0x00 never appears inside the payload, then appends a single 0x00 frame delimiter for UART/USB-CDC synchronization. Worst-case COBS length is:$$L_{\text{cobs}} \le L_{\text{raw}} + \left\lfloor \frac{L_{\text{raw}}}{254} \right\rfloor + 2$$DICOM Coordinate Systems & Rigid TransformsMedical imaging pipelines must reconcile scanner/patient conventions before driving an actuator:LPS (Left, Posterior, Superior): Standard DICOM patient coordinate basis.RAS (Right, Anterior, Superior): Common surgical/visualization basis; flips the first two axes:$$\mathbf{p}_{\text{RAS}} = \operatorname{diag}(-1, -1, 1)\,\mathbf{p}_{\text{LPS}} = \begin{bmatrix} -x_{\text{LPS}} \\ -y_{\text{LPS}} \\ z_{\text{LPS}} \end{bmatrix}$$Rigid transform & workspace guard:$$\mathbf{p}_{\text{robot}} = \mathbf{R}\,\mathbf{p}_{\text{src}} + \mathbf{t}, \qquad \mathbf{p}_{\text{robot}} \in [x_{\min}, x_{\max}] \times [y_{\min}, y_{\max}] \times [z_{\min}, z_{\max}]$$All inputs and outputs are checked with std::isfinite so NaN/Inf values are rejected before reaching kinematics or clamping stages.IEC 62304 Lifecycle & Safety ClassificationUnder IEC 62304 (Ed. 1 / A1:2015), software safety classes (Class A, Class B, Class C) reflect the worst-case severity of harm after external risk controls—assuming software failure—rather than device-level MDR/FDA classes alone. This repo tracks requirements-to-test evidence in docs/iso62304/traceability.md and appends commit-anchored runs to docs/iso62304/verification_log.md.Repository Layoutmmr-rtos-dicom-bridge/
├── docs/iso62304/
│   ├── traceability.md            # REQ-01..REQ-04 matrix
│   └── verification_log.md        # Timestamped commit & test record
├── firmware_bridge/
│   ├── compensator.hpp            # Lead-lag step & StaticRing<Pow2Capacity>
│   ├── frame_codec.hpp            # Packet encode/decode, CRC-32, bounds clamp
│   ├── cobs_codec.hpp             # COBS encode/decode
│   └── coord_transform.hpp        # LPS->RAS, rigid transform, finiteness & bounds
├── qt_viewer/
│   ├── CMakeLists.txt             # Qt6 Widgets + OpenGLWidgets starter
│   └── src/main.cpp               # 3D ROI & yaw indicator prototype
├── tests/
│   ├── CMakeLists.txt             # GTest / CTest configuration
│   ├── test_core.cpp              # Compensator, StaticRing, FrameCodec tests
│   ├── test_cobs_and_loopback.cpp # COBS & framed round-trip tests
│   └── test_coord_transform.cpp   # LPS->RAS, rigid transform, NaN rejection
└── tools/
    ├── pty_loopback_demo.cpp      # Raw-mode PTY COBS+CRC32 loopback harness
    └── record_verification.sh     # Build, CTest, JUnit XML, PTY, log writer
Build & Test InstructionsPrerequisites (Ubuntu 24.04)Bashsudo apt-get update
sudo apt-get install -y cmake g++ libgtest-dev
Run Full Verification SuiteBashcd ~/mmr-rtos-dicom-bridge
./tools/record_verification.sh
Run CTest & JUnit Export DirectlyBashcmake -S tests -B tests/build
cmake --build tests/build -j
ctest --test-dir tests/build --output-on-failure --output-junit tests/build/junit.xml
Optional: Qt6 Host Viewer BuildBashcmake -S qt_viewer -B qt_viewer/build
cmake --build qt_viewer/build -j
Verified Test ResultsRecorded on ASROCK-H81M using c++ (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0 and libgtest-dev 1.14.0:Check / SuiteResultDuration / NotesCompensatorTest.LeadLagStepMatchesDifferenceEquationPASS0.00sStaticRingTest.PushPopAndFullRejectPASS0.00sFrameCodecTest.RoundTripTargetCmdPASS0.00sFrameCodecTest.RejectsCorruptedCrcPASS0.00sFrameCodecTest.ClampsOutOfBoundsTargetPASS0.00sFrameCodecTest.CobsFramedTargetCmdAndEStopPASS0.00sCobsCodecTest.RoundTripWithZerosAndMaxRunPASS0.00sCobsCodecTest.RejectsEmbeddedZeroAndTruncationPASS0.00sPTY Loopback (pty_loopback_demo, raw mode)PASS/dev/pts/1, seq=1, yaw=12.5, depth=24Verification Log SnapshotRecordedCommit 8d038e3, 2026-12-30T14:31:41Z, tests/build/junit.xml(Note: After adding tests/test_coord_transform.cpp and coord_transform.hpp, re-run ./tools/record_verification.sh so the table reflects the 11-test build.)Git & Release HygieneBashcd ~/mmr-rtos-dicom-bridge

## Verified Test Results

Recorded on `ASROCK-H81M` (`c++ (Ubuntu 13.3.0-6ubuntu2~24.04.2) 13.3.0`, `libgtest-dev 1.14.0`, commit `8d038e3`, `2026-12-30T14:31:41Z`, JUnit XML at `tests/build/junit.xml`).

| Test / Check | Status | Duration / Notes |
| :--- | :--- | :--- |
| `CompensatorTest.LeadLagStepMatchesDifferenceEquation` | PASS | `0.00s` |
| `StaticRingTest.PushPopAndFullReject` | PASS | `0.00s` |
| `FrameCodecTest.RoundTripTargetCmd` | PASS | `0.00s` |
| `FrameCodecTest.RejectsCorruptedCrc` | PASS | `0.00s` |
| `FrameCodecTest.ClampsOutOfBoundsTarget` | PASS | `0.00s` |
| `FrameCodecTest.CobsFramedTargetCmdAndEStop` | PASS | `0.00s` |
| `CobsCodecTest.RoundTripWithZerosAndMaxRun` | PASS | `0.00s` |
| `CobsCodecTest.RejectsEmbeddedZeroAndTruncation` | PASS | `0.00s` |
| PTY Loopback (`pty_loopback_demo`, raw mode) | PASS | `/dev/pts/1`, `seq=1`, `yaw=12.5`, `depth=24` |
| **CTest Summary** | **100% PASS (8/8)** | Total real time: `0.04s` |

> Note: After adding `CoordTransformTest.*` (`REQ-04`), re-run `./tools/record_verification.sh` to append the updated 11-test run to `docs/iso62304/verification_log.md`.

## License

MIT License — see [LICENSE](LICENSE).

