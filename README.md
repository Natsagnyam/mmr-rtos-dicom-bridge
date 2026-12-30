# mmr-rtos-dicom-bridge

Deterministic C++20 host-to-STM32 RTOS bridge prototype for regulated embedded systems and MRI-guided robotic intervention workflows. It pairs COBS + IEEE CRC-32 framing, discrete lead-lag compensation, DICOM LPS-to-RAS coordinate transforms, static power-of-two ring buffers, GTest/CTest verification, and IEC 62304 traceability records.

> Scope & Safety Notice: Engineering demonstration and verification harness only — not a cleared medical device.

## Verified Test Results

Recorded on `ASROCK-H81M` (`g++ 13.3.0`, `libgtest-dev 1.14.0`, commit `8d038e3`, `2026-12-30T14:31:41Z`, JUnit XML at `tests/build/junit.xml`).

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

## Theory & Maths

- **Lead-lag compensator:**

  $$y[k] = K(b_0 x[k] + b_1 x[k-1]) - a_1 y[k-1]$$

- **Static ring buffer** (`alignas(64)` isolation, power-of-two mask):

  ```cpp
  idx_next = (idx + 1U) & ((1U << n) - 1U);
  ```

- **COBS + CRC-32:** `0x00`-delimited COBS frames with IEEE 802.3 CRC-32 (`0xEDB88320`).

- **DICOM transforms** (`std::isfinite` and workspace bounds checks):

$$
\mathbf{p}_{\text{RAS}} = \mathrm{diag}(-1, -1, 1)\,\mathbf{p}_{\text{LPS}}
$$

$$
\mathbf{p}_{\text{robot}} = \mathbf{R}\mathbf{p}_{\text{src}} + \mathbf{t}
$$

## Build & Test

```bash
sudo apt-get update && sudo apt-get install -y cmake g++ libgtest-dev
cd ~/mmr-dicom-rtos-bridge
./tools/record_verification.sh
```

## License

MIT License — see [LICENSE](LICENSE).

## Verification Snapshot (CTest)

```text
natska@ASROCK-H81M:~/mmr-dicom-rtos-bridge$ cd ~/mmr-dicom-rtos-bridge
find . -maxdepth 3 -name "CTestTestfile.cmake"
./tests/build/CTestTestfile.cmake
natska@ASROCK-H81M:~/mmr-dicom-rtos-bridge$ ctest --test-dir tests/build --output-on-failure
Internal ctest changing into directory: /home/natska/mmr-dicom-rtos-bridge/tests/build
Test project /home/natska/mmr-dicom-rtos-bridge/tests/build
    Start 1: CompensatorTest.LeadLagStepMatchesDifferenceEquation
1/8 Test #1: CompensatorTest.LeadLagStepMatchesDifferenceEquation ...   Passed    0.13 sec
    Start 2: StaticRingTest.PushPopAndFullReject
2/8 Test #2: StaticRingTest.PushPopAndFullReject ....................   Passed    0.00 sec
    Start 3: FrameCodecTest.RoundTripTargetCmd
3/8 Test #3: FrameCodecTest.RoundTripTargetCmd ......................   Passed    0.00 sec
    Start 4: FrameCodecTest.RejectsCorruptedCrc
4/8 Test #4: FrameCodecTest.RejectsCorruptedCrc .....................   Passed    0.00 sec
    Start 5: FrameCodecTest.ClampsOutOfBoundsTarget
5/8 Test #5: FrameCodecTest.ClampsOutOfBoundsTarget .................   Passed    0.00 sec
    Start 6: FrameCodecTest.CobsFramedTargetCmdAndEStop
6/8 Test #6: FrameCodecTest.CobsFramedTargetCmdAndEStop .............   Passed    0.00 sec
    Start 7: CobsCodecTest.RoundTripWithZerosAndMaxRun
7/8 Test #7: CobsCodecTest.RoundTripWithZerosAndMaxRun ..............   Passed    0.00 sec
    Start 8: CobsCodecTest.RejectsEmbeddedZeroAndTruncation
8/8 Test #8: CobsCodecTest.RejectsEmbeddedZeroAndTruncation .........   Passed    0.00 sec

100% tests passed, 0 tests failed out of 8

Total Test time (real) =   0.41 sec
natska@ASROCK-H81M:~/mmr-dicom-rtos-bridge$
