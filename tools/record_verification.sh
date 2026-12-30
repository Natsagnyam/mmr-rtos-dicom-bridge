#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

cmake -S tests -B tests/build
cmake --build tests/build -j
ctest --test-dir tests/build --output-on-failure --output-junit tests/build/junit.xml

g++ -std=c++20 -O2 -Wall -Wextra -Werror \
    -Ifirmware_bridge tools/pty_loopback_demo.cpp -o tests/build/pty_loopback_demo
./tests/build/pty_loopback_demo

SHA="$(git rev-parse --short HEAD 2>/dev/null || echo 'uncommitted')"
TS="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
CXX_VER="$(c++ --version | head -n1)"

cat << LOG > docs/iso62304/verification_log.md
# ISO 62304 Verification Record

- Timestamp (UTC): ${TS}
- Git Commit: ${SHA}
- Compiler: ${CXX_VER}
- JUnit Report: tests/build/junit.xml
- PTY Loopback: PASSED (TargetCmd COBS + CRC32 + clamp)
LOG
cat docs/iso62304/verification_log.md
