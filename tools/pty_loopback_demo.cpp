#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <iostream>
#include "cobs_codec.hpp"
#include "frame_codec.hpp"

static void set_raw_mode(int fd) {
    struct termios tio{};
    tcgetattr(fd, &tio);
    cfmakeraw(&tio);
    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 1;
    tcsetattr(fd, TCSANOW, &tio);
}

int main() {
    int master_fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_fd < 0 || grantpt(master_fd) != 0 || unlockpt(master_fd) != 0) {
        std::perror("pty setup failed");
        return 1;
    }

    char slave_name[128]{};
    if (ptsname_r(master_fd, slave_name, sizeof(slave_name)) != 0) {
        std::perror("ptsname_r failed");
        return 1;
    }
    int slave_fd = open(slave_name, O_RDWR | O_NOCTTY);
    if (slave_fd < 0) {
        std::perror("open slave pty failed");
        return 1;
    }

    set_raw_mode(master_fd);
    set_raw_mode(slave_fd);

    // Host -> PTY master: COBS-framed TargetCmd
    mmr::TargetCmd cmd{12.5f, 24.0f, 0x03U};
    mmr::Frame tx{};
    tx.type = mmr::MsgType::TargetCmd;
    tx.seq = 1U;
    tx.payload_len = sizeof(cmd);
    std::memcpy(tx.payload, &cmd, sizeof(cmd));

    std::uint8_t raw[64]{};
    const std::size_t raw_len = mmr::encode_frame(tx, raw, sizeof(raw));

    std::uint8_t wire[128]{};
    const std::size_t cobs_len = mmr::cobs_encode(raw, raw_len, wire, sizeof(wire));
    wire[cobs_len] = 0x00U;

    if (write(master_fd, wire, cobs_len + 1U) < 0) {
        std::perror("write master failed");
        return 1;
    }

    // Simulated STM32 slave reads until 0x00 delimiter
    std::uint8_t rx_wire[128]{};
    std::size_t rx_len = 0U;
    while (rx_len < sizeof(rx_wire)) {
        std::uint8_t byte = 0U;
        const ssize_t n = read(slave_fd, &byte, 1);
        if (n <= 0) break;
        if (byte == 0x00U) break;
        rx_wire[rx_len++] = byte;
    }

    std::uint8_t rx_raw[64]{};
    const std::size_t dec_len = mmr::cobs_decode(rx_wire, rx_len, rx_raw, sizeof(rx_raw));
    mmr::Frame rx{};
    if (!mmr::decode_frame(rx_raw, dec_len, rx)) {
        std::cerr << "Loopback frame decode failed\n";
        return 1;
    }

    mmr::TargetCmd rx_cmd{};
    std::memcpy(&rx_cmd, rx.payload, sizeof(rx_cmd));
    mmr::clamp_target_cmd(rx_cmd);

    std::cout << "PTY OK (" << slave_name << ") seq=" << rx.seq
              << " yaw=" << rx_cmd.target_yaw_deg
              << " depth=" << rx_cmd.target_depth_mm << "\n";

    close(slave_fd);
    close(master_fd);
    return 0;
}
