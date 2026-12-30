#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define MMR_TELEM_RING_POW2     9U      /* 512 bytes static TX buffer */
#define MMR_TELEM_RING_SIZE     (1U << MMR_TELEM_RING_POW2)
#define MMR_TELEM_RING_MASK     (MMR_TELEM_RING_SIZE - 1U)

#define MMR_PROTO_VER           0x01U
#define MMR_MSG_TELEMETRY       0x02U
#define MMR_RAW_TELEM_LEN       (5U + 16U + 4U) /* hdr(5) + payload(16) + crc32(4) = 25 */
#define MMR_COBS_MAX_LEN        (MMR_RAW_TELEM_LEN + 2U)

typedef struct __attribute__((packed)) {
    float    actual_yaw_deg;
    float    actual_depth_mm;
    uint32_t fault_mask;
    uint32_t tick_ms;
} mmr_telemetry_payload_t;

/* Cache-line isolated static TX byte ring (zero heap, & mask, no % operator) */
typedef struct {
    uint8_t           pad_top[64];
    volatile uint32_t head;
    uint8_t           pad_mid[60];
    volatile uint32_t tail;
    uint8_t           pad_bot[60];
    uint8_t           buf[MMR_TELEM_RING_SIZE];
} __attribute__((aligned(64))) mmr_tx_ring_t;

static inline uint32_t mmr_crc32_ieee(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

/* COBS encode without 0x00 bytes; returns length (excluding trailing 0x00) */
static inline size_t mmr_cobs_encode(const uint8_t *src, size_t len, uint8_t *dst) {
    size_t read_idx = 0U;
    size_t write_idx = 1U;
    size_t code_idx = 0U;
    uint8_t code = 1U;

    while (read_idx < len) {
        const uint8_t b = src[read_idx++];
        if (b == 0U) {
            dst[code_idx] = code;
            code_idx = write_idx++;
            code = 1U;
        } else {
            dst[write_idx++] = b;
            ++code;
            if (code == 0xFFU) {
                dst[code_idx] = code;
                code_idx = write_idx++;
                code = 1U;
            }
        }
    }
    dst[code_idx] = code;
    return write_idx;
}

static inline uint32_t mmr_tx_ring_free(const mmr_tx_ring_t *r) {
    const uint32_t h = r->head;
    const uint32_t t = r->tail;
    return (t - h - 1U) & MMR_TELEM_RING_MASK;
}

/* Enqueue one COBS+0x00 Telemetry frame; drops atomically if TX ring lacks space */
static inline int mmr_telem_enqueue(mmr_tx_ring_t *tx,
                                    uint16_t seq,
                                    const mmr_telemetry_payload_t *payload,
                                    uint32_t *drop_counter) {
    uint8_t raw[MMR_RAW_TELEM_LEN];
    const uint8_t plen = (uint8_t)sizeof(*payload);

    raw[0] = MMR_PROTO_VER;
    raw[1] = MMR_MSG_TELEMETRY;
    raw[2] = (uint8_t)(seq & 0xFFU);
    raw[3] = (uint8_t)((seq >> 8U) & 0xFFU);
    raw[4] = plen;
    memcpy(&raw[5], payload, plen);

    const uint32_t crc = mmr_crc32_ieee(raw, 5U + plen);
    const size_t off = 5U + plen;
    raw[off + 0U] = (uint8_t)(crc & 0xFFU);
    raw[off + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    raw[off + 2U] = (uint8_t)((crc >> 16U) & 0xFFU);
    raw[off + 3U] = (uint8_t)((crc >> 24U) & 0xFFU);

    uint8_t wire[MMR_COBS_MAX_LEN + 1U];
    const size_t cobs_len = mmr_cobs_encode(raw, sizeof(raw), wire);
    wire[cobs_len] = 0x00U;
    const size_t total = cobs_len + 1U;

    if (mmr_tx_ring_free(tx) < total) {
        if (drop_counter) { ++(*drop_counter); }
        return 0;
    }

    uint32_t h = tx->head;
    for (size_t i = 0U; i < total; ++i) {
        tx->buf[h] = wire[i];
        h = (h + 1U) & MMR_TELEM_RING_MASK;
    }
    tx->head = h;
    return 1;
}

/* Call from USART2_IRQHandler when TXE is set; returns 0 when ring is empty */
static inline int mmr_tx_ring_pop_byte(mmr_tx_ring_t *tx, uint8_t *out_byte) {
    const uint32_t t = tx->tail;
    if (t == tx->head) {
        return 0;
    }
    *out_byte = tx->buf[t];
    tx->tail = (t + 1U) & MMR_TELEM_RING_MASK;
    return 1;
}
