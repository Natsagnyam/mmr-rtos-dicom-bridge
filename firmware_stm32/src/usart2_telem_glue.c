#include <stdint.h>
#include "mmr_uart_telem.h"

/* Static TX ring & diagnostics (zero heap) */
static mmr_tx_ring_t g_tx_ring;
static uint16_t      g_telem_seq = 0U;
static uint32_t      g_telem_drops = 0U;

/* Weak register/ISR hooks so this file compiles on host or STM32F302R8 */
#if defined(STM32F302x8) || defined(STM32F303x8)
#include "stm32f3xx.h"

void mmr_telem_task_step(float actual_yaw_deg,
                         float actual_depth_mm,
                         uint32_t fault_mask,
                         uint32_t tick_ms) {
    mmr_telemetry_payload_t p = {
        .actual_yaw_deg  = actual_yaw_deg,
        .actual_depth_mm = actual_depth_mm,
        .fault_mask      = fault_mask,
        .tick_ms         = tick_ms,
    };
    if (mmr_telem_enqueue(&g_tx_ring, g_telem_seq++, &p, &g_telem_drops)) {
        USART2->CR1 |= USART_CR1_TXEIE;
    }
}

void mmr_usart2_txe_irq_step(void) {
    if ((USART2->ISR & USART_ISR_TXE) != 0U && (USART2->CR1 & USART_CR1_TXEIE) != 0U) {
        uint8_t b = 0U;
        if (mmr_tx_ring_pop_byte(&g_tx_ring, &b)) {
            USART2->TDR = b;
        } else {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}
#else
int mmr_telem_host_enqueue_sample(float actual_yaw_deg,
                                  float actual_depth_mm,
                                  uint32_t fault_mask,
                                  uint32_t tick_ms) {
    mmr_telemetry_payload_t p = {
        .actual_yaw_deg  = actual_yaw_deg,
        .actual_depth_mm = actual_depth_mm,
        .fault_mask      = fault_mask,
        .tick_ms         = tick_ms,
    };
    return mmr_telem_enqueue(&g_tx_ring, g_telem_seq++, &p, &g_telem_drops);
}

int mmr_telem_host_pop_byte(uint8_t *out_byte) {
    return mmr_tx_ring_pop_byte(&g_tx_ring, out_byte);
}

uint32_t mmr_telem_host_drops(void) {
    return g_telem_drops;
}
#endif
