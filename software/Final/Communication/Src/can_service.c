#include "can_service.h"
#include "app.h"
#include "board.h"
#include "board_can.h"
#include "can_config.h"
#include "can_protocol.h"

#include <stdbool.h>
#include <stdint.h>

static bool initialized, init_pending;
static uint32_t last_init_attempt_ms;
/* Retained for SWD diagnostics, including failed startup attempts. */
static volatile uint32_t init_attempts, init_successes;

static bool try_initialize(void)
{
    if (!init_pending) ++init_attempts;
    const BoardCanInitResult result = BoardCan_InitStep();
    init_pending = result == BOARD_CAN_INIT_PENDING;
    if (!init_pending) last_init_attempt_ms = Board_Millis();
    if (result == BOARD_CAN_INIT_READY) ++init_successes;
    return result == BOARD_CAN_INIT_READY;
}

void CanService_Init(void)
{
    initialized = false;
    init_pending = false;
    init_attempts = init_successes = 0u;
    (void)try_initialize();
    CanProtocol_Init();
    initialized = true;
}

void CanService_Poll(void)
{
    BoardCanStatus transport;
    if (!initialized) return;
    transport = BoardCan_GetStatus();
    if (!transport.initialized &&
        (init_pending ||
         ((uint32_t)(Board_Millis() - last_init_attempt_ms) >= CAN_INIT_RETRY_PERIOD_MS &&
          App_CanReinitializeCan()))) {
        if (try_initialize()) {
            /* Discard stale RX/replies and forget the old handshake. Nothing
             * here submits CLEAR, ALIGN or motion, or enables the driver.
             */
            CanProtocol_Init();
        }
    }
    CanProtocol_Poll();
}
