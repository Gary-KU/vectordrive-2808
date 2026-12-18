#include "board.h"
#include "board_can.h"
#include "can_config.h"
#include "can_protocol.h"
#include "node_id_store.h"
#include "gd_can.h"
#include "gd_flash.h"
#define STORE_ADDRESS GD_NODE_BASE
_Static_assert(NODE_ID_STORE_PAGE_BYTES==GD_PAGE && NODE_ID_STORE_RECORD_BYTES%8u==0,"flash granularity");
#define REPLY_TIMEOUT_CYCLES (BOARD_CORE_HZ / 200u)

static NodeIdStoreState stored;
static uint8_t active_id = CAN_NODE_ID;
static bool loaded;

static uint32_t address(unsigned page, unsigned halfword)
{
    return STORE_ADDRESS + page * NODE_ID_STORE_PAGE_BYTES + halfword * 2u;
}

static uint16_t storage_read(void *context, unsigned page, unsigned halfword)
{
    (void)context;
    return *(const volatile uint16_t *)address(page, halfword);
}

static bool storage_erase(void *ctx,unsigned page)
{
    (void)ctx;
    return page<2 && GdFlash_Erase(address(page,0));
}
static bool storage_program(void *ctx,unsigned page,unsigned halfword,uint16_t value)
{
    (void)ctx;
    return page<2 && halfword<GD_PAGE/2 && GdFlash_Push(address(page,halfword),value);
}
static const NodeIdStoreIo io = {0, storage_read, storage_erase, storage_program};

void BoardCan_LoadNodeId(void)
{
    if (loaded) return;
    NodeIdStore_Load(&io, CAN_NODE_ID, &stored);
    active_id = stored.node_id;
    loaded = true;
}

uint8_t BoardCan_GetNodeId(void) { return active_id; }

BoardCanNodeInfo BoardCan_GetNodeInfo(void)
{
    BoardCanNodeInfo info = {active_id, stored.valid ? stored.node_id : active_id, 0u};
    if (stored.valid) info.flags |= BOARD_NODE_STORED;
    if (stored.storage_error) info.flags |= BOARD_NODE_STORAGE_ERROR;
    return info;
}

void BoardCan_CommitNodeIdAndReset(uint8_t new_id, BoardCanFrame ack, BoardCanFrame info)
{
    bool saved;
    BoardCanNodeInfo node;
    uint32_t start;
    Board_PrepareConfigurationReset();
    /* Abort unrelated telemetry before using the completion count to confirm
     * each configuration reply. No ISR/foreground producer remains active. */
    CAN0->TSTAT = BIT(7)|BIT(15)|BIT(23);
    start = Board_CycleCount();
    while ((CAN0->TSTAT & (CAN_TSTAT_TME0 | CAN_TSTAT_TME1 | CAN_TSTAT_TME2)) !=
            (CAN_TSTAT_TME0 | CAN_TSTAT_TME1 | CAN_TSTAT_TME2)) {
        (void)BoardCan_GetStatus();
        if ((uint32_t)(Board_CycleCount() - start) > BOARD_CORE_HZ / 500u) break;
    }
    (void)BoardCan_GetStatus();
    saved = GdFlash_Open() && NodeIdStore_Save(&io, new_id, &stored);
    GdFlash_Close();
    if (!saved) stored.storage_error = true;
    node = BoardCan_GetNodeInfo();
    ack.data[3] = saved ? 0u : CAN_RESULT_STORAGE;
    info.data[3] = ack.data[3];
    info.data[4] = active_id;
    info.data[5] = node.stored_id;
    info.data[6] = 1u;
    info.data[7] = node.flags | BOARD_NODE_RESET_PENDING;
    (void)BoardCan_SendConfigurationReply(&ack, REPLY_TIMEOUT_CYCLES);
    (void)BoardCan_SendConfigurationReply(&info, REPLY_TIMEOUT_CYCLES);
    /* IRQs remain disabled and sampling is off. Neither a missing old-ID ACK
     * nor a failed write may strand the board in a half-maintenance state. */
    NVIC_SystemReset();
    for (;;) { }
}
