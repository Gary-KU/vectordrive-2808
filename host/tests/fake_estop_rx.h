#ifndef TEST_FAKE_ESTOP_RX_H
#define TEST_FAKE_ESTOP_RX_H

#include "app.h"
#include "board_can.h"
#include "can_config.h"
#include "can_protocol.h"

#define FAKE_ESTOP_RX_SIZE 8u
static BoardCanEmergencyStop fake_estop_queue[FAKE_ESTOP_RX_SIZE];
static unsigned fake_estop_head, fake_estop_tail;

static void fake_estop_rx_reset(void)
{
    fake_estop_head = fake_estop_tail = 0u;
}

/* Model classic frames at the BSP receive boundary. The ACK record is
 * independent of the ordinary queue that BoardCan_DiscardRx empties. */
static bool fake_estop_receive(const BoardCanFrame *frame, BoardCanStatus *transport)
{
    if (frame->extended || frame->remote || frame->dlc != 8u ||
        (frame->id != CAN_ESTOP_ID && frame->id != CAN_PROTOCOL_COMMAND_BASE_ID + BoardCan_GetNodeId()) ||
        frame->data[0] != CAN_PROTOCOL_MAGIC || frame->data[1] != CAN_OPCODE_ESTOP ||
        frame->data[3] != 0u || frame->data[4] != 0u || frame->data[5] != 0u ||
        frame->data[6] != 0u || frame->data[7] != 0u) {
        return false;
    }
    App_LatchEmergencyStop();
    const unsigned next = (fake_estop_head + 1u) % FAKE_ESTOP_RX_SIZE;
    if (next == fake_estop_tail) {
        ++transport->rx_dropped;
    } else {
        fake_estop_queue[fake_estop_head] = (BoardCanEmergencyStop){frame->received_ms, frame->data[2]};
        fake_estop_head = next;
    }
    return true;
}

bool BoardCan_PeekEmergencyStop(BoardCanEmergencyStop *estop)
{
    if (fake_estop_head == fake_estop_tail) return false;
    *estop = fake_estop_queue[fake_estop_tail];
    return true;
}

void BoardCan_ReleaseEmergencyStop(void)
{
    if (fake_estop_head != fake_estop_tail) {
        fake_estop_tail = (fake_estop_tail + 1u) % FAKE_ESTOP_RX_SIZE;
    }
}

#endif
