#ifndef GIMBAL_CAN_CONFIG_H
#define GIMBAL_CAN_CONFIG_H

/* GD32C103 CAN0, PA11/PA12, APB1=60 MHz. */
#ifndef CAN_FD_ENABLE
#define CAN_FD_ENABLE 1
#endif
#ifndef CAN_FD_BRS
#define CAN_FD_BRS CAN_FD_ENABLE
#endif
#if CAN_FD_BRS && !CAN_FD_ENABLE
#error Classic frames cannot use BRS
#endif
#define CAN_NODE_ID                     1u
/* Factory defaults below are retained for tooling/tests. Production routing
 * uses BoardCan_GetNodeId(), loaded from the reserved node-ID journal. */
#define CAN_BITRATE                     1000000u
#define CAN_COMMAND_ID                  (0x200u + CAN_NODE_ID)
#define CAN_ESTOP_ID                    0x080u
#define CAN_STATUS_ID                   (0x180u + CAN_NODE_ID)
#define CAN_DIAGNOSTIC_ID               (0x280u + CAN_NODE_ID)
#define CAN_ACK_ID                      (0x380u + CAN_NODE_ID)
#define CAN_PARAMETER_ID                (0x480u + CAN_NODE_ID)
#define CAN_TRACE_ID                    (0x580u + CAN_NODE_ID)
#define CAN_FAST_ID                     (0x700u + CAN_NODE_ID)
#define CAN_PROTOCOL_VERSION            0xA1u
#define CAN_FEEDBACK_PERIOD_MS          (CAN_FD_ENABLE ? 50u : 10u)
#ifndef CAN_COMPACT_FEEDBACK
#define CAN_COMPACT_FEEDBACK           1
#endif
/* The deployed H7 expects exactly 7 bytes. Enable DLC8 only after host migration. */
#ifndef CAN_COMPACT_STATUS_BYTE
#define CAN_COMPACT_STATUS_BYTE        CAN_FD_ENABLE
#endif
#ifndef CAN_FAST_FEEDBACK_PERIOD_US
#define CAN_FAST_FEEDBACK_PERIOD_US (CAN_FD_ENABLE ? 1000u : 2000u)
#endif
#if CAN_FAST_FEEDBACK_PERIOD_US != 2000u && (!CAN_FD_ENABLE || CAN_FAST_FEEDBACK_PERIOD_US != 1000u)
#error Only 1/2 ms FD or 2 ms Classic
#endif
#define CAN_COMMAND_MAX_AGE_MS          50u
#define CAN_MOTION_TIMEOUT_MS           100u
#define CAN_MAX_RX_PER_POLL             8u
#define CAN_INIT_RETRY_PERIOD_MS        500u

#if CAN_NODE_ID < 1 || CAN_NODE_ID > 63
#error CAN node ID must be between 1 and 63
#endif
#if CAN_BITRATE != 1000000u && CAN_BITRATE != 500000u && CAN_BITRATE != 250000u && CAN_BITRATE != 125000u
#error Supported CAN bitrates are 125k, 250k, 500k and 1M
#endif
#if CAN_COMMAND_MAX_AGE_MS >= CAN_MOTION_TIMEOUT_MS
#error CAN freshness limit must be shorter than the motion watchdog
#endif
#if CAN_INIT_RETRY_PERIOD_MS < 1u
#error CAN initialization retry interval must be positive
#endif
#if CAN_FAST_FEEDBACK_PERIOD_US < 1000u || CAN_FAST_FEEDBACK_PERIOD_US > 20000u || CAN_FAST_FEEDBACK_PERIOD_US % 1000u != 0u
#error FAST period must be whole milliseconds in 1..20 ms for mailbox expiry
#endif
#endif
