#include "board_calibration.h"
#include "board.h"
#include "calibration_store.h"
#include "can_protocol.h"
#include "gd_can.h"
#include "gd_flash.h"
#define STORE_ADDRESS GD_CAL_BASE
_Static_assert(CALIBRATION_STORE_PAGE_BYTES==GD_PAGE && CALIBRATION_STORE_RECORD_BYTES%8u==0,"flash granularity");
#define REPLY_TIMEOUT_CYCLES (BOARD_CORE_HZ / 200u)

static CalibrationStoreState stored;
static bool loaded;

static uint32_t address(unsigned page, unsigned halfword)
{
    return STORE_ADDRESS + page * CALIBRATION_STORE_PAGE_BYTES + halfword * 2u;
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
static const CalibrationStoreIo io = {0, storage_read, storage_erase, storage_program};

void BoardCalibration_Load(void)
{
    if (loaded) return;
    CalibrationStore_Load(&io, &stored);
    loaded = true;
}

BoardCalibrationInfo BoardCalibration_GetInfo(void)
{
    BoardCalibrationInfo info;
    BoardCalibration_Load();
    info.valid = stored.valid;
    info.storage_error = stored.storage_error;
    info.motor_model = stored.motor_model;
    info.pole_pairs = stored.pole_pairs;
    info.sensor_direction = stored.sensor_direction;
    info.electrical_zero_rad = stored.electrical_zero_rad;
    return info;
}

static uint16_t zero_milliradians(float radians)
{
    uint32_t value = (uint32_t)(radians * 1000.0f + 0.5f);
    return (uint16_t)(value > 6283u ? 6283u : value);
}

void BoardCalibration_CommitAndReset(bool clear, uint16_t motor_model,
    uint8_t pole_pairs, int8_t sensor_direction, float electrical_zero_rad,
    BoardCanFrame ack, BoardCanFrame info)
{
    bool saved;
    uint32_t start;
    Board_PrepareConfigurationReset();
    CAN0->TSTAT = BIT(7)|BIT(15)|BIT(23);
    start = Board_CycleCount();
    while ((CAN0->TSTAT & (CAN_TSTAT_TME0 | CAN_TSTAT_TME1 | CAN_TSTAT_TME2)) !=
            (CAN_TSTAT_TME0 | CAN_TSTAT_TME1 | CAN_TSTAT_TME2)) {
        (void)BoardCan_GetStatus();
        if ((uint32_t)(Board_CycleCount() - start) > BOARD_CORE_HZ / 500u) break;
    }
    (void)BoardCan_GetStatus();
    saved = GdFlash_Open() &&
        (clear ? CalibrationStore_Clear(&io, &stored) :
         CalibrationStore_Save(&io, motor_model, pole_pairs, sensor_direction,
                               electrical_zero_rad, &stored));
    GdFlash_Close();
    if (!saved) stored.storage_error = true;
    ack.data[3] = saved ? 0u : CAN_RESULT_STORAGE;
    info.data[3] = ack.data[3];
    info.data[4] = (stored.valid ? BOARD_CALIBRATION_STORED : 0u) |
        (stored.storage_error ? BOARD_CALIBRATION_STORAGE_ERROR : 0u) |
        BOARD_CALIBRATION_RESET_PENDING;
    info.data[5] = stored.valid ? (uint8_t)stored.sensor_direction : 0u;
    {
        const uint16_t zero = stored.valid ? zero_milliradians(stored.electrical_zero_rad) : 0u;
        info.data[6] = (uint8_t)zero; info.data[7] = (uint8_t)(zero >> 8);
    }
    (void)BoardCan_SendConfigurationReply(&ack, REPLY_TIMEOUT_CYCLES);
    (void)BoardCan_SendConfigurationReply(&info, REPLY_TIMEOUT_CYCLES);
    NVIC_SystemReset();
    for (;;) { }
}
