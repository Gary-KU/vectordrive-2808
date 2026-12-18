#include "motor_config.h"
#include "gd_can.h"
#include "gd_flash.h"
#include "calibration_store.h"
#include "node_id_store.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    assert(BOARD_PWM_PERIOD==3000 && BOARD_ADC_HZ==20000 && BOARD_ADCCLK_HZ==30000000u);
    assert(BOARD_SETTLE_TICKS==336 && BOARD_CONVERSION_TICKS==104);
    assert(BOARD_SAMPLE_CV-BOARD_PWM_MAX_CV-BOARD_CONVERSION_TICKS-BOARD_TRIGGER_BUDGET==192);
    assert(BOARD_APB1_HZ==60000000 && GD_BT==0x013e0002 && GD_DBT==0x03390001);
    assert(GD_TDCO==0x1600 && GD_FDCTL==0x11);
    assert(CALIBRATION_STORE_PAGE_BYTES==2048 && NODE_ID_STORE_PAGE_BYTES==2048);
    puts("PASS: clocks, ADC window, CAN0 bit timing and journal layout");
}
