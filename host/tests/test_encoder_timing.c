#define main original_app_main
#define Board_EncoderSampleMicros original_sample_micros
#include "test_app.c"
#undef main
#undef Board_EncoderSampleMicros
static bool inject_timestamp;
static uint32_t observation_us;
uint32_t Board_EncoderSampleMicros(void) {
    return inject_timestamp ? observation_us : original_sample_micros();
}
static void observe(uint64_t t, unsigned tail_us, float angle) {
    observation_us=(uint32_t)t; fake_us=t+tail_us; encoder_angle=angle;
    App_Poll(); App_OnAdcSample(2048,2048);
}
static void prepare(void) {
    inject_timestamp=false; ready(true); align_motor(1);
    CHECK(command(APP_CMD_CURRENT,.1f,0)==APP_RESULT_OK);
    inject_timestamp=true;
}
int main(void) {
    const float rate=MOTOR_MODEL==2808 ? 250.0f : 180.0f;
    const float over=MOTOR_MODEL==2808 ? 310.0f : 210.0f;
    prepare();
    uint64_t t=fake_us+2000; float a=encoder_angle;
    observe(t,700,a); CHECK(!state().faults);
    /* Stable wheel/joint observation, variable I2C tail. Old return timestamps
     * turn 0.5rad/1.3ms into 384.6rad/s and incorrectly reject it. */
    for(unsigned i=0;i<20;i++) {
        t+=2000; a=Foc_WrapAngle(a+.002f*rate);
        observe(t,(i&1)?700:0,a); CHECK(!state().faults); CHECK(state().sensor_valid);
    }
    CHECK(state().velocity_rad_s>.8f*rate && state().velocity_rad_s<rate+1);
    /* Real above-bound sample must still stop physical output. */
    t+=2000; a=Foc_WrapAngle(a+.002f*over); observe(t,200,a);
    CHECK(state().faults&APP_FAULT_ENCODER); CHECK(!driver);
    prepare(); t=fake_us+2000; observe(t,100,encoder_angle);
    /* Freshness is measured from observation, not successful return. */
    observe(t+2000,6000,encoder_angle);
    CHECK(state().faults&APP_FAULT_ENCODER); CHECK(!driver);
    prepare(); t=fake_us+2000; observe(t,0,encoder_angle);
    observe(t,1500,encoder_angle); /* duplicate timestamp */
    CHECK(state().faults&APP_FAULT_ENCODER); CHECK(!driver);
    /* Wrap both angle and 32-bit microsecond epoch. */
    inject_timestamp=false; boot(true); fake_us=0xffff0000ULL;
    CHECK(App_Init()); steady(MOTOR_OFFSET_SAMPLE_COUNT); align_motor(1);
    CHECK(command(APP_CMD_CURRENT,.1f,0)==APP_RESULT_OK);
    inject_timestamp=true; t=fake_us+2000; observe(t,0,encoder_angle);
    a=encoder_angle;
    for(unsigned i=0;i<8;i++) {t+=2000;a=Foc_WrapAngle(a+.002f*rate);observe(t,100,a);CHECK(!state().faults);}
    puts("PASS encoder: observation timestamp with variable transfer tail,profile rate accepted, excessive rate trip, stale and duplicate stop, angle/time wrap");
    inject_timestamp=false; return original_app_main();
}
