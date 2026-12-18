/* Exercise production RX ISR and App. W1C flags and bus timing not simulated. */
#define main original_app_main
#include "test_app.c"
#undef main
#include "gd_can.h"
#include "gd_wire.h"
#include "board_can.h"
#include "current_slot.h"
static GdCan regs;
static GdRcu clocks;
static GdGpio pins;
static uint32_t stream[16],sent[2];
static unsigned cursor,writes;
static uint8_t node=MOTOR_MODEL==2808 ? 7 : 6;
uint32_t SystemCoreClock=BOARD_CORE_HZ;
void BoardCan_LoadNodeId(void) {}
uint8_t BoardCan_GetNodeId(void) { return node; }
BoardCanNodeInfo BoardCan_GetNodeInfo(void) { return (BoardCanNodeInfo){node,node,0}; }
#undef CAN0
#undef RCU
#undef GPIOA
#undef MMIO
#undef __DMB
#undef __DSB
#undef __ISB
#define CAN0 (&regs)
#define RCU (&clocks)
#define GPIOA (&pins)
#define MMIO(a) 0u
#define __DMB() ((void)0)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#define __get_BASEPRI() 0
#define __set_BASEPRI(x) ((void)(x))
#define __set_BASEPRI_MAX(x) ((void)(x))
#define NVIC_SetPriority(i,p) ((void)0)
#define NVIC_DisableIRQ(i) ((void)0)
#define NVIC_EnableIRQ(i) ((void)0)
#define NVIC_ClearPendingIRQ(i) ((void)0)
#define GD_READ_FD(box) stream[cursor++]
#define GD_WRITE_FD(box,word) (sent[writes++]=(word))
#include "../../software/Final/BSP/Src/board_can.c"

static void inject(GdCommand cmd,unsigned prop,unsigned corrupt)
{
    uint8_t d[20]={0};
    cursor=0;
    CHECK(GdCommand_Pack(d,&cmd));
    if (!CAN_FD_ENABLE) GdCommand_Group(d,&cmd,node);
    if(corrupt) d[corrupt]^=1;
    memcpy(stream,d,20);
    regs.RX[0].ID=(CAN_FD_ENABLE ? 0x92u:0x91u)<<21;
    regs.RX[0].PROP=CAN_FD_ENABLE?prop:8;
    regs.RX[0].DATA0=stream[0];
    regs.RX[0].DATA1=stream[1];
    regs.RFIFO0=1;
    CAN0_RX0_IRQHandler();
    CHECK(regs.RFIFO0==CAN_RFD && cursor==(CAN_FD_ENABLE?5u:0u));
}
static void wire_matrix(void)
{
    uint8_t buf[20],g[8];
    GdCommand cmd={32767,0x77,{-2300,215,2500,-10,2300,-2500}},out;
    CHECK(GdCommand_Pack(buf,&cmd));
    CHECK(buf[4]==255 && buf[5]==127 && buf[6]==0x77 && buf[8]==4 && buf[9]==247);
    CHECK(!GdCommand_Unpack(&out,buf,19));
    CHECK(!GdCommand_Unpack(&out,buf,64));
    for(unsigned i=0;i<20;++i) if(i<4 || i==7) {
        buf[i]^=1;
        CHECK(!GdCommand_Unpack(&out,buf,20));
        buf[i]^=1;
    }
    buf[5]|=128; CHECK(!GdCommand_Unpack(&out,buf,20)); buf[5]&=127;
    buf[6]|=8; CHECK(!GdCommand_Unpack(&out,buf,20)); buf[6]&=0x77;
    buf[8]=3; CHECK(!GdCommand_Unpack(&out,buf,20)); buf[8]=4;
    CHECK(GdCommand_Unpack(&out,buf,20));
    for(unsigned i=0;i<6;++i) {
        unsigned n=i+1+(i>=3);
        CHECK(out.ma[i]==cmd.ma[i]);
        CHECK(GdCommand_Group(g,&out,n)==0x90+i/3);
        CHECK((int16_t)GroupCurrent_Get(g+2*(i%3))==cmd.ma[i]);
        out.mask^=1u<<(n-1);
        GdCommand_Group(g,&out,n);
        CHECK(GroupCurrent_Get(g+2*(i%3))==GROUP_CURRENT_SKIP);
        out.mask=0x77;
        if(CAN_FD_ENABLE) CHECK(FastFeedbackPhase_OffsetUs(n)==70+90*i);
    }
    FastFeedbackPhase ph={0};
    unsigned off=520*120;
    FastFeedbackPhase_Observe(&ph,0,off);
    FastFeedbackPhase_Sent(&ph,off);
    if(CAN_FD_ENABLE) {
        FastFeedbackPhase_Observe(&ph,120100,off);
        CHECK(ph.next_cycle==(CAN_FAST_FEEDBACK_PERIOD_US==2000 ? 240000:120100)+off);
        CHECK(FastFeedbackPhase_Ready(&ph,120100+FAST_PHASE_HOLD) && !ph.locked);
    }
}
int main(void)
{
    wire_matrix();
    ready(true); align_motor(1);
    clocks.CFG0=4u<<8;
    CHECK(BoardCan_InitStep()==BOARD_CAN_INIT_PENDING);
    regs.STAT=1;
    CHECK(BoardCan_InitStep()==BOARD_CAN_INIT_PENDING);
    regs.STAT=0;
    CHECK(BoardCan_InitStep()==BOARD_CAN_INIT_READY);
    CHECK(regs.BT==0x013e0002 && regs.FDCTL==(CAN_FD_ENABLE ? 17u : 0u));
    CHECK(regs.filter[1].DATA0==((CAN_FD_ENABLE ? 0x92u:0x90u)<<21));
    CHECK(regs.FW==(CAN_FD_ENABLE ? 3u:7u));
    if (CAN_FD_ENABLE) CHECK(regs.DBT==0x03390001 && regs.FDTDC==0x1600);
    regs.RFIFO0=0;
    regs.TSTAT=BIT(26);
    BoardCanFrame fb={.id=0x740u+node,.dlc=CAN_FD_ENABLE?8:7,.data={1,2,3,4,5,6,7,8}};
    CHECK(BoardCan_Send(&fb));
    CHECK(regs.TX[0].ID==((fb.id<<21)|1));
    if(CAN_FD_ENABLE) {
        CHECK(regs.TX[0].PROP==0xa8 && writes==2 && sent[0]==0x04030201 && sent[1]==0x08070605);
    } else {
        CHECK(regs.TX[0].PROP==7 && !writes && regs.TX[0].DATA1==0x070605);
    }
    App_GroupArm(state().can_session_epoch);
    GdCommand cmd={32766,0x77,{100,-150,200,-250,300,-350}};
    if(CAN_FD_ENABLE) {
        inject(cmd,0x8b,0); CHECK(!g_feedback_phase_references);
        inject(cmd,0xab,7); CHECK(!g_feedback_phase_references);
    }
    inject(cmd,0xab,0);
    steady(2);
    CHECK(driver && state().group_echo==0xfe);
    cmd.ma[node-2]=500;
    cmd.seq=32767;
    inject(cmd,0xab,0);
    CHECK(state().group_echo==0xfe);
    App_OnCarrier(2048,2048);
    CHECK(state().group_echo==0xff);
    if(CAN_FD_ENABLE) {
        CHECK(g_feedback_phase_references==2);
        BoardCanFrame health={.id=0x180u+node,.dlc=8};
        regs.TSTAT=BIT(27);
        CHECK(!BoardCan_Send(&health));
        fake_cycles+=610*FAST_PHASE_CYCLES_PER_US;
        CHECK(BoardCan_Send(&health)==(node==7));
        CHECK(!BoardCan_Send(&health));
        inject(cmd,0xab,0);
        CHECK(g_feedback_phase_references==2);
        cmd.seq=0; inject(cmd,0xab,0);
        App_OnCarrier(2048,2048); CHECK(state().group_echo==0x80);
        cmd.seq=32767; inject(cmd,0xab,0);
        App_OnCarrier(2048,2048); CHECK(state().group_echo==0x80);
        cmd.seq=1; cmd.mask=0; inject(cmd,0xab,0);
        App_OnCarrier(2048,2048); CHECK(state().group_echo==0x80);
        /* H7 warm reset + STOP within <100 ms restarts 0x092 at seq=1 after a
         * higher sequence: BoardCan_DiscardRx must clear anchor_valid so the
         * new session is accepted without incrementing rx_dropped. */
        cmd.seq=500; cmd.mask=0x77; inject(cmd,0xab,0);
        const uint32_t drops_before=BoardCan_GetStatus().rx_dropped;
        CHECK(command(APP_CMD_STOP,0.0f,0.0f)==APP_RESULT_OK);
        BoardCan_DiscardRx();
        App_GroupArm(state().can_session_epoch);
        cmd.seq=1; cmd.mask=0x77; inject(cmd,0xab,0);
        CHECK(BoardCan_GetStatus().rx_dropped==drops_before);
        steady(2);
        CHECK(driver && state().group_echo==0x81);
    }
    fake_us+=100000;
    App_OnCarrier(2048,2048); CHECK(!driver);
    cmd.seq=2; cmd.mask=0x77;
    inject(cmd,0xab,0); App_OnCarrier(2048,2048); CHECK(!driver);
    /* Verify CAN0_RX0_IRQHandler latches ESTOP even when RX ring is full
     * and local control is driving the motor. */
    ready(true); align_motor(1);
    CHECK(command(APP_CMD_CURRENT, 0.05f, 0.0f) == APP_RESULT_OK);
    CHECK(driver && state().control_source == APP_SOURCE_LOCAL);
    for (unsigned k = 0u; k < 40u; ++k) {
        regs.RX[0].ID = (0x200u + node) << 21;
        regs.RX[0].PROP = 8u;
        regs.RX[0].DATA0 = 0x000100A1u;
        regs.RX[0].DATA1 = 0u;
        regs.RFIFO0 = 1u;
        CAN0_RX0_IRQHandler();
    }
    CHECK(BoardCan_GetStatus().rx_dropped > 0u && driver);
    regs.RX[0].ID = 0x080u << 21;
    regs.RX[0].PROP = 8u;
    regs.RX[0].DATA0 = 0x00027FA1u;
    regs.RX[0].DATA1 = 0u;
    regs.RFIFO0 = 1u;
    CAN0_RX0_IRQHandler();
    CHECK(!driver);
    steady(2u);
    CHECK(!driver && (state().faults & APP_FAULT_ESTOP) != 0u);
    printf("PASS GD32C103 %u FD=%d, %u us: mailbox, ISR, slot, echo, timeout, estop\n",
           MOTOR_MODEL,CAN_FD_ENABLE,(unsigned)CAN_FAST_FEEDBACK_PERIOD_US);
    return 0;
}
