/* Link/ABI check using the G474RE vector table and linker script.
 * No UART, GPIO, power or actuator drivers, including in the ARM ELF. */
#include "controller.h"
#include "actuator_core/wire_bytes.h"

static wb_controller board;
static uint8_t request[ACTUATOR_PROTOCOL_MAX_ENCODED_SIZE], response[sizeof request];
static uint8_t packets[WB_MOTOR_BYTES];
static actuator_frame_t frame;
volatile int wb_selftest_result = -1;

static int roundtrip(uint8_t kind, unsigned size) {
    size_t len;
    frame.message_type=kind;
    frame.payload_length=(uint16_t)size;
    frame.sequence++;
    if (actuator_frame_encode(&frame,request,sizeof request,&len)!=ACTUATOR_PROTOCOL_OK) return 0;
    len=wb_exchange(&board,request,len,response);
    actuator_frame_t ack;
    return len>1 && actuator_frame_decode(response,len-1,&ack)==ACTUATOR_PROTOCOL_OK &&
        ack.sequence==frame.sequence && ack.payload[0]==WB_OK;
}
static int run(void) {
    uint8_t inventory[18*5];
    for (unsigned i=0;i<18;++i) {
        inventory[5*i]=g474_axes[i].bus;
        inventory[5*i+1]=g474_axes[i].motor_id;
        inventory[5*i+2]=g474_axes[i].mode;
        actuator_write_u16_le(&inventory[5*i+3],G474_MODEL_RAW);
    }
    int32_t q[18]={0};
    wb_init(&board,1,inventory,18);
    wb_feedback(&board,q,WB_ALL);
    if (!roundtrip(ACTUATOR_MSG_HELLO_REQUEST,0)) return 1;
    frame.payload[0]=1; frame.payload[4]=2; frame.payload[8]=3;
    actuator_write_u32_le(frame.payload+12,G474_PROFILE_CRC32);
    if (!roundtrip(ACTUATOR_MSG_ARM_REQUEST,16)) return 2;
    frame.payload[16]=90; frame.payload[20]=1; frame.payload[32]=20;
    actuator_write_u32_le(frame.payload+36+4*3,20000);
    if (!roundtrip(ACTUATOR_MSG_SETPOINT_BATCH,108)) return 3;
    for (int i=0;i<4;i++) wb_tick(&board);
    if (board.output[3]!=20000 || wb_packets(&board,packets)!=WB_MOTOR_BYTES) return 4;
    if (!roundtrip(ACTUATOR_MSG_SAFE_STOP,0) || board.state!=WB_STOPPED) return 5;
    wb_init(&board,1,inventory,18);
    if (!wb_bus_enable(&board)) return 6;
    wb_tick(&board);
    if (wb_bus_plan(&board,request)!=52 || request[8]!=0xff || request[13]!=56 ||
        request[14]!=15 || wb_bus_complete(&board,request,0)) return 7;
    return 0;
}
int main(void) {
    wb_selftest_result=run();
#ifdef STM32G474xx
    for (;;) { __asm volatile ("nop"); }
#else
    return wb_selftest_result;
#endif
}
