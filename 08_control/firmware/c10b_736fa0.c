// ROS-only safety integration for the one C10B readback checked by the builder.
// Original motor/PWM, current feedback, key and undervoltage code stay in ROM.
#include "serial_guard.h"

#define U8(addr)  (*(volatile uint8_t *)(addr))
#define U32(addr) (*(volatile uint32_t *)(addr))
#define F32(addr) (*(volatile float *)(addr))

// Thumb functions from this build, soft-float procedure call convention.
static void (*const init_usart)(void) = (void (*)(void))0x080028b5;
static uint8_t (*const turn_off)(void) = (uint8_t (*)(void))0x080043f9;
static float (*const decode)(uint8_t,uint8_t) = (float (*)(uint8_t,uint8_t))0x0800406b;
static float (*const steering)(float,float) = (float (*)(float,float))0x0800409f;
static void (*const targets)(float,float) = (void (*)(float,float))0x08004469;

// The original runtime does not initialize this section. It lies above
// the initial stack (0x20003b60). Clear it BEFORE enabling the receiver.
static struct {
    serial_guard gate;
    uint8_t buf[11], used, partial_ticks;
    uint8_t v_hi, v_lo, w_hi, w_lo;
} state __attribute__((section(".guard_state")));

static inline uint32_t enter(void) {
    uint32_t mask;
    __asm volatile("mrs %0, primask\n cpsid i" : "=r"(mask) :: "memory");
    return mask;
}
static inline void leave(uint32_t mask) {
    __asm volatile("msr primask, %0" :: "r"(mask) : "memory");
}
static void reset(void) {
    volatile uint8_t *p = (volatile uint8_t *)&state;
    for (size_t i=0; i<sizeof state; ++i) p[i]=0;
}
void guard_init(void) {
    reset();
    init_usart();
}

// One receiver, no floating-point work or busy-waiting in the critical
// section. TIM5 sees either the old pair or both components of the new one.
void guard_usart1(void) {
    uint32_t mask=enter();
    const uint32_t sr=U32(0x40013800);
    if (sr & 0x2fu) {
        const uint8_t b=(uint8_t)U32(0x40013804); // SR then DR clears RXNE/errors
        if ((sr & 15u) || state.used >= sizeof state.buf) {
            reset();
        } else if (state.used || b==0x7b) {
            if (!state.used) state.partial_ticks=0;
            state.buf[state.used++]=b;
            if (state.used==sizeof state.buf) {
                state.used=0;
                if (serial_guard_receive(&state.gate,state.buf,sizeof state.buf)) {
                    state.v_hi=state.buf[3];
                    state.v_lo=state.buf[4];
                    state.w_hi=state.buf[7];
                    state.w_lo=state.buf[8];
                    U8(0x20000031)=1; // ROS status on the display
                }
            }
        }
    }
    leave(mask);
}

static uint32_t inhibit(void) {
    F32(0x200000b0)=0;
    F32(0x200000b4)=0;
    F32(0x2000082c)=0;
    F32(0x2000083c)=0;
    for (unsigned i=0;i<6;++i) U32(0x20000214+4*i)=0;   // both incremental PIs
    for (unsigned i=0;i<20;++i) U32(0x20000844+4*i)=0;  // two 10-tap filters
    return 1; // original TIM5 off branch sets both PWM targets to 0 and centers servo
}

uint32_t guard_control(void) {
    const bool hardware_stop=turn_off()!=0;
    const uint32_t mask=enter();
    const bool off=U32(0x42220134)!=0;
    const bool incompatible=U8(0x20000032)!=1 || U8(0x200000c8)!=0 ||
                            U8(0x20000030) || U8(0x2000002f); // Ackermann/Normal, no APP or PS2
    if (off || hardware_stop || incompatible ||
        (state.used && ++state.partial_ticks>=3)) state.used=0;
    const bool run=serial_guard_tick(&state.gate,off,hardware_stop || incompatible);
    uint8_t vh=state.v_hi, vl=state.v_lo, wh=state.w_hi, wl=state.w_lo;
    leave(mask);
    if (!run || !(vh|vl)) return inhibit();

    // Never consume Move_X/Z written by another mode. Recompute both from the
    // same accepted frame. Retain the board's signed-speed and Ackermann math.
    const float v=decode(vh,vl), a=steering(v,decode(wh,wl));
    F32(0x200000b0)=v;
    F32(0x200000b4)=a;
    targets(v,a);
    return 0;
}

// Fixed-width branches. All interrupt vectors and the ROM's power-on entry
// stay unchanged. The link fails if any call site changes size.
__asm__(
    ".syntax unified\n.thumb\n"
    ".section .init_site,\"ax\",%progbits\n bl guard_init\n"
    ".section .rx_site,\"ax\",%progbits\n b.w guard_usart1\n"
    ".section .tick_site,\"ax\",%progbits\n bl guard_control\n nop\n nop\n"
    ".text\n");
