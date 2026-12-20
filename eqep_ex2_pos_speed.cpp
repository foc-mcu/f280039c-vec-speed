//#############################################################################
//
// FILE:   eqep_ex2_pos_speed.c
//
// TITLE:  Position and Speed Measurement Using eQEP
//
//! \addtogroup driver_example_list
//! <h1> Position and Speed Measurement Using eQEP</h1>
//!
//! This example provides position and speed measurement using the
//! capture unit and speed measurement using unit time out of the eQEP module.
//! ePWM1 and a GPIO are configured to generate simulated eQEP signals. The
//! ePWM module will interrupt once every period and call the position/speed
//! calculation function. This example uses the IQMath library to simplify
//! high-precision calculations.
//!
//! In addition to the main example file, the following files must be included
//! in this project:
//! - \b eqep_ex2_calculation.c - contains position/speed calculation function
//! - \b eqep_ex2_calculation.h - includes initialization values for
//!                               position/speed structure
//!
//! The configuration for this example is as follows
//! - Maximum speed is configured to 6000rpm (baseRPM)
//! - Minimum speed is assumed at 10rpm for capture pre-scalar selection
//! - Pole pair is configured to 2 (polePairs)
//! - Encoder resolution is configured to 4000 counts/revolution (mechScaler)
//! - Which means: 4000 / 4 = 1000 line/revolution quadrature encoder
//!   (simulated by ePWM1)
//! - ePWM1 (simulating QEP encoder signals) is configured for a 5kHz frequency
//!   or 300 rpm (= 4 * 5000 cnts/sec * 60 sec/min) / 4000 cnts/rev)
//!
//! \b SPEEDRPM_FR: High Speed Measurement is obtained by counting the QEP
//! input pulses for 10ms (unit timer set to 100Hz).
//!
//! \b SPEEDRPM_FR = (Position Delta / 10ms) * 60 rpm
//!
//! \b SPEEDRPM_PR: Low Speed Measurement is obtained by measuring time period
//! of QEP edges. Time measurement is averaged over 64 edges for better results
//! and the capture unit performs the time measurement using pre-scaled SYSCLK.
//!
//! Note that the pre-scaler for capture unit clock is selected such that the
//! capture timer does not overflow at the required minimum frequency. This
//! example runs indefinitely until the user stops it.
//!
//! For more information about the position/speed calculation see the comments
//! at the beginning of eqep_ex2_calculation.c and the XLS file provided with
//! the project, eqep_ex2_calculation.xls.
//!
//! \b External \b Connections \n
//! For External connections, Control Card settings are used by default. To use
//! launchpad pins for output select them in SysConfig.
//!
//! - On controlCARD, Connect GPIO25/eQEP1A to GPIO0/ePWM1A (simulates eQEP Phase A signal)
//! - On controlCARD, Connect GPIO29/eQEP1B to GPIO1/ePWM1B (simulates eQEP Phase B signal)
//! - On controlCARD, Connect GPIO23/eQEP1I to GPIO2 (simulates eQEP Index Signal)
//!
//! - On LaunchPad, Connect GPIO40/eQEP1A to GPIO10/ePWM6A 
//!   (simulates eQEP Phase A signal)
//! - On LaunchPad, Connect GPIO41/eQEP1B to GPIO11/ePWM6B 
//!   (simulates eQEP Phase B signal)
//! - On LaunchPad, Connect GPIO59/eQEP1I to GPIO8 
//!   (simulates eQEP Index Signal)
//!
//! \b Watch \b Variables \n
//!  - \b posSpeed.speedRPMFR - Speed meas. in rpm using QEP position counter
//!  - \b posSpeed.speedRPMPR - Speed meas. in rpm using capture unit
//!  - \b posSpeed.thetaMech  - Motor mechanical angle (Q15)
//!  - \b posSpeed.thetaElec  - Motor electrical angle (Q15)
//!
//
//#############################################################################
//
//
// $Copyright:
// Copyright (C) 2026 Texas Instruments Incorporated - http://www.ti.com/
//
// Redistribution and use in source and binary forms, with or without 
// modification, are permitted provided that the following conditions 
// are met:
// 
//   Redistributions of source code must retain the above copyright 
//   notice, this list of conditions and the following disclaimer.
// 
//   Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the 
//   documentation and/or other materials provided with the   
//   distribution.
// 
//   Neither the name of Texas Instruments Incorporated nor the names of
//   its contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
// 
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT 
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
// A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT 
// OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, 
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT 
// LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT 
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE 
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
// $
//#############################################################################
//
// Included Files
//
extern "C"{
    #include "driverlib.h"
    #include "device.h"
    #include "IQmathLib.h"
    #include "eqep_ex2_calculation.h"
    #include "board.h"
    #include "sysctl.h"
}

#include <math.h>
#include "pi.hpp"
//
// Defines
//
#define _USE_MATH_DEFINES
#define TB_CLK    DEVICE_SYSCLK_FREQ        // Time base clock is SYSCLK
#define PWM_CLK   20000UL                     // We want to output at 5 kHz
                                            // (300 rpm)
#define PRD_VAL   (TB_CLK / (PWM_CLK * 2))  // Calculate value period value
                                            // for up-down count mode
#define TEST_CMPA 4999U
// .9999 / 4000 converted to IQ26 fixed point format
#define MECH_SCALER     16776
// 2 pole pairs in this example
#define POLE_PAIRS      7
// Angular offset between encoder and Phase A
#define CAL_ANGLE       0
// See Equation 5 in eqep_ex2_calculation.c
#define SPEED_SCALER    ((((uint64_t)32 * DEVICE_SYSCLK_FREQ / 64) * 60) / (24000000))
// Base/max rpm is 6000rpm
#define BASE_RPM        6000
#define PI 3.141592653589
#define SEND 10
#define BUFFER_SIZE 6
#define ENCODER_CPR 4096
#define ALIGN_TIME 3000
#define SETTLE_TIME 2000
#define SPEED_DECIM 32
#define SPEED_TS (0.00016665f*SPEED_DECIM)
//
// Function Prototypes
//
    void initEPWM(void);
    __interrupt void epwmISR(void);
    void SCI_Send(uint16_t val);

//
// Globals
//
PosSpeed_Object posSpeed =
{
    0, 0, 0, 0,     // Initialize outputs to zero
    MECH_SCALER,    // mechScaler
    POLE_PAIRS,     // polePairs
    CAL_ANGLE,      // calAngle
    SPEED_SCALER,   // speedScaler
    0,              // Initialize output to zero
    BASE_RPM,       // baseRPM
    0, 0, 0, 0      // Initialize outputs to zero
};
uint16_t interruptCount = 0;
uint32_t count =0;  // counter to check measurement gets saturated
uint32_t pass=0, fail =0; // Pass or fail indicator
uint8_t en_flag=0;
float vf_k=0.04f;
float target_freq=200.0f/60.0f*POLE_PAIRS;
float amp;
static volatile float theta = 0.0f;
float alpha,beta=0.0f;
const float SVPWM_LIMIT = 0.5f;
float target_rpm=200.0f;
float target_speed=(float)ENCODER_CPR*200.0f/60.0f;
float current_freq=0.0f;
float speed_flt=0.0f;
int32_t last_pos=0;
uint16_t decim_cnt=0;
SpeedPI speed_pi;
float base=PRD_VAL/2.0f;
char tx_buf[BUFFER_SIZE];
uint16_t static cmpa,cmpb,cmpc;
float fa,fb,fc;
typedef enum {
    STATE_ALIGN=0,
    STATE_AUTO_ZERO,
    STATE_RUM
} MotorState_t;
MotorState_t motorState_t=STATE_ALIGN;
uint32_t state_timer=0;
float offset;
float align_pos;
float freq_adj;
//
// Main
//
void main(void)
{
    //
    // Initialize device clock and peripherals
    //
    Device_init();

    //
    // Disable pin locks and enable internal pullups.
    //
    Device_initGPIO();

    //
    // Initialize PIE and clear PIE registers. Disables CPU interrupts.
    //
    Interrupt_initModule();

    //
    // Initialize the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    //
    Interrupt_initVectorTable();

    //
    // Board Initialization
    // Setup eQEP1, configuring the unit timer and quadrature capture units
    // Initialize GPIOs for use as EQEP1A, EQEP1B, and EQEP1I
    //
    Board_init();
    EPWM_clearTripZoneFlag(EPWM2_BASE, EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_CBC);
    EPWM_clearTripZoneFlag(EPWM3_BASE, EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_CBC);
    EPWM_clearTripZoneFlag(EPWM5_BASE, EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_CBC);
    //
    // Initialize GPIO0 to ePWM1A, GPIO1 to ePWM1B, and GPIO4 as an output.
    // They will be used to simulate incoming eQEP Phase A, Phase B, and Index
    // signals respectively.
    //
    GPIO_setPinConfig(GPIO_0_EPWM1_A);
    GPIO_setPadConfig(0, GPIO_PIN_TYPE_STD);

    GPIO_setPinConfig(GPIO_1_EPWM1_B);
    GPIO_setPadConfig(1, GPIO_PIN_TYPE_STD);
    EPWM_setCountModeAfterSync(myEPWM0_BASE, EPWM_COUNT_MODE_UP_AFTER_SYNC);
    EPWM_setCountModeAfterSync(myEPWM1_BASE, EPWM_COUNT_MODE_UP_AFTER_SYNC);
    EPWM_setCountModeAfterSync(myEPWM2_BASE, EPWM_COUNT_MODE_UP_AFTER_SYNC);
    GPIO_writePin(4,1);
    //
    // Interrupts that are used in this example are re-mapped to ISR functions
    // found within this file.
    //
    Interrupt_register(INT_EPWM1, &epwmISR);
    //Interrupt_register(INT_myEPWM0,&INT_myEPWM0_ISR);
    //
    // Setup ePWM1 to generate a 5 kHz signal to be an input to the eQEP
    //
    initEPWM();
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    //
    // Enable interrupts required for this example
    //
    Interrupt_enable(INT_EPWM1);
    Interrupt_enable(INT_myEPWM0);
    myEQEP0_init();
    EQEP_enableModule(myEQEP0_BASE);

    //
    // Enable Global Interrupt (INTM) and realtime interrupt (DBGM)
    //
    EINT;
    ERTM;

    //
    // Loop indefinitely

    while(1)
    {
        uint16_t pos_new=EQEP_getPosition(myEQEP0_BASE);
        float mech_rad_now=((float)pos_new/4096.0f)*2.0f*PI;
        float real_theta=mech_rad_now*7.0f;
        while (real_theta>=2.0f*PI) {
            real_theta-=2.0f*PI;
        }
        float virt=mech_rad_now*7.0f+offset;
        while (virt>=2.0f*PI) {
            virt-=2.0f*PI;
        }
        while (virt<0.0f) {
            virt+=2.0f*PI;
        }
        uint16_t virtual_angle=(uint16_t)((virt/(2.0f*PI))*4096.0f);
        SCI_Send((uint16_t)speed_flt);
        SCI_writeCharBlockingFIFO(mySCI0_BASE,(uint16_t)',');
        SCI_Send((uint16_t)current_freq);
        SCI_writeCharBlockingNonFIFO(mySCI0_BASE,(uint16_t)',');
        SCI_Send((uint16_t)target_speed);
        SCI_writeCharBlockingNonFIFO(mySCI0_BASE,(uint16_t)'\n');
        DEVICE_DELAY_US(1000);
    }


}

//
// Function to configure ePWM1 to generate a 5 kHz signal.
//
void initEPWM(void)
{
    //
    // Disable the ePWM time base clock before configuring the module
    //
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    //
    // Set phase shift to 0 and clear the time base counter
    //
    EPWM_setPhaseShift(EPWM1_BASE, 0);
    EPWM_setTimeBaseCounter(EPWM1_BASE, 0);

    //
    // Disable the shadow load; the load will be immediate instead
    //
    EPWM_disableCounterCompareShadowLoadMode(EPWM1_BASE,
                                             EPWM_COUNTER_COMPARE_A);
    EPWM_disableCounterCompareShadowLoadMode(EPWM1_BASE,
                                             EPWM_COUNTER_COMPARE_B);
    //
    // Set the compare A value to half the period value, compare B to 0
    //
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, PRD_VAL/2);
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_B, 0);

    //
    // Set action qualifier behavior on compare A events
    // - EPWM1A --> 1 when CTR = CMPA and increasing
    // - EPWM1A --> 0 when CTR = CMPA and decreasing
    //
    EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A,
                                  EPWM_AQ_OUTPUT_HIGH,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A,
                                  EPWM_AQ_OUTPUT_LOW,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);

    //
    // Set action qualifier behavior on compare B events
    // - EPWM1B --> 1 when CTR = PRD and increasing
    // - EPWM1B --> 0 when CTR = 0 and decreasing
    //
    EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_B,
                                  EPWM_AQ_OUTPUT_HIGH,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_PERIOD);
    EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_B,
                                  EPWM_AQ_OUTPUT_LOW,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_ZERO);

    //
    // Enable interrupt when the counter is equal to PRD
    //
    //EPWM_setInterruptSource(EPWM1_BASE, EPWM_INT_TBCTR_PERIOD);
    //EPWM_enableInterrupt(EPWM1_BASE);

    //
    // Interrupt on first event
    //
    //EPWM_setInterruptEventCount(EPWM1_BASE, 1);

    //
    // Set the time base clock prescaler to /1
    //
    EPWM_setClockPrescaler(EPWM1_BASE, EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);

    //
    // Set the period value; don't shadow the register
    //
    EPWM_setPeriodLoadMode(EPWM1_BASE, EPWM_PERIOD_DIRECT_LOAD);
    EPWM_setTimeBasePeriod(EPWM1_BASE, PRD_VAL);

    //
    // Put the time base counter into up-down count mode
    //
    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP_DOWN);

    //
    // Sync the ePWM time base clock
    //
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

//
// ePWM1 ISR--interrupts once every 4 QCLK counts (one period)
//
__interrupt void epwmISR(void)
{
    uint16_t i;

    //
    // Position speed and measurement
    //
    PosSpeed_calculate(&posSpeed, &count);

    //
    // Comparing the eQEP measured frequency with the ePWM frequency
    // After count becomes 3 , eQEP measurement gets saturated and if
    // measure speed is 5 more or less than input speed then pass = 1
    //
    if (count >= 2){
        if (((posSpeed.speedRPMFR - 300) < 5) &&
             ((posSpeed.speedRPMFR - 300) > -5))
        {
            pass = 1; fail = 0;
        }
        else {
            fail = 1; pass = 0;
        }
       }

    //
    // Control loop for position control and speed control
    //
    interruptCount++;
    if(interruptCount == 1000)
    {
        //
        // Pulse index signal (1 pulse/rev)
        //
        GPIO_writePin(2, 1);
        for(i = 0; i < 700; i++)
        {
            ;
        }
        GPIO_writePin(2, 0);
    }

    //
    // Clear interrupt flag and issue ACK
    //
    EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP3);
}
__interrupt void INT_myEPWM0_ISR(void)
{
    uint16_t pos=EQEP_getPosition(myEQEP0_BASE);
    switch (motorState_t) {
        case STATE_ALIGN:
            theta=0.0f;
            amp=0.3f;
            state_timer++;
            if (state_timer>ALIGN_TIME) {
                last_pos=(int32_t)EQEP_getPosition(myEQEP0_BASE);
                speed_flt=0.0f;
                current_freq=target_freq;
                decim_cnt=0;
                speed_pi.Reset();
                motorState_t=STATE_RUM;
                state_timer=0;
            }
            break;
        case STATE_RUM:
            if (++decim_cnt>=SPEED_DECIM) {
            decim_cnt=0;
            int32_t dp=(int32_t)pos-last_pos;
            if (dp>ENCODER_CPR/2) {
                dp-=ENCODER_CPR;
            }
            if (dp<-ENCODER_CPR/2) {
                dp+=ENCODER_CPR;
            }
            float speed=(float)dp/SPEED_TS;
            speed_flt=speed_flt*0.8f+speed*0.2f;
            last_pos=(int32_t)pos;
            float freq_adj=speed_pi.Update(target_speed,speed_flt);
            current_freq=target_freq+freq_adj;
            if(current_freq>50.0f)current_freq=50.0f;
            if(current_freq<-50.0f)current_freq=-50.0f;
            }
            theta+=2.0f*PI*current_freq*0.00016665f;
            while(theta>=2.0f*PI)theta-=2.0*PI;
            while(theta<0.0f)theta+=2.0f*PI;
            amp=vf_k*current_freq+0.1f;
            if(amp>0.95f)amp=0.95f;
            if(amp<0.0f)amp=0.0f;
    }   
    const float K=(float)PRD_VAL/sqrtf(3.0f);
    alpha =amp*cosf(theta);
    beta  = amp*sinf(theta);
    float tri=(amp/6.0f)*cosf(3.0f*theta);
    float va=amp*cosf(theta)+tri;
    float vb=amp*cosf(theta-2.0f*PI/3.0f)+tri;
    float vc=amp*cosf(theta+2.0f*PI/3.0f)+tri;
    float scale=((float)PRD_VAL/2.0f);
    fa=base+scale*va;
    fb=base+scale*vb;
    fc=base+scale*vc;
    if(fa!=fa) fa=base;
    if(fb!=fb) fb=base;
    if(fc!=fc) fc=base;
    if(fa>(float)PRD_VAL) fa=(float)PRD_VAL;
    if(fa<0.0f)fa=0.0f;
    if(fb>(float)PRD_VAL) fb=(float)PRD_VAL;
    if(fb<0.0f)fb=0.0f;
    if(fc>(float)PRD_VAL) fc=(float)PRD_VAL;
    if(fc<0.0f)fc=0.0f;
    cmpa=(uint16_t)fa;
    cmpb=(uint16_t)fb;
    cmpc=(uint16_t)fc;


    //限幅
    if(cmpa> PRD_VAL) cmpa= PRD_VAL;
    if(cmpb> PRD_VAL) cmpb= PRD_VAL;
    if(cmpc > PRD_VAL) cmpc = PRD_VAL;

    EPWM_setCounterCompareValue(myEPWM0_BASE,EPWM_COUNTER_COMPARE_A, cmpa);
    EPWM_setCounterCompareValue(myEPWM1_BASE,EPWM_COUNTER_COMPARE_A, cmpb);
    EPWM_setCounterCompareValue(myEPWM2_BASE,EPWM_COUNTER_COMPARE_A, cmpc);

    EPWM_clearEventTriggerInterruptFlag(myEPWM0_BASE);
    Interrupt_clearACKGroup(INT_myEPWM0_INTERRUPT_ACK_GROUP);
}
void SCI_Send(uint16_t val){
    int idx=0;
    if (val==0) {
        SCI_writeCharBlockingNonFIFO(mySCI0_BASE, (uint16_t)'0');
        return;
    }
    while (val>0) {
        tx_buf[idx++]=(char)('0'+(val%10U));
        val/=10U;
    }
    while (idx--) {
        SCI_writeCharBlockingNonFIFO(mySCI0_BASE, (uint16_t)tx_buf[idx]);
    }

}


