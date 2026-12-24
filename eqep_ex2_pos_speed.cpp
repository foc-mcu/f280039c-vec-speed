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
#include "svpwm.hpp"
#include "Encoder.hpp"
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
float base=PRD_VAL/2.0f;
Svpwm svpwm((float)PRD_VAL,base);
uint8_t en_flag=0;
float vf_k=0.04f;
float target_freq=250.0f/60.0f*POLE_PAIRS;
float amp;
static volatile float theta = 0.0f;
const float SVPWM_LIMIT = 0.5f;
float target_rpm=250.0f;
float current_freq=0.0f;
float speed_flt=0.0f;
int32_t last_pos=0;
uint16_t decim_cnt=0;
SpeedPI speed_pi;
char tx_buf[BUFFER_SIZE];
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
Encoder myEncoder(EQEP1_BASE,4096,0.0001f);
int32_t dp_debug=0.0f;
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
    EPWM_setCountModeAfterSync(myEPWM0_BASE, EPWM_COUNT_MODE_UP_AFTER_SYNC);
    EPWM_setCountModeAfterSync(myEPWM1_BASE, EPWM_COUNT_MODE_UP_AFTER_SYNC);
    EPWM_setCountModeAfterSync(myEPWM2_BASE, EPWM_COUNT_MODE_UP_AFTER_SYNC);
    
    //
    // Interrupts that are used in this example are re-mapped to ISR functions
    // found within this file.
    //
    Interrupt_register(INT_myEPWM0,&INT_myEPWM0_ISR);
    //
    // Setup ePWM1 to generate a 5 kHz signal to be an input to the eQEP
    //
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    //
    // Enable interrupts required for this example
    //
    Interrupt_enable(INT_myEPWM0);
    myEQEP0_init();
    myEncoder.init();
    GPIO_writePin(4,1);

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
        SCI_Send((uint16_t)(int16_t)(speed_flt*10));
        SCI_writeCharBlockingFIFO(mySCI0_BASE,(uint16_t)',');
        SCI_Send((uint16_t)(int16_t)(freq_adj*1000));
        SCI_writeCharBlockingNonFIFO(mySCI0_BASE,(uint16_t)',');
        SCI_Send((uint16_t)(int16_t)(current_freq*10));
        SCI_writeCharBlockingNonFIFO(mySCI0_BASE,(uint16_t)'\n');
        DEVICE_DELAY_US(1000);
    }


}

__interrupt void epwmISR(void)
{
    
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
            dp_debug=dp;
            if (dp>ENCODER_CPR/2) {
                dp-=ENCODER_CPR;
            }
            if (dp<-ENCODER_CPR/2) {
                dp+=ENCODER_CPR;
            }
            float speed=(float)dp/ENCODER_CPR/SPEED_TS*60.0f;
            speed_flt=speed_flt*0.8f+speed*0.2f;
            last_pos=(int32_t)pos;
            float freq_adj=speed_pi.Update(target_rpm,speed_flt);
            current_freq=target_freq+freq_adj;
            if(current_freq>50.0f)current_freq=50.0f;
            if(current_freq<-50.0f)current_freq=-50.0f;
            }
            amp=vf_k*current_freq+0.1f;
            if(amp>0.95f)amp=0.95f;
            if(amp<0.0f)amp=0.0f;
        }
    theta+=2.0f*PI*current_freq*0.00016665f;
    while(theta>=2.0f*PI)theta-=2.0*PI;
    while(theta<0.0f)theta+=2.0f*PI;   
    Svpwm::Duty duty=svpwm.compute(amp,theta);
    EPWM_setCounterCompareValue(myEPWM0_BASE,EPWM_COUNTER_COMPARE_A, duty.a);
    EPWM_setCounterCompareValue(myEPWM1_BASE,EPWM_COUNTER_COMPARE_A, duty.b);
    EPWM_setCounterCompareValue(myEPWM2_BASE,EPWM_COUNTER_COMPARE_A, duty.c);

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

