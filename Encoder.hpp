#ifndef ENCODER_HPP
#define ENCODER_HPP

#include "driverlib.h"
#include "device.h"
#include <stdint.h>

class Encoder {
private:
    uint32_t base_;
    uint16_t cpr_;
    float    ts_;
    int32_t  last_pos_;      // 加下划线
    uint16_t decim_cnt_;     // 加下划线
    float    speed_filt_;    // 加下划线

    static const uint16_t DECIM;
    static const float    ALPHA;

public:
    Encoder(uint32_t base, uint16_t cpr, float ts);

    void     init();
    uint16_t readPos();
    float    UpdateSpeed();

    float    getSpeed() const { return speed_filt_; }
    uint16_t getCpr()   const { return cpr_; }
    uint32_t getBase()  const { return base_; }

    void ResetPosition() { last_pos_ = (int32_t)EQEP_getPosition(base_); }
    void ResetSpeed()    { speed_filt_ = 0.0f; decim_cnt_ = 0; }
};

#endif   // ENCODER_HPP