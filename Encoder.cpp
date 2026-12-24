#include "Encoder.hpp"

// 静态常量类外定义
const uint16_t Encoder::DECIM = 32;
const float    Encoder::ALPHA = 0.15f;

// 构造函数
Encoder::Encoder(uint32_t base, uint16_t cpr, float ts)
    : base_(base)
    , cpr_(cpr)
    , ts_(ts)
    , last_pos_(0)
    , decim_cnt_(0)
    , speed_filt_(0.0f)
{
}

// 初始化
void Encoder::init()
{
    EQEP_enableModule(base_);                // 注意：没有 base:
    last_pos_   = (int32_t)EQEP_getPosition(base_);
    decim_cnt_  = 0;
    speed_filt_ = 0.0f;
}

// 读位置
uint16_t Encoder::readPos()
{
    return (uint16_t)EQEP_getPosition(base_);
}

// 更新速度
float Encoder::UpdateSpeed()
{
    int32_t pos_now;
    int32_t delta;
    float   speed_raw;

    if (++decim_cnt_ < DECIM)
    {
        return speed_filt_;
    }
    decim_cnt_ = 0;

    pos_now = (int32_t)EQEP_getPosition(base_);
    delta   = pos_now - last_pos_;

    // 处理 16 位回绕
    if (delta > (int32_t)(cpr_ / 2))
    {
        delta -= (int32_t)cpr_;
    }
    else if (delta < -(int32_t)(cpr_ / 2))
    {
        delta += (int32_t)cpr_;
    }

    last_pos_ = pos_now;

    // 增量 -> rpm
    speed_raw = ((float)delta / (float)cpr_)
              / (ts_ * (float)DECIM)
              * 60.0f;

    // 一阶低通滤波
    speed_filt_ = ALPHA * speed_raw + (1.0f - ALPHA) * speed_filt_;

    return speed_filt_;
}