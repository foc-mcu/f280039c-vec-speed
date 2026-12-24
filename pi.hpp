#pragma once
#include <algorithm>
template<typename Derived>
class PIController{
    protected:
        float kp_;
        float ki_;
        float ts_;
        float out_max_;
        float out_min_;
        float intergral_;
        float output_;
        float intergral_max_;
        float lp_alpha_;
        float lp_state_;
    public:PIController(float kp,float ki,float ts,float out_min,float out_max):kp_(kp),ki_(ki),ts_(ts),out_min_(out_min),out_max_(out_max),intergral_(0.0f),output_(0.0f),intergral_max_(1.0f),lp_alpha_(0.0f),lp_state_(0.0f){}
    ~PIController(){};
    float Update(float ref,float fb){
        float err=ref-fb;
        intergral_+=err*ts_;
        if(intergral_>intergral_max_) intergral_=intergral_max_;
        if(intergral_<-intergral_max_) intergral_=-intergral_max_;
        float out=kp_*err+ki_*intergral_;
        out=static_cast<Derived*>(this)->PostProcess(out);
        if(out>out_max_)out=out_max_;
        if(out<out_min_)out=out_min_;
        return output_;
    }
    void setGains(float kp,float ki){kp_=kp;ki_=ki;}
    void Reset(){intergral_=0.0f;output_=0.0f;lp_state_=0.0f;}
    void setInteralMax(float m){intergral_max_=m;}
    
};
class SpeedPI:public PIController<SpeedPI>{
    public:SpeedPI():PIController(0.0005f,0.0005f,0.00533f,-20.0f,20.0f){
        setInteralMax(300000.0f);
    }
    float PostProcess(float out){
        return out;
    };

};
