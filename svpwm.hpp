#pragma  once
#include <stdint.h>
class Svpwm {
public:
    struct Duty{
        uint16_t a;
        uint16_t b;
        uint16_t c;
        Duty():a(0),b(0),c(0){};
        Duty(uint16_t va,uint16_t vb,uint16_t vc):a(va),b(vb),c(vc){}
    };
    explicit Svpwm(float period,float base_val,float amp_max=0.95f):prd_val_(period),base_(base_val),amp_max_(amp_max){}
    Duty compute(float amp,float theta)const;
    void setPeriod(float prd_val,float base_val){prd_val_=prd_val;base_=base_val;}
    void setAmpmax(float m){amp_max_=m;}
    float period() const{return prd_val_;}
    float ampMax()const {return amp_max_;}
private:
    float prd_val_;
    float base_;
    float amp_max_;
    float safeClamp(float f)const;

};
