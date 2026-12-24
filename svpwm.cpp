#include "svpwm.hpp"
#include <math.h>
#ifndef PI
#define PI 3.14159265658979323846f
#endif
float Svpwm::safeClamp(float f)const{
    if(f!=f)return base_;
    if(f>prd_val_)return prd_val_;
    if(f<0.0f)return 0.0f;
    return f;
}
Svpwm::Duty Svpwm::compute(float amp,float theta)const{
    if(amp!=amp)amp=0.0f;
    if(amp>=amp_max_)amp=amp_max_;
    if(amp<=0.0f)amp=0.0f;
    while(theta>=2.0f*PI) theta-=2.0f*PI;
    while(theta<=0.0f)theta+=2.0f*PI;
    float tri=(amp/6.0f)*cosf(3.0f*theta);
    float va=amp*cosf(theta)+tri;
    float vb=amp*cosf(theta-2.0f*PI/3.0f)+tri;
    float vc=amp*cosf(theta+2.0f*PI/3.0f)+tri;
    float scale =prd_val_/2.0f;
    return Duty((uint16_t)safeClamp(base_+scale*va),(uint16_t)safeClamp(base_+scale*vb),(uint16_t)safeClamp(base_+scale*vc));
}
