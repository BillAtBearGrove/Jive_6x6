#include "PID.h"
extern bool echo;
PID::PID() {
    Iterm_prev = 0;
    errorPrev = 0;
    Out_prev = 0;
    previousTime = millis();
}
float PID::calc(float error, float FFterm ) {
    unsigned long thisTime = millis();
    float dT = max(0.0001,(thisTime - previousTime));
    previousTime = thisTime;
    float Pterm = Kp * error;
    float Dterm = Kd * ( error - errorPrev ) / dT;
    float thisMax = constrain(Out_prev + rateLimInc*dT, Out_min, Out_max);
    float thisMin = constrain(Out_prev - rateLimInc*dT, Out_min, Out_max);
    float FPDterm = constrain(FFterm + Pterm + Dterm, thisMin, thisMax);
    float Iterm = constrain((Ki * error * dT) + ( (1-(iForget*dT) ) * Iterm_prev ) , thisMin - FPDterm, thisMax - FPDterm);
    float OUT =  FPDterm + Iterm;
    errorPrev = error;
    Iterm_prev = Iterm;
    Out_prev = OUT;
    return OUT;
}
void PID::setConstants(float Kp_, float Ki_, float Kd_, float iForget_) { Kp = Kp_; Ki = Ki_; Kd = Kd_; iForget = iForget_; }
void PID::setLimits(float a, float b) { Out_min = a; Out_max = b; }
void PID::setRateLimit(float inc, float dec) { rateLimInc = inc; rateLimDec = (dec==0) ? inc : dec; }
void PID::reset(float resetValue) { Iterm_prev = 0; errorPrev = resetValue; Out_prev = 0; previousTime = millis(); }
