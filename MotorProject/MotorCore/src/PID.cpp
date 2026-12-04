// PID.cpp
// PID error Controller with FeedForward library
// Your original algorithm. Only change: calc() is split in two, the original
// two-argument version (dT from millis()) and a new version with dT passed in.
#include "PID.h"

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
    return calc(error, FFterm, dT);
}

float PID::calc(float error, float FFterm, float dT) {
    if (dT < 0.0001f) dT = 0.0001f;

    float Pterm = Kp * error;
    float Dterm = Kd * ( error - errorPrev ) / dT;
    float thisMax = constrain(Out_prev + rateLimInc*dT, Out_min, Out_max);
    float thisMin = constrain(Out_prev - rateLimInc*dT, Out_min, Out_max);
    float FPDterm = constrain(FFterm + Pterm + Dterm, thisMin, thisMax); // FeedForwardterm + Pterm + Dterm (limited to overall Min/Max and rate limited from previous OUT value)

    float Iterm = constrain((Ki * error * dT) + ( max(0.0f, 1.0f-(iForget*dT) ) * Iterm_prev ) , thisMin - FPDterm, thisMax - FPDterm); // staturate the Iterm term at man/max minus the other terms to avoid over-saturation of Iterm (aka Iterm or Ki "windup")
    float OUT =  FPDterm + Iterm;

    lastPterm = Pterm; lastIterm = Iterm; lastDterm = Dterm;
    errorPrev = error;
    Iterm_prev = Iterm;
    Out_prev = OUT;

    return OUT;
}

void PID::setConstants(float Kp_, float Ki_, float Kd_, float iForget_) {
    Kp = Kp_;
    Ki = Ki_;
    Kd = Kd_;
    iForget = iForget_;
    return;
}

void PID::setLimits(float Out_min_, float Out_max_) {
    Out_min = Out_min_;
    Out_max = Out_max_;
    return void();
}

void PID::setRateLimit(float rateLimInc_, float rateLimDec_) {
    rateLimInc = rateLimInc_;
    if (rateLimDec_==0){
      rateLimDec = rateLimInc_;
    } else {
      rateLimDec = rateLimDec_;
    }
    return void();
}

void PID::reset(float resetValue) {
    Iterm_prev = 0;
    errorPrev = resetValue;
    Out_prev = 0;
    lastPterm = lastIterm = lastDterm = 0;
    previousTime = millis();
    return;
}
