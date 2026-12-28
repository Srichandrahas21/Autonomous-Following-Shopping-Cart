#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "Config.h"

namespace Cart {

inline float clamp(float x,float a,float b){
    return std::max(a,std::min(b,x));
}

inline float approach(float x,float goal,float step){
    return x+clamp(goal-x,-step,step);
}

inline float smooth(float x){
    x=clamp(x,0,1);
    return x*x*(3-2*x);
}

inline bool configurationValid(){
    return Cfg::CALIBRATION_VERIFIED &&
           Cfg::WHEEL_DIAMETER_M>0.02f &&
           Cfg::WHEEL_DIAMETER_M<0.5f &&
           Cfg::TRACK_WIDTH_M>0.05f &&
           Cfg::TRACK_WIDTH_M<1.5f &&
           Cfg::COUNTS_PER_REV_L>10 &&
           Cfg::COUNTS_PER_REV_R>10 &&
           std::abs(Cfg::ENCODER_SIGN_L)==1 &&
           std::abs(Cfg::ENCODER_SIGN_R)==1;
}

inline int quadratureDelta(unsigned oldState,unsigned newState){
    static const int8_t table[16]={
        0,-1,1,0,
        1,0,0,-1,
        -1,0,0,1,
        0,1,-1,0
    };
    return table[(oldState<<2)|newState];
}

struct WheelSpeedPI {
    float integral=0,pwm=0;

    void reset(){
        integral=0;
        pwm=0;
    }

    int step(
        float target,
        float measured,
        float dt,
        float ks,
        float kv,
        float kp,
        float ki,
        float feedback=1
    ){
        if(target<0.008f){
            reset();
            return 0;
        }

        float error=target-measured;

        float proposed=clamp(
            integral+ki*feedback*feedback*error*dt,
            -70,
            70
        );

        float friction=ks*clamp(target/0.08f,0,1);
        float raw=friction+kv*target+kp*feedback*error+proposed;

        bool helps=
            (raw>Cfg::MAX_PWM && error<0) ||
            (raw<0 && error>0);

        if(
            (raw>=0 && raw<=Cfg::MAX_PWM &&
             std::fabs(raw-pwm)<20) ||
            helps
        ){
            integral=proposed;
        }

        float demand=clamp(
            friction+kv*target+kp*feedback*error+integral,
            0,
            float(Cfg::MAX_PWM)
        );

        pwm=approach(
            pwm,
            demand,
            Cfg::PWM_CHANGE_PER_S*dt
        );

        return int(pwm+0.5f);
    }
};

enum class Mode {
    DISARMED,
    FOLLOW,
    PAUSE,
    FAULT,
    TEST
};

// Recovery observes real camera offsets independently
// of the steering filter.
struct VisualTurnRecovery {
    struct Sample {
        uint32_t at=0;
        float error=0;
    };

    Sample history[20];

    unsigned samples=0;
    unsigned centerFrames=0;
    unsigned progressFrames=0;
    unsigned attempts=0;

    uint32_t seenAt=0,centerAt=0,candidateAt=0,progressAt=0;
    uint32_t pulseAt=0,assessAt=0,lastAttemptAt=0;
    uint32_t budgetAt=0,releaseAt=0;

    int side=0,candidateSide=0,pulseSide=0;

    bool haveObservation=false;
    bool active=false,releasing=false,assessing=false;
    bool used=false,blocked=false,haveAttempt=false,watching=false;

    float observed=0,attemptError=0,lastGain=0,releaseGain=0;

    int peak=0;
    const char* status="IDLE";

    void stop(){
        // End a nonfailed incident while retaining global rate limits.
        if(!blocked)used=false;

        active=releasing=assessing=watching=false;
        samples=0;
        status="IDLE";
    }

    void reset(){
        *this=VisualTurnRecovery{};
    }

    void newIncident(int direction){
        side=direction;
        used=blocked=assessing=false;
        progressFrames=0;
        samples=0;
    }

    void observe(float x,uint32_t at){
        if(
            haveObservation &&
            static_cast<int32_t>(at-seenAt)<=0
        ){
            return;
        }

        if(
            haveObservation &&
            at-seenAt>Cfg::MAX_FRAME_AGE_MS
        ){
            samples=centerFrames=progressFrames=0;
            candidateSide=0;
        }

        seenAt=at;
        observed=x;
        haveObservation=true;

        float error=std::fabs(x);
        int direction=x>=0?1:-1;

        if(error<=Cfg::CENTER_DEADBAND){
            if(!centerFrames)centerAt=at;

            ++centerFrames;
            samples=0;
            candidateSide=0;

            if(centerFrames>=2 && at-centerAt>=80){
                newIncident(0);
            }
            return;
        }

        centerFrames=0;

        if(
            used &&
            direction==side &&
            error<=attemptError-Cfg::NUDGE_PROGRESS
        ){
            if(!progressFrames)progressAt=at;

            ++progressFrames;

            if(progressFrames>=2 && at-progressAt>=80){
                newIncident(direction);
            }
        }else{
            progressFrames=0;
        }

        if(error<Cfg::NUDGE_MIN_ERROR){
            samples=0;
            candidateSide=0;
            return;
        }

        if(direction!=candidateSide){
            candidateSide=direction;
            candidateAt=at;
            samples=0;
        }

        if(direction!=side){
            if(at-candidateAt<Cfg::NUDGE_SIDE_CONFIRM_MS){
                return;
            }

            newIncident(direction);
        }

        if(samples && at-history[samples-1].at<50){
            return;
        }

        if(samples==20){
            for(unsigned i=1;i<20;++i){
                history[i-1]=history[i];
            }
            --samples;
        }

        history[samples++]={at,error};
    }

    bool stagnant()const{
        if(
            samples<4 ||
            std::fabs(observed)<Cfg::NUDGE_MIN_ERROR
        ){
            return false;
        }

        int first=-1;

        for(int i=int(samples)-1;i>=0;--i){
            if(seenAt-history[i].at>=Cfg::NUDGE_WATCH_MS){
                first=i;
                break;
            }
        }

        if(first<0)return false;

        float lo=history[first].error;
        float hi=lo;

        for(unsigned i=unsigned(first);i<samples;++i){
            lo=std::min(lo,history[i].error);
            hi=std::max(hi,history[i].error);
        }

        return
            hi-lo<=Cfg::NUDGE_MAX_SPREAD &&
            history[first].error-std::fabs(observed)<
                Cfg::NUDGE_PROGRESS;
    }

    const char* apply(
        uint32_t now,
        bool pushAllowed,
        bool rotating,
        bool pivot,
        int& l,
        int& r
    ){
        bool fresh=
            haveObservation &&
            now-seenAt<=Cfg::MAX_FRAME_AGE_MS;

        float error=std::fabs(observed);
        int direction=observed>=0?1:-1;

        if(active){
            if(!pushAllowed || !fresh){
                stop();
                status="VISUAL_CANCEL";
                return "TURN_NUDGE_CANCELLED";
            }

            uint32_t elapsed=now-pulseAt;

            bool correcting=
                !pivot ||
                direction!=pulseSide ||
                error<Cfg::NUDGE_MIN_ERROR ||
                error<=attemptError-Cfg::NUDGE_PROGRESS;

            if(correcting && !releasing){
                releasing=true;
                releaseAt=now;
                releaseGain=lastGain;
                used=false;
                assessing=false;
            }

            if(
                elapsed>=Cfg::NUDGE_PULSE_MS ||
                (releasing &&
                 now-releaseAt>=Cfg::NUDGE_FALL_MS)
            ){
                active=false;
                watching=false;
                samples=0;
                assessing=!releasing;
                assessAt=now;

                status=releasing?"VISUAL_CANCEL":"VISUAL_DONE";

                return releasing?
                    "TURN_NUDGE_CANCELLED":
                    "TURN_NUDGE_DONE";
            }

            float gain=std::min(
                smooth(float(elapsed)/Cfg::NUDGE_RISE_MS),
                smooth(
                    float(Cfg::NUDGE_PULSE_MS-elapsed)/
                    Cfg::NUDGE_FALL_MS
                )
            );

            if(releasing){
                gain=std::min(
                    gain,
                    releaseGain*(
                        1-smooth(
                            float(now-releaseAt)/
                            Cfg::NUDGE_FALL_MS
                        )
                    )
                );
            }

            lastGain=gain;

            int floor=int(peak*gain+0.5f);

            l=std::min(Cfg::MAX_PWM,std::max(l,floor));
            r=std::min(Cfg::MAX_PWM,std::max(r,floor));

            // The overlay does not overwrite normal PI state.
            status=releasing?"VISUAL_RELEASE":"VISUAL_BOTH";

            return releasing?
                "TURN_NUDGE_RELEASE":
                "TURN_NUDGE";
        }

        if(
            assessing &&
            fresh &&
            direction==pulseSide &&
            error>=Cfg::NUDGE_MIN_ERROR &&
            now-assessAt>=Cfg::NUDGE_ASSESS_MS &&
            stagnant()
        ){
            blocked=true;
            assessing=false;
        }

        if(
            blocked &&
            fresh &&
            pivot &&
            direction==side &&
            error>=Cfg::NUDGE_MIN_ERROR
        ){
            l=r=0;
            status="VISUAL_FAILED";
            return "TURN_NUDGE_NO_PROGRESS";
        }

        watching=
            pushAllowed &&
            fresh &&
            pivot &&
            rotating &&
            direction==side &&
            error>=Cfg::NUDGE_MIN_ERROR;

        if(!watching){
            if(!rotating || !pivot || !fresh){
                samples=0;
            }
            status="IDLE";
            return nullptr;
        }

        if(used){
            status="VISUAL_ASSESS";
            return nullptr;
        }

        if(
            haveAttempt &&
            now-lastAttemptAt<Cfg::NUDGE_COOLDOWN_MS
        ){
            status="VISUAL_COOLDOWN";
            return nullptr;
        }

        if(
            attempts &&
            now-budgetAt>=Cfg::NUDGE_BUDGET_MS
        ){
            attempts=0;
        }

        if(attempts>=Cfg::NUDGE_MAX_ATTEMPTS){
            status="VISUAL_RATE_LIMIT";
            return nullptr;
        }

        status="VISUAL_WAIT";

        if(!stagnant())return nullptr;

        if(!attempts)budgetAt=now;

        ++attempts;
        haveAttempt=true;
        lastAttemptAt=pulseAt=now;

        active=used=true;
        releasing=assessing=false;
        pulseSide=direction;
        attemptError=error;
        lastGain=0;

        peak=std::min(
            Cfg::BOOST_CEILING_PWM,
            std::max(Cfg::BOOST_PWM,std::max(l,r))
        );

        status="VISUAL_BOTH";
        return "TURN_NUDGE";
    }
};

class Controller {
public:
    Mode mode=Mode::DISARMED;
    const char* reason="BOOT";

    bool fault=false;
    bool turning=false;
    bool waiting=true;
    bool rangeValid=false;

    float rawRange=-1,range=-1,leaderSpeed=0;
    float measuredL=0,measuredR=0;
    float targetL=0,targetR=0;
    float base=0,omega=0,offset=0;

    int pwmL=0,pwmR=0;

    uint32_t rangeAt=0,stableAt=0;
    unsigned stableSamples=0;

    uint32_t turnAgeMs=0,turnIdleMs=0;

    float boostWaitL=0,boostWaitR=0;
    const char* assistState="IDLE";

    WheelSpeedPI left,right;

    void zero(){
        halt();
        motionAge=0;
        trackingBraking=false;
        turnAgeMs=turnIdleMs=0;
    }

    void stop(const char* why="STOP",uint32_t now=0){
        if(std::strcmp(why,"REMOTE_STOP")!=0){
            quickResume=false;
        }

        if(mode==Mode::FOLLOW){
            quickResume=
                !fault &&
                !waiting &&
                std::strcmp(why,"REMOTE_STOP")==0;

            savedMotionAge=motionAge;
            stoppedAt=now;
        }

        mode=fault?Mode::FAULT:Mode::DISARMED;

        if(!fault)reason=why;

        zero();
    }

    void trip(const char* why){
        quickResume=false;
        fault=true;
        mode=Mode::FAULT;
        reason=why;
        zero();
    }

    void clear(){
        fault=false;
        mode=Mode::DISARMED;
        reason="RESET";

        zero();

        waiting=true;
        turning=false;
        turnClock=false;
        reacquiring=false;
        startSamples=0;

        haveTrusted=haveClearance=rangeHold=quickResume=
            steerReady=false;

        candidateCount=recoverSamples=0;

        resetAligned();

        boostUsedL=boostUsedR=false;
        visualRecovery.reset();
        steerNeutral=true;
    }

    bool follow(
        float x,
        uint32_t now=0,
        uint32_t frameAge=0
    ){
        if(fault)return false;

        if(!configurationValid()){
            reason="CALIBRATION_REQUIRED";
            return false;
        }

        bool entering=mode!=Mode::FOLLOW;

        if(entering){
            bool resume=
                quickResume &&
                now-stoppedAt<1000 &&
                !waiting;

            quickResume=false;
            turnClock=false;
            steerReady=false;
            steerNeutral=true;

            if(!resume){
                waiting=true;
                turning=false;
                reacquiring=false;
                startSamples=0;
                resetAligned();
                zero();
            }else{
                motionAge=savedMotionAge;
            }
        }

        // A centered observation cannot invent opposite steering.
        uint32_t at=now-frameAge;
        float value=clamp(x,-1,1);
        int32_t elapsed=static_cast<int32_t>(at-steerAt);

        if(std::fabs(value)<=Cfg::CENTER_DEADBAND){
            steerNeutral=true;
        }else if(std::fabs(value)>=Cfg::CENTER_RELEASE){
            steerNeutral=false;
        }

        if(steerNeutral){
            steerPosition=0;
        }else if(
            !steerReady ||
            elapsed<=0 ||
            elapsed>500 ||
            value*steerPosition<=0
        ){
            steerPosition=value;
        }else{
            float dt=clamp(
                elapsed/1000.0f,
                0.001f,
                0.35f
            );

            float alpha=1-std::exp(
                -dt/Cfg::STEER_FILTER_S
            );

            steerPosition+=alpha*(value-steerPosition);

            if(value>0){
                steerPosition=std::max(0.0f,steerPosition);
            }else{
                steerPosition=std::min(0.0f,steerPosition);
            }
        }

        steerAt=at;
        steerReady=true;
        offset=clamp(steerPosition,-1,1);

        visualRecovery.observe(value,at);

        trackingBraking=false;
        mode=Mode::FOLLOW;

        if(entering)reason="FOLLOW_START";

        return true;
    }

    bool trackingBrake(uint32_t now){
        if(
            fault ||
            mode!=Mode::FOLLOW ||
            waiting
        ){
            return false;
        }

        if(!trackingBraking){
            trackingBraking=true;
            trackingBrakeAt=now;
        }

        return true;
    }

    void pause(){
        if(!fault){
            quickResume=false;
            trackingBraking=false;
            visualRecovery.stop();
            mode=Mode::PAUSE;
            reason="PAUSE";
        }
    }

    void distance(float value,bool valid,uint32_t now){
        rangeAt=now;

        rangeValid=
            valid &&
            std::isfinite(value) &&
            value>=0.02f &&
            value<=4.0f;

        if(!rangeValid){
            rawRange=-1;
            startSamples=recoverSamples=farSamples=0;
            return;
        }

        rawRange=value;

        // Close readings are never discarded as outliers.
        if(value<=Cfg::STOP_M){
            startSamples=recoverSamples=0;
            return;
        }

        clearanceAt=now;
        haveClearance=true;

        if(turning){
            if(waiting && value>Cfg::RESTART_M){
                if(startSamples==0)startAt=now;
                ++startSamples;
            }else{
                startSamples=0;
            }

            if(rangeHold){
                if(recoverSamples==0)recoverAt=now;
                ++recoverSamples;
            }

            return;
        }

        bool changed=false;

        float jump=
            Cfg::RANGE_JUMP_M+
            Cfg::RANGE_RATE_MPS*
            std::min<uint32_t>(now-trustedAt,500u)/
            1000.0f;

        if(
            haveTrusted &&
            std::fabs(value-trustedRaw)>jump
        ){
            if(
                candidateCount==0 ||
                std::fabs(value-candidate)>
                    Cfg::RANGE_CANDIDATE_SPREAD_M
            ){
                candidate=value;
                candidateCount=1;
                candidateAt=now;
            }else{
                ++candidateCount;
            }

            if(
                candidateCount<2 ||
                now-candidateAt<Cfg::SENSE_MS
            ){
                startSamples=recoverSamples=farSamples=0;
                return;
            }

            changed=true;
        }

        candidateCount=0;
        trustedRaw=value;
        trustedAt=now;
        haveTrusted=true;

        if(value>=Cfg::FULL_SPEED_DISTANCE_M){
            if(farSamples==0)farAt=now;

            if(farSamples<Cfg::RANGE_SAMPLES){
                ++farSamples;
            }

            if(
                farSamples>=Cfg::RANGE_SAMPLES &&
                now-farAt>=Cfg::RANGE_CONFIRM_MS
            ){
                catchup=true;
            }
        }else{
            farSamples=0;

            if(value<=Cfg::CATCHUP_EXIT_M){
                catchup=false;
            }
        }

        if(waiting && value>Cfg::RESTART_M){
            if(startSamples==0)startAt=now;
            ++startSamples;
        }else{
            startSamples=0;
        }

        if(changed){
            stableSamples=0;
            sampleIndex=0;
            range=value;
        }

        if(stableSamples==0)stableAt=now;

        readings[sampleIndex]=value;
        sampleIndex=(sampleIndex+1)%3;
        stableSamples=std::min(stableSamples+1,3u);

        float median=value;

        if(stableSamples>=3){
            median=std::max(
                std::min(readings[0],readings[1]),
                std::min(
                    std::max(readings[0],readings[1]),
                    readings[2]
                )
            );
        }

        range=range<0?
            median:
            0.65f*range+0.35f*median;

        if(alignedReady(now)){
            alignedLocked=true;
        }

        if(reacquiring){
            if(centerSamples==0)centerAt=now;
            ++centerSamples;
        }

        if(rangeHold){
            if(recoverSamples==0)recoverAt=now;
            ++recoverSamples;
        }
    }

    void speeds(float l,float r){
        measuredL=l;
        measuredR=r;
    }

    void tick(uint32_t now,float dt){
        if(fault){
            zero();
            return;
        }

        dt=clamp(dt,0.001f,0.06f);

        if(
            mode!=Mode::FOLLOW &&
            mode!=Mode::PAUSE
        ){
            zero();
            return;
        }

        bool fresh=
            rangeValid &&
            now-rangeAt<=Cfg::RANGE_MAX_AGE_MS;

        if(fresh && rawRange<=Cfg::STOP_M){
            waiting=true;
            turnClock=false;
            startSamples=farSamples=0;
            catchup=false;
            rangeHold=false;

            zero();
            reason="DISTANCE_HOLD";
            return;
        }

        if(
            !std::isfinite(measuredL) ||
            !std::isfinite(measuredR) ||
            std::fabs(measuredL)>Cfg::MAX_PLAUSIBLE_MPS ||
            std::fabs(measuredR)>Cfg::MAX_PLAUSIBLE_MPS
        ){
            trip("ENCODER_IMPLAUSIBLE");
            return;
        }

        float vmax=Cfg::COMMISSIONING_LIMIT?
            std::min(
                Cfg::MAX_SPEED_MPS,
                Cfg::COMMISSIONING_SPEED_MPS
            ):
            Cfg::MAX_SPEED_MPS;

        float v=0,w=0;
        bool rangeGrace=false;

        const float previousTargetL=targetL;
        const float previousTargetR=targetR;

        if(mode==Mode::FOLLOW){
            float ax=std::fabs(offset);

            if(!turning && ax>Cfg::TURN_ENTER){
                turning=true;
                turnSide=offset>=0?1:-1;
                turnClock=false;
                reacquiring=false;
                centerSamples=0;
            }

            if(turning && ax<Cfg::TURN_EXIT){
                turning=false;
                turnSide=0;
                turnClock=false;
                reacquiring=true;
                centerSamples=0;
            }

            if(
                turning &&
                ax>Cfg::TURN_ENTER &&
                visualRecovery.side!=0 &&
                visualRecovery.side!=turnSide &&
                visualRecovery.side==(offset>=0?1:-1)
            ){
                turnSide=visualRecovery.side;
                turnClock=false;
            }

            if(waiting){
                if(
                    fresh &&
                    rawRange>Cfg::RESTART_M &&
                    (
                        turning ||
                        (
                            haveTrusted &&
                            now-trustedAt<=Cfg::RANGE_MAX_AGE_MS
                        )
                    ) &&
                    startSamples>=Cfg::RANGE_SAMPLES &&
                    now-startAt>=Cfg::RANGE_CONFIRM_MS
                ){
                    waiting=false;
                    startSamples=0;
                    motionAge=0;
                }else{
                    halt();
                    reason="DISTANCE_HOLD";
                    return;
                }
            }

            if(rangeHold){
                if(
                    fresh &&
                    recoverSamples>=Cfg::RANGE_SAMPLES &&
                    now-recoverAt>=Cfg::RANGE_CONFIRM_MS &&
                    windowConsistent()
                ){
                    rangeHold=false;
                    recoverSamples=0;
                }else{
                    halt();
                    reason="SENSOR_HOLD";
                    return;
                }
            }

            float e=ax<Cfg::CENTER_DEADBAND?
                0:
                std::copysign(
                    (ax-Cfg::CENTER_DEADBAND)/
                    (1-Cfg::CENTER_DEADBAND),
                    offset
                );

            w=clamp(
                Cfg::STEER_SIGN*Cfg::STEER_GAIN*e,
                -Cfg::MAX_TURN_RAD_S,
                Cfg::MAX_TURN_RAD_S
            );

            bool trustedFresh=
                haveTrusted &&
                now-trustedAt<=Cfg::RANGE_MAX_AGE_MS;

            if(turning){
                if(!turnClock){
                    turnClock=true;
                    turnAt=turnProgressAt=now;
                    turnAngle=0;
                }

                float direction=
                    Cfg::STEER_SIGN*offset>=0?
                    1.0f:
                    -1.0f;

                float yaw=
                    (measuredL-measuredR)/
                    Cfg::TRACK_WIDTH_M*
                    direction;

                if(yaw>=Cfg::TURN_MIN_YAW_RATE){
                    turnAngle+=yaw*dt;

                    if(turnAngle>=Cfg::TURN_PROGRESS_RAD){
                        turnProgressAt=now;
                        turnAngle=0;
                    }
                }else{
                    turnAngle=0;
                }

                turnAgeMs=now-turnAt;
                turnIdleMs=now-turnProgressAt;

                if(turnAgeMs>=Cfg::MAX_TURN_MS){
                    halt();
                    reason="TURN_TIMEOUT";
                    return;
                }

                if(turnIdleMs>=Cfg::TURN_NO_PROGRESS_MS){
                    halt();
                    reason="TURN_NO_PROGRESS";
                    return;
                }

                vmax=std::min(vmax,Cfg::TURN_WHEEL_CAP_MPS);

                if(!fresh){
                    if(
                        !haveClearance ||
                        now-clearanceAt>Cfg::BLIND_TURN_MS
                    ){
                        halt();
                        reason="TURN_RANGE_WAIT";
                        return;
                    }

                    v=0;

                    vmax=std::min(
                        vmax,
                        Cfg::BLIND_TURN_WHEEL_CAP_MPS
                    );

                    reason="TURN_BRIEF_NO_ECHO";
                }else{
                    v=std::min(
                        base,
                        Cfg::TURN_FORWARD_CAP_MPS
                    );

                    reason="TURN_PRIORITY";
                }
            }else if(reacquiring){
                bool acquired=
                    centerSamples>=Cfg::RANGE_SAMPLES &&
                    now-centerAt>=Cfg::RANGE_CONFIRM_MS &&
                    trustedFresh &&
                    windowConsistent();

                if(acquired){
                    reacquiring=false;
                }else{
                    if(
                        !fresh &&
                        (
                            !haveClearance ||
                            now-clearanceAt>Cfg::SENSOR_GRACE_MS
                        )
                    ){
                        holdRange();
                        return;
                    }

                    vmax=std::min(
                        vmax,
                        Cfg::TURN_WHEEL_CAP_MPS
                    );

                    v=std::min(
                        base,
                        Cfg::REACQUIRE_SPEED_MPS
                    );

                    reason="RECENTER_BLEND";
                }
            }

            if(!turning){
                turnAgeMs=turnIdleMs=0;
            }

            if(!turning && !reacquiring){
                if(
                    !fresh ||
                    !trustedFresh ||
                    candidateCount>0
                ){
                    if(
                        !haveTrusted ||
                        now-trustedAt>Cfg::SENSOR_GRACE_MS
                    ){
                        holdRange();
                        return;
                    }

                    // Keep existing demand briefly without accelerating
                    // from missing or rejected distance data.
                    v=base;
                    rangeGrace=true;
                    reason="SENSOR_GRACE";
                }else if(!alignedReady(now)){
                    halt();
                    reason="RANGE_SETTLING";
                    return;
                }else{
                    // Faster distance-to-speed profile.
                    float desiredSpeed=Cfg::FOLLOW_SPEED_MPS[0];

                    if(range<Cfg::FOLLOW_DISTANCE_M[0]){
                        // Slow smoothly inside the 50-55 cm band
                        // if already following.
                        desiredSpeed*=smooth(
                            (range-Cfg::STOP_M)/
                            (Cfg::RESTART_M-Cfg::STOP_M)
                        );
                    }else{
                        for(
                            unsigned i=1;
                            i<Cfg::FOLLOW_POINT_COUNT;
                            ++i
                        ){
                            if(range>=Cfg::FOLLOW_DISTANCE_M[i]){
                                desiredSpeed=Cfg::FOLLOW_SPEED_MPS[i];
                                continue;
                            }

                            float fraction=
                                (range-Cfg::FOLLOW_DISTANCE_M[i-1])/
                                (
                                    Cfg::FOLLOW_DISTANCE_M[i]-
                                    Cfg::FOLLOW_DISTANCE_M[i-1]
                                );

                            desiredSpeed=
                                Cfg::FOLLOW_SPEED_MPS[i-1]+
                                (
                                    Cfg::FOLLOW_SPEED_MPS[i]-
                                    Cfg::FOLLOW_SPEED_MPS[i-1]
                                )*smooth(fraction);

                            break;
                        }
                    }

                    v=std::min(
                        vmax,
                        catchup?vmax:desiredSpeed
                    );

                    // Reduce forward speed as steering effort grows.
                    v*=1.0f-0.45f*clamp(
                        ax/Cfg::TURN_ENTER,
                        0,
                        1
                    );

                    reason=catchup?
                        "FAR_CATCHUP":
                        "FOLLOW";
                }
            }

            // Retain the existing clearance-based speed limiter.
            float usable=-1;

            if(fresh)usable=rawRange;

            if(!turning && !reacquiring && haveTrusted){
                float age=(now-trustedAt)/1000.0f;

                float conservative=
                    std::min(trustedRaw,range)-
                    std::max(
                        base,
                        std::max(measuredL,measuredR)
                    )*age;

                usable=usable<0?
                    conservative:
                    std::min(usable,conservative);
            }

            if(usable>=0){
                float a=Cfg::BRAKE_MPS2;
                float t=Cfg::REACTION_S;

                float clearance=std::max(
                    0.0f,
                    usable-Cfg::STOP_M
                );

                float safe=
                    -a*t+
                    std::sqrt(a*a*t*t+2*a*clearance);

                vmax=std::min(
                    vmax,
                    std::max(0.0f,safe)
                );
            }

            if(trackingBraking){
                if(
                    now-trackingBrakeAt>=
                    Cfg::TRACKING_BRAKE_MS
                ){
                    halt();
                    reason="TRACKING_HOLD";
                    return;
                }

                v=w=0;
                reason="TRACKING_BRAKE";
            }
        }

        base=jerkStep(
            base,
            v,
            linearAcceleration,
            Cfg::ACCEL_MPS2,
            Cfg::DECEL_MPS2,
            Cfg::LINEAR_JERK,
            dt
        );

        if(w==0 || w*omega<0){
            omega=approach(
                omega,
                0,
                Cfg::CENTER_YAW_DECEL*dt
            );

            yawAcceleration=0;
        }else{
            omega=jerkStep(
                omega,
                w,
                yawAcceleration,
                Cfg::TURN_RATE_CHANGE,
                Cfg::TURN_RATE_CHANGE,
                Cfg::YAW_JERK,
                dt
            );
        }

        float half=omega*Cfg::TRACK_WIDTH_M*0.5f;

        // Small corrections keep both wheel references positive.
        if(!turning){
            half=clamp(
                half,
                -base*Cfg::ARC_MAX_DIFF_FRACTION,
                base*Cfg::ARC_MAX_DIFF_FRACTION
            );
        }

        float desiredL=std::max(0.0f,base+half);
        float desiredR=std::max(0.0f,base-half);
        float largest=std::max(desiredL,desiredR);
        float allowed=vmax;

        if(mode==Mode::FOLLOW && largest>0){
            motionAge=std::min(
                motionAge+dt,
                Cfg::STARTUP_SECONDS
            );

            float rampSeconds=turning?
                Cfg::TURN_STARTUP_SECONDS:
                Cfg::STARTUP_SECONDS;

            allowed*=smooth(motionAge/rampSeconds);
        }

        if(largest>allowed && largest>0){
            desiredL*=allowed/largest;
            desiredR*=allowed/largest;
        }

        if(rangeGrace || trackingBraking){
            desiredL=std::min(desiredL,previousTargetL);
            desiredR=std::min(desiredR,previousTargetR);
        }

        targetL=approach(
            targetL,
            desiredL,
            (
                desiredL<targetL?
                Cfg::DECEL_MPS2:
                Cfg::ACCEL_MPS2
            )*dt
        );

        targetR=approach(
            targetR,
            desiredR,
            (
                desiredR<targetR?
                Cfg::DECEL_MPS2:
                Cfg::ACCEL_MPS2
            )*dt
        );

        targetL=std::min(targetL,vmax);
        targetR=std::min(targetR,vmax);

        float feedback=
            0.35f+
            0.65f*smooth(motionAge/Cfg::STARTUP_SECONDS);

        pwmL=left.step(
            targetL,
            measuredL,
            dt,
            Cfg::FF_STATIC_L,
            Cfg::FF_PER_MPS_L,
            Cfg::KP_L,
            Cfg::KI_L,
            feedback
        );

        pwmR=right.step(
            targetR,
            measuredR,
            dt,
            Cfg::FF_STATIC_R,
            Cfg::FF_PER_MPS_R,
            Cfg::KP_R,
            Cfg::KI_R,
            feedback
        );

        if(!assist(now,dt))return;

        if(
            checkWheel(
                targetL,measuredL,pwmL,dt,
                stallL,wrongL
            ) ||
            checkWheel(
                targetR,measuredR,pwmR,dt,
                stallR,wrongR
            )
        ){
            return;
        }
    }

private:
    float readings[3]={0,0,0};

    unsigned sampleIndex=0;
    unsigned startSamples=0,candidateCount=0;
    unsigned recoverSamples=0,centerSamples=0;

    float trustedRaw=-1,candidate=0;
    float motionAge=0,savedMotionAge=0;
    float linearAcceleration=0,yawAcceleration=0;
    float steerPosition=0;
    float stallL=0,stallR=0,wrongL=0,wrongR=0;

    bool steerNeutral=true;
    int turnSide=0;

    VisualTurnRecovery visualRecovery;

    uint32_t startAt=0,trustedAt=0,candidateAt=0;
    uint32_t recoverAt=0,centerAt=0,clearanceAt=0;
    uint32_t turnAt=0,steerAt=0,stoppedAt=0;

    bool haveTrusted=false,haveClearance=false;
    bool turnClock=false,reacquiring=false;
    bool alignedLocked=false,rangeHold=false;
    bool quickResume=false,steerReady=false;
    bool catchup=false;

    unsigned farSamples=0;
    uint32_t farAt=0;

    bool boostUsedL=false,boostUsedR=false;
    unsigned boostMask=0;

    float boostRunMs=0;
    float boostRecoveryL=0,boostRecoveryR=0;
    float boostPowerL=0,boostPowerR=0;
    float turnAngle=0;

    int boostDirection=0;

    bool trackingBraking=false;

    uint32_t trackingBrakeAt=0,turnProgressAt=0;

    void halt(){
        visualRecovery.stop();

        pwmL=pwmR=0;
        targetL=targetR=base=omega=0;
        linearAcceleration=yawAcceleration=0;

        left.reset();
        right.reset();

        stallL=stallR=wrongL=wrongR=0;

        boostMask=0;
        boostWaitL=boostWaitR=boostRunMs=
            boostRecoveryL=boostRecoveryR=0;

        assistState="IDLE";
    }

    bool turnNudge(uint32_t now){
        bool fresh=
            rangeValid &&
            now-rangeAt<=Cfg::RANGE_MAX_AGE_MS;

        bool normal=
            std::strcmp(reason,"TURN_PRIORITY")==0 ||
            std::strcmp(reason,"FOLLOW")==0 ||
            std::strcmp(reason,"FAR_CATCHUP")==0 ||
            std::strcmp(reason,"RECENTER_BLEND")==0;

        bool allowed=
            Cfg::BOOST_ENABLED &&
            mode==Mode::FOLLOW &&
            !waiting &&
            !rangeHold &&
            !trackingBraking &&
            fresh &&
            rawRange>=Cfg::BOOST_CLEARANCE_M &&
            normal &&
            !boostMask;

        bool rotating=
            (
                targetL>=.08f &&
                measuredL>=.06f &&
                pwmL>=Cfg::BOOST_MIN_PWM
            ) ||
            (
                targetR>=.08f &&
                measuredR>=.06f &&
                pwmR>=Cfg::BOOST_MIN_PWM
            );

        const char* result=visualRecovery.apply(
            now,
            allowed,
            rotating,
            turning,
            pwmL,
            pwmR
        );

        if(!result)return false;

        const char* state=visualRecovery.status;

        if(
            std::strcmp(
                result,
                "TURN_NUDGE_NO_PROGRESS"
            )==0
        ){
            halt();
        }

        boostMask=0;
        boostWaitL=boostWaitR=0;

        reason=result;
        assistState=state;

        return true;
    }

    bool assist(uint32_t now,float dt){
        if(turnNudge(now))return !fault;

        bool recovered=false;

        const bool fresh=
            rangeValid &&
            now-rangeAt<=Cfg::RANGE_MAX_AGE_MS;

        const bool normal=
            std::strcmp(reason,"FOLLOW")==0 ||
            std::strcmp(reason,"FAR_CATCHUP")==0 ||
            std::strcmp(reason,"TURN_PRIORITY")==0;

        const bool room=
            fresh &&
            rawRange>=Cfg::BOOST_CLEARANCE_M &&
            (
                turning ||
                (
                    haveTrusted &&
                    now-trustedAt<=Cfg::RANGE_MAX_AGE_MS &&
                    trustedRaw>=Cfg::BOOST_CLEARANCE_M &&
                    range>=Cfg::BOOST_CLEARANCE_M
                )
            );

        const bool allowed=
            Cfg::BOOST_ENABLED &&
            mode==Mode::FOLLOW &&
            !waiting &&
            !rangeHold &&
            !reacquiring &&
            !trackingBraking &&
            normal &&
            room;

        const int direction=
            offset>Cfg::CENTER_DEADBAND?
            1:
            (
                offset< -Cfg::CENTER_DEADBAND?
                -1:
                0
            );

        if(boostMask){
            if(!allowed || direction!=boostDirection){
                boostMask=0;
                boostWaitL=boostWaitR=boostRunMs=0;
                pwmL=pwmR=0;

                left.reset();
                right.reset();

                assistState="CANCELLED";
                return true;
            }

            if(
                (boostMask&1) &&
                wheelResponding(targetL,measuredL)
            ){
                boostMask&=~1u;
            }

            if(
                (boostMask&2) &&
                wheelResponding(targetR,measuredR)
            ){
                boostMask&=~2u;
            }

            if(!boostMask){
                boostRunMs=0;
                reason="BREAKAWAY_RECOVERED";
                assistState="RECOVERED";
                recovered=true;
            }else{
                boostRunMs+=dt*1000.0f;

                if(boostRunMs>=Cfg::BOOST_DURATION_MS){
                    trip("BREAKAWAY_FAILED");
                    assistState="FAILED";
                    return false;
                }
            }
        }

        rearmWheel(
            targetL,measuredL,dt,
            boostRecoveryL,boostUsedL
        );

        rearmWheel(
            targetR,measuredR,dt,
            boostRecoveryR,boostUsedR
        );

        if(!boostMask){
            bool eligibleL=
                allowed &&
                boostEligible(targetL,measuredL,pwmL) &&
                !boostUsedL;

            bool eligibleR=
                allowed &&
                boostEligible(targetR,measuredR,pwmR) &&
                !boostUsedR;

            boostWaitL=eligibleL?
                boostWaitL+dt*1000.0f:
                0;

            boostWaitR=eligibleR?
                boostWaitR+dt*1000.0f:
                0;

            if(
                eligibleL &&
                boostWaitL>=Cfg::BOOST_DETECT_MS
            ){
                boostMask|=1;
                boostUsedL=true;
            }

            if(
                eligibleR &&
                boostWaitR>=Cfg::BOOST_DETECT_MS
            ){
                boostMask|=2;
                boostUsedR=true;
            }

            if(boostMask){
                boostPowerL=std::min(
                    float(Cfg::BOOST_CEILING_PWM),
                    std::max(
                        float(Cfg::BOOST_PWM),
                        float(pwmL+Cfg::BOOST_EXTRA_PWM)
                    )
                );

                boostPowerR=std::min(
                    float(Cfg::BOOST_CEILING_PWM),
                    std::max(
                        float(Cfg::BOOST_PWM),
                        float(pwmR+Cfg::BOOST_EXTRA_PWM)
                    )
                );

                boostRunMs=0;
                boostRecoveryL=boostRecoveryR=0;
                boostDirection=direction;
            }else if(recovered){
                assistState="RECOVERED";
            }else if(!Cfg::BOOST_ENABLED){
                assistState="DISABLED";
            }else if(!normal || trackingBraking){
                assistState="CONTROL_HOLD";
            }else if(!room){
                assistState="CLEARANCE";
            }else if(eligibleL || eligibleR){
                assistState=
                    eligibleL && eligibleR?
                    "WAIT_BOTH":
                    (eligibleL?"WAIT_L":"WAIT_R");
            }else if(boostUsedL || boostUsedR){
                assistState="COOLDOWN";
            }else{
                assistState=
                    std::strcmp(
                        visualRecovery.status,
                        "IDLE"
                    )?
                    visualRecovery.status:
                    "SPEED_OR_DRIVE";
            }
        }

        if(boostMask){
            float rise=smooth(
                boostRunMs/float(Cfg::BOOST_RISE_MS)
            );

            if(boostMask&1){
                pwmL=std::max(
                    pwmL,
                    int(boostPowerL*rise+0.5f)
                );
            }

            if(boostMask&2){
                pwmR=std::max(
                    pwmR,
                    int(boostPowerR*rise+0.5f)
                );
            }

            // Preserve turn direction and zero-target wheels.
            if(targetL>targetR+0.01f){
                pwmR=std::min(pwmR,pwmL);
            }

            if(targetR>targetL+0.01f){
                pwmL=std::min(pwmL,pwmR);
            }

            if(targetL<0.008f)pwmL=0;
            if(targetR<0.008f)pwmR=0;

            pwmL=std::min(pwmL,Cfg::MAX_PWM);
            pwmR=std::min(pwmR,Cfg::MAX_PWM);

            left.pwm=float(pwmL);
            right.pwm=float(pwmR);

            reason="BREAKAWAY_BOOST";

            assistState=
                boostMask==3?
                "ACTIVE_BOTH":
                (boostMask==1?"ACTIVE_L":"ACTIVE_R");
        }

        return true;
    }

    static bool boostEligible(
        float target,
        float speed,
        int pwm
    ){
        return
            target>=Cfg::BOOST_MIN_TARGET_MPS &&
            target<=Cfg::BOOST_MAX_TARGET_MPS &&
            speed>=-0.005f &&
            speed<Cfg::BOOST_STILL_MPS &&
            pwm>=Cfg::BOOST_MIN_PWM &&
            pwm<Cfg::BOOST_CEILING_PWM;
    }

    void rearmWheel(
        float target,
        float speed,
        float dt,
        float& elapsed,
        bool& used
    ){
        if(
            mode==Mode::FOLLOW &&
            target>=Cfg::BOOST_MIN_TARGET_MPS &&
            wheelResponding(target,speed)
        ){
            elapsed+=dt*1000.0f;

            if(elapsed>=Cfg::BOOST_REARM_MS){
                used=false;
            }
        }else{
            elapsed=0;
        }
    }

    static bool wheelResponding(float target,float speed){
        return
            target<0.03f ||
            speed>=std::min(
                Cfg::BOOST_MOVING_MPS,
                target*0.5f
            );
    }

    void holdRange(){
        if(!rangeHold){
            rangeHold=true;
            recoverSamples=0;
        }

        halt();
        reason="SENSOR_HOLD";
    }

    void resetAligned(){
        stableSamples=0;
        sampleIndex=0;
        range=-1;
        leaderSpeed=0;
        alignedLocked=false;
        farSamples=0;
        catchup=false;
    }

    bool alignedReady(uint32_t now)const{
        if(alignedLocked)return true;

        if(
            stableSamples<Cfg::RANGE_SAMPLES ||
            now-stableAt<Cfg::RANGE_CONFIRM_MS
        ){
            return false;
        }

        return windowConsistent();
    }

    bool windowConsistent()const{
        if(stableSamples<3)return false;

        float lo=std::min(
            readings[0],
            std::min(readings[1],readings[2])
        );

        float hi=std::max(
            readings[0],
            std::max(readings[1],readings[2])
        );

        return hi-lo<=0.35f;
    }

    static float jerkStep(
        float value,
        float goal,
        float& acceleration,
        float up,
        float down,
        float jerk,
        float dt
    ){
        float error=goal-value;

        if(acceleration*error<0){
            acceleration=0;
        }

        float desired=clamp(
            error/dt,
            -down,
            up
        );

        acceleration=approach(
            acceleration,
            desired,
            jerk*dt
        );

        float next=value+acceleration*dt;

        if(error*(goal-next)<=0){
            acceleration=0;
            return goal;
        }

        return next;
    }

    bool checkWheel(
        float target,
        float speed,
        int pwm,
        float dt,
        float& stalled,
        float& wrong
    ){
        stalled=
            (
                target>Cfg::STALL_TARGET_MPS &&
                pwm>=Cfg::STALL_PWM &&
                speed<Cfg::STALL_MEASURED_MPS
            )?
            stalled+dt:
            0;

        wrong=
            (
                target>0.04f &&
                speed< -0.04f
            )?
            wrong+dt:
            0;

        if(wrong*1000>=Cfg::WRONG_DIRECTION_MS){
            trip("ENCODER_DIRECTION");
            return true;
        }

        if(stalled*1000>=Cfg::STALL_MS){
            trip("STALL_OR_ENCODER_LOSS");
            return true;
        }

        return false;
    }
};

}
