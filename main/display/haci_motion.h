#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>

namespace haci {
enum class Face { normal,left,right,happy,dizzy,angry,surprised,pain,curious,afraid };
inline std::atomic<Face> current{Face::normal};

// Boot reference is the user's upright, flat, stationary placement.
// Learn either raw Z sign only if no valid saved calibration exists.
// Versioned, fixed-size NVS record. NVS supplies storage CRC/integrity.
struct CalibrationRecord {
    uint32_t magic=0x48414349u; // HACI
    uint32_t version=1;
    float scale=1;
    float basis[3][3]={{1,0,0},{0,1,0},{0,0,1}};
    float bias[3]={};
    bool valid() const {
        if(magic!=0x48414349u || version!=1 || !std::isfinite(scale) ||
           scale<.75f || scale>1.30f) return false;
        for(int i=0;i<3;++i) {
            if(!std::isfinite(bias[i]) || std::fabs(bias[i])>20.f)return false;
            for(int j=0;j<3;++j)if(!std::isfinite(basis[i][j]))return false;
        }
        for(int i=0;i<3;++i)for(int j=0;j<3;++j) {
            float dot=0;for(int k=0;k<3;++k)dot+=basis[i][k]*basis[j][k];
            if(std::fabs(dot-(i==j?1.f:0.f))>.03f)return false;
        }
        const float det=
            basis[0][0]*(basis[1][1]*basis[2][2]-basis[1][2]*basis[2][1])-
            basis[0][1]*(basis[1][0]*basis[2][2]-basis[1][2]*basis[2][0])+
            basis[0][2]*(basis[1][0]*basis[2][1]-basis[1][1]*basis[2][0]);
        return det>.97f && std::fabs(basis[2][2])>.83f;
    }
};
static_assert(sizeof(CalibrationRecord)==60, "Unexpected calibration record layout");

struct Calibration {
    bool ready=false;
    int n=0, rejected=0, noisy=0;
    int64_t since=0,last=-1;
    float sum[6]={}, bias[3]={};
    float basis[3][3]={{1,0,0},{0,1,0},{0,0,1}};
    float scale=1;
    void reset() { n=rejected=noisy=0; since=0; last=-1; for(auto& x:sum)x=0; }
    void reject() {
        // Ignore an isolated corrupt or noisy sample; sustained motion restarts.
        ++noisy;
        if(++rejected>=3 || (n>=10 && noisy*3>n)) reset();
    }
    bool observe(float a,float b,float c,float u,float v,float w,int64_t now) {
        if(ready) return false;
        const float norm=std::sqrt(a*a+b*b+c*c);
        const float gyro=std::sqrt(u*u+v*v+w*w);
        if(n && now-last>200) reset();
        if(std::fabs(c)<.75f || std::fabs(a)>.30f || std::fabs(b)>.30f ||
           norm<.75f || norm>1.30f || gyro>18.f) {reject();return false;}
        // Never mix the two sides of the board into one calibration.
        if(n && c*sum[2]<0) reset();
        if(n && (std::fabs(a-sum[0]/n)>.10f ||
                 std::fabs(b-sum[1]/n)>.10f ||
                 std::fabs(c-sum[2]/n)>.10f)) {
            reject();return false;
        }
        if(!n) since=now;
        last=now; rejected=0;
        const float values[]={a,b,c,u,v,w};
        for(int i=0;i<6;++i)sum[i]+=values[i];
        ++n;
        if(n<30 || now-since<1200)return false;
        for(auto& x:sum)x/=n;
        scale=std::sqrt(sum[0]*sum[0]+sum[1]*sum[1]+sum[2]*sum[2]);
        for(int i=0;i<3;++i){basis[2][i]=sum[i]/scale;bias[i]=sum[i+3];}
        // Project original +X onto calibrated horizontal plane.
        const float xz=basis[2][0];
        const float len=std::sqrt(1.f-xz*xz);
        for(int i=0;i<3;++i)basis[0][i]=((i==0?1.f:0.f)-xz*basis[2][i])/len;
        basis[1][0]=basis[2][1]*basis[0][2]-basis[2][2]*basis[0][1];
        basis[1][1]=basis[2][2]*basis[0][0]-basis[2][0]*basis[0][2];
        basis[1][2]=basis[2][0]*basis[0][1]-basis[2][1]*basis[0][0];
        ready=true;return true;
    }
    CalibrationRecord record() const {
        CalibrationRecord r; r.scale=scale;
        for(int i=0;i<3;++i) {
            r.bias[i]=bias[i];
            for(int j=0;j<3;++j)r.basis[i][j]=basis[i][j];
        }
        return r;
    }
    bool restore(const CalibrationRecord& r) {
        if(!r.valid())return false;
        reset();scale=r.scale;
        for(int i=0;i<3;++i) {
            bias[i]=r.bias[i];
            for(int j=0;j<3;++j)basis[i][j]=r.basis[i][j];
        }
        ready=true;return true;
    }
    void correct(float& a,float& b,float& c,float& u,float& v,float& w) const {
        if(!ready)return;
        const float acc[]={a,b,c}, gyr[]={u-bias[0],v-bias[1],w-bias[2]};
        float out[6]={};
        for(int i=0;i<3;++i)for(int j=0;j<3;++j) {
            out[i]+=basis[i][j]*acc[j]/scale;
            out[i+3]+=basis[i][j]*gyr[j];
        }
        a=out[0];b=out[1];c=out[2];u=out[3];v=out[4];w=out[5];
    }
};

struct Motion {
    static constexpr int direction = 1; // +Z when robot is upright
    static constexpr int64_t gaze_ms = 1000, happy_ms = 2500,
        surprise_ms = 2000, dizzy_ms = 3000, invert_ms = 1000,
        pain_ms = 2000, curious_ms = 2000, fear_ms = 2500;
    // Positive X is mapped to left gaze; adjust only if mounting test reverses it.
    static constexpr int tilt_direction=1;
    int64_t fall_time=0,lift_time=0,tilt_time=0,tilt_recent_until=0,roll_guard_until=0;
    Face tilt_candidate=Face::normal;
    bool falling=false, lift_latched=false;
    float px=0, py=0, pz=1, yaw=0;
    int64_t last=-1, warm_until=0, invert_time=0, upright_time=0;
    int64_t turn_time=0, turn_until=0, reaction_until=0, pulse_at=-10000;
    int beats=0, strong=0;
    bool inverted=false;
    Face turn=Face::normal, candidate=Face::normal, reaction=Face::normal;

    static bool valid_raw(int16_t a,int16_t b,int16_t c,int16_t u,int16_t v,int16_t w) {
        const int16_t values[]={a,b,c,u,v,w};
        int ff=0, zeros=0;
        for(auto x:values){ if(x==-1) ++ff; if(x==0) ++zeros; }
        return ff<2 && zeros<6;
    }

    Face visible(int64_t now) const {
        if(now<reaction_until && reaction==Face::afraid) return reaction;
        if(inverted) return Face::angry;
        if(now<reaction_until) return reaction;
        if(now<turn_until) return turn;
        return Face::normal;
    }
    void reset_candidates() {
        invert_time=upright_time=turn_time=0;
        candidate=Face::normal; yaw=0; beats=strong=0; pulse_at=-10000;
        fall_time=lift_time=tilt_time=tilt_recent_until=roll_guard_until=0; tilt_candidate=Face::normal;
        falling=lift_latched=false;
    }
    Face missing(int64_t now) {
        if(last>=0 && now-last>250) reset_candidates();
        if(last>=0 && now-last>700) inverted=false;
        return visible(now);
    }
    Face step(float a,float b,float c,float u,float v,float w,int64_t now) {
        if(!std::isfinite(a)||!std::isfinite(b)||!std::isfinite(c)||
           !std::isfinite(u)||!std::isfinite(v)||!std::isfinite(w)) return missing(now);
        if(last<0 || now-last>250) {
            missing(now);
            reset_candidates();
            px=a; py=b; pz=c; last=now; warm_until=now+250;
            return visible(now);
        }
        const int64_t elapsed=now-last;
        const int64_t dt=elapsed>50?50:(elapsed>0?elapsed:0);
        last=now;
        const float change=std::sqrt((a-px)*(a-px)+(b-py)*(b-py)+(c-pz)*(c-pz));
        px=a; py=b; pz=c;
        const float tilt=std::sqrt(u*u+v*v);
        const float norm=std::sqrt(a*a+b*b+c*c);
        if(now<warm_until) return visible(now);

        // Low-G needs consecutive valid readings, not a single I2C glitch.
        // Interruptions break the free-fall/lift confirmation.
        if(elapsed>60){fall_time=lift_time=0;}
        if(norm<.32f) {
            fall_time+=dt;
            if(fall_time>=75 && !falling) {
                reaction=Face::afraid;reaction_until=now+fear_ms;
                falling=true;beats=strong=0;turn_until=0;
            }
            return visible(now);
        }
        fall_time=0;
        if(falling) {
            falling=false;reaction_until=now+fear_ms;
            return visible(now);
        }
        if(now<reaction_until && reaction==Face::afraid) return visible(now);

        // Require a quiet, sustained upside-down gravity vector, not a shock.
        const bool upside=c<-.75f && norm>.72f && norm<1.35f && tilt<55.f;
        if(upside) invert_time+=dt; else invert_time=0;
        if(invert_time>=invert_ms && !inverted) {
            inverted=true; reaction_until=turn_until=0; beats=strong=0;
            candidate=Face::normal; turn_time=0; yaw=0;
        }
        if(inverted) {
            if(c>.45f && norm>.72f && norm<1.35f && tilt<80.f) upright_time+=dt;
            else upright_time=0;
            if(upright_time>=250) {
                inverted=false; reset_candidates(); warm_until=now+200;
            }
            return visible(now);
        }
        if(upside) {
            candidate=Face::normal; turn_time=0; yaw=0;
            beats=strong=0; pulse_at=-10000;
            // Do not show a shock while waiting for inversion confirmation.
            turn_until=reaction_until=0; roll_guard_until=now+300;
            return visible(now);
        }

        // During a roll, gravity sweeps across axes. This is not a collision.
        // Also ignore the settling edge for 300 ms after a roll.
        if(c<.45f || (tilt>70.f && (c<.90f || (norm>.75f && norm<1.30f)))) {
            roll_guard_until=now+300;
            reaction_until=turn_until=0;beats=strong=0; pulse_at=-10000;
            turn_time=lift_time=0; candidate=Face::normal; yaw=0;
            return visible(now);
        }
        if(now<roll_guard_until)return visible(now);

        // Static lean is measured from the calibrated horizontal X axis.
        const bool leaning=norm>.85f && norm<1.15f && c>.35f &&
            std::fabs(a)>.35f && std::fabs(a)>std::fabs(b)*1.25f && tilt<65.f;
        if(leaning || (tilt>35.f && norm>.85f && norm<1.15f)) tilt_recent_until=now+250;
        if(leaning) {
            const Face wanted=a*tilt_direction>0?Face::left:Face::right;
            if(tilt_candidate!=wanted){tilt_candidate=wanted;tilt_time=0;}
            else tilt_time+=dt;
            if(tilt_time>=200) {
                turn=wanted;turn_until=now+gaze_ms;
                beats=strong=0;pulse_at=-10000;
            }
        } else {tilt_candidate=Face::normal;tilt_time=0;}

        // A gentle upward acceleration while upright; not absolute height.
        const bool lifting=c>1.12f && c<1.48f && std::fabs(a)<.20f &&
            std::fabs(b)<.20f && tilt<35.f && std::fabs(w)<35.f;
        if(lifting) {
            lift_time+=dt;
            if(lift_time>=100 && !lift_latched) {
                if(now>=reaction_until || reaction==Face::pain || reaction==Face::curious) {
                    reaction=Face::curious;reaction_until=now+curious_ms;
                }
                beats=strong=0;pulse_at=-10000;lift_latched=true;
            }
            return visible(now);
        }
        if(lift_latched) {
            if(norm>.9f && norm<1.1f && change<.07f) lift_latched=false;
            else return visible(now);
        }
        lift_time=0;

        // Pure yaw moves the gaze; it is not counted as a shake.
        yaw+=float(dt)/(float(dt)+50.f)*(w*direction-yaw);
        Face desired=Face::normal;
        if(c>.35f && tilt<100.f) {
            if(yaw>35.f) desired=Face::left;
            else if(yaw< -35.f) desired=Face::right;
        }
        if(desired!=Face::normal) {
            if(candidate!=desired){candidate=desired;turn_time=0;}
            else turn_time+=dt;
            if(turn_time>=75){turn=desired;turn_until=now+gaze_ms;}
        } else {candidate=Face::normal;turn_time=0;}

        // Delay a single mild knock to distinguish it from a shake train.
        if(now-pulse_at>550 && beats>0) {
            if(beats==1 && strong==0 && !leaning && change<.08f &&
               (now>=reaction_until || reaction==Face::pain)) {
                reaction=Face::pain;reaction_until=now+pain_ms;
            }
            beats=strong=0;
        }
        if(elapsed>60) return visible(now);
        const bool hit=change>.55f || (tilt>180.f && change>.25f);
        const bool pulse=change>.17f || (tilt>85.f && change>.10f);
        // A normal tilt rotates gravity but does not generate a shock.
        if(!hit && now<tilt_recent_until)return visible(now);
        if(c>-.55f && pulse && now-pulse_at>=140) {
            pulse_at=now; ++beats; if(hit) ++strong;
            if(strong>=3) {
                reaction=Face::dizzy; reaction_until=now+dizzy_ms; beats=strong=0;
            } else if(now>=reaction_until || reaction!=Face::dizzy) {
                if(hit) {reaction=Face::surprised; reaction_until=now+surprise_ms;}
                else if(beats>=3 && strong==0 &&
                        (now>=reaction_until || reaction==Face::happy || reaction==Face::pain || reaction==Face::curious)) {
                    reaction=Face::happy; reaction_until=now+happy_ms; beats=0;
                }
            }
        }
        return visible(now);
    }
};
}
