#ifndef TMV3_AUTO_H
#define TMV3_AUTO_H
/* C99, one state per AUTO 30 s recording. No HAL, serial or motor writes.
   Start once, give one record per V packet, then finish after a clean END.
   Never call from the control interrupt. A cancelled run must be discarded. */
#include "tinyml_h755.h"

typedef struct {
    TM_Window w;
    float score[10][4], mean[4];
    uint32_t last_pi, last_vib, last_i, rows;
    unsigned count, valid, state; /* 0 idle, 1 collecting, 2 complete, 3 invalid */
    uint8_t cls[10], label;
} TMV3_Run;

static const uint16_t tmv3_start[10] = {2000,4000,8000,10000,14000,16000,20000,22000,26000,28000};
static const unsigned tmv3_ref[10] = {30,30,60,60,90,90,60,60,30,30};

static inline void TMV3_Begin(TMV3_Run *r) {
    static const TMV3_Run zero = {0};
    unsigned i;
    *r=zero;
    for(i=0;i<10;i++) r->cls[i]=TM_INVALID;
    r->state=1u; r->label=TM_INVALID;
    TM_Begin(&r->w,tmv3_ref[0]);
}
static inline void TMV3_Abort(TMV3_Run *r) {
    r->label=TM_INVALID; r->state=3u;
}
static inline void TMV3_CloseWindow(TMV3_Run *r) {
    const unsigned i=r->count;
    if(i>=10u || r->state!=1u) { TMV3_Abort(r); return; }
    r->cls[i]=TM_End(&r->w,r->score[i]);
    if(r->cls[i]==TM_INVALID) { TMV3_Abort(r); return; }
    ++r->count;
    if(r->count<10u) TM_Begin(&r->w,tmv3_ref[r->count]);
}
/* Keep integer scaling identical to Vib_Line + thu_rung_PI_30s. */
static inline void TMV3_Record(TMV3_Run *r, uint32_t ms,
    long ref10, long rpm10, long pwm10, uint32_t vib_ms,
    int x,int y,int z,uint32_t i_ms,long ma) {
    unsigned fresh;
    if(r->state!=1u) return;
    if(ms>30050u || (r->rows==0u && ms>50u) ||
       (r->rows && (ms<=r->last_pi || vib_ms<=r->last_vib || i_ms<r->last_i))) {
        TMV3_Abort(r); return;
    }
    fresh=(i_ms!=0u && i_ms!=r->last_i);
    r->last_i=i_ms; r->last_vib=vib_ms; r->last_pi=ms; ++r->rows;
    while(r->count<10u && ms>=(uint32_t)tmv3_start[r->count]+2000u) {
        TMV3_CloseWindow(r);
        if(r->state!=1u) return;
    }
    if(r->count>=10u || ms<tmv3_start[r->count]) return;
    if(ref10!=(long)tmv3_ref[r->count]*10L) {TMV3_Abort(r);return;}
    TM_Add(&r->w,ms-tmv3_start[r->count],tmv3_ref[r->count],
           (float)x*0.0039f,(float)y*0.0039f,(float)z*0.0039f,
           (float)rpm10/10.0f,(float)pwm10/10.0f,fresh,(float)ma);
    if(r->w.bad) TMV3_Abort(r);
}
static inline uint8_t TMV3_Finish(TMV3_Run *r) {
    unsigned i;
    if(r->state==2u) return r->label;
    if(r->state!=1u || r->rows<2700u || r->last_pi<29950u || r->count<9u) {
        TMV3_Abort(r); return TM_INVALID;
    }
    if(r->count==9u) TMV3_CloseWindow(r);
    if(r->state!=1u || r->count!=10u) {TMV3_Abort(r);return TM_INVALID;}
    r->label=TM_RunLabel((const float (*)[4])r->score,r->mean);
    if(r->label==TM_INVALID) {TMV3_Abort(r);return TM_INVALID;}
    for(i=0;i<10;i++) if(r->cls[i]==r->label) ++r->valid;
    r->state=2u;
    return r->label;
}
#endif
