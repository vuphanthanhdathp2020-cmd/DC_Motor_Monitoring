#ifndef TMV3_KIEM_TRA_H
#define TMV3_KIEM_TRA_H
/* Include only in CM7 main.c. Run once before entering the main loop.
   No wait, peripheral calls or output changes. Arrays are stored in Flash. */
#include "tmv3_auto.h"
#include "tmv3_du_lieu.h"
#include <stddef.h>

/* Keil Watch. 0 pending, 1 PASS, 2 self-test failed, 3 replay mismatch. */
volatile unsigned ai_ok = 0u;
volatile unsigned ai_nhan[2] = {255u,255u};
volatile unsigned ai_dong_y[2] = {0u,0u};
volatile float ai_diem[2] = {0.0f,0.0f};
volatile unsigned ai_tu_kiem_tra = 0u;

static unsigned TMV3_Replay(unsigned n,const TMV3_Row *rows,size_t len,float expected) {
    static TMV3_Run r;
    size_t i;
    TMV3_Begin(&r);
    for(i=0;i<len;i++) {
        const TMV3_Row *s=&rows[i];
        TMV3_Record(&r,s->ms,s->ref10,s->rpm10,s->pwm10,s->vib_ms,
                    s->x,s->y,s->z,s->i_ms,s->ma);
    }
    ai_nhan[n]=TMV3_Finish(&r);
    ai_dong_y[n]=r.valid;
    ai_diem[n]=100.0f*r.mean[TM_IMBALANCE];
    /* Check the reported label, agreement and score only after inference. */
    return r.label==TM_IMBALANCE && r.valid==10u && fabsf(ai_diem[n]-expected)<0.10f;
}
static void TMV3_KiemTra(void) {
    unsigned first,second;
    ai_ok=0u;
    ai_tu_kiem_tra=TM_SelfTest();
    first=TMV3_Replay(0u,tmv3_data_0,sizeof(tmv3_data_0)/sizeof(tmv3_data_0[0]),82.55f);
    second=TMV3_Replay(1u,tmv3_data_1,sizeof(tmv3_data_1)/sizeof(tmv3_data_1[0]),87.92f);
    ai_ok=!ai_tu_kiem_tra ? 2u : ((first && second)?1u:3u);
}
#endif
