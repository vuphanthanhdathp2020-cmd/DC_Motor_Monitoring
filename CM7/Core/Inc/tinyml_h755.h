#ifndef TINYML_H755_V3_H
#define TINYML_H755_V3_H
#define TM_V4_RANGE_30_90 1
/* H755 MANUAL V4 experimental. Integer SET 30..90 RPM.
   Keep V3 tm_params.h. Piecewise linear interpolation of transformed
   feature means and standard deviations between 30, 60 and 90 RPM.
   No extrapolation. This classifier is not a motor protection function.
   v4_luot counts scored MANUAL windows since the last accepted START.
   v4_45 and v4_75 retain separate totals since boot. */
/* C99 | passive monitor. No HAL, motor commands, dynamic memory or serial I/O.
   Include this header with its V3 tm_params.h. See DOC_TRUOC.txt for units. */
#include <math.h>
#include <stdint.h>
#include "tm_params.h"
#if TM_H755_MODEL_VERSION != 3 || TM_H755_FEATURES != 10 || TM_H755_CLASSES != 4
#error "Need the matching H755 V3 parameters"
#endif

enum { TM_NORMAL=0, TM_LOAD=1, TM_IMBALANCE=2, TM_STALL=3, TM_INVALID=255 };
typedef struct {
    unsigned ref, n, ni, bad;
    uint32_t last_ms;
    float mean[5], m2[4], sum_i, wave[4], product[2][4];
} TM_Window;

static inline int TM_SpeedIndex(unsigned ref) {
    if (ref < 30u || ref > 90u) return -1;
    return (int)((ref-30u)/30u);
}

/* Features: RMS(g), RMS_Z(g), std_PWM(%), mean |I|(mA),
   1x RPM, 1x PWM, 2x RPM, 2x PWM, mean RPM / ref, mean PWM(%).
   Raw inputs before log/standardization. p must have room for 4 scores. */
static inline uint8_t TM_Predict(unsigned ref, const float x[10], float p[4]) {
    int i,j,best=0,k=TM_SpeedIndex(ref);
    const unsigned rem=(k>=0) ? ((ref-30u)%30u) : 0u;
    const float t=(float)rem/30.0f;
    float v[3]={tm_W[8][0],tm_W[8][1],tm_W[8][2]},sum=0.0f;
    p[0]=p[1]=p[2]=p[3]=0.0f;
    float bin[2]={tm_SW[3][0],tm_SW[3][1]},m,a,b;
    if(k<0 || !isfinite(x[8]) || !isfinite(x[9]) || x[9]<0.0f ||
       x[9]>40.1f || x[3]<=0.0f) return TM_INVALID;
    /* Abstain outside the two observed regimes. Not a protection mechanism. */
    if(fabsf((x[8]-1.0f)*(float)ref)>5.0f &&
       (fabsf(x[8])>0.25f || x[3]<60.0f || x[9]<30.0f)) return TM_INVALID;
    for(i=0;i<8;i++) {
        float z;
        if (!isfinite(x[i]) || x[i]<0.0f) return TM_INVALID;
        if (rem) {
            const float mu=(1.0f-t)*tm_mu[k][i]+t*tm_mu[k+1][i];
            const float sd=(1.0f-t)*tm_sigma[k][i]+t*tm_sigma[k+1][i];
            if (!(sd>0.0f)) return TM_INVALID;
            z=(logf(x[i]+TM_H755_LOG_EPS)-mu)/sd;
        } else {
            z=(logf(x[i]+TM_H755_LOG_EPS)-tm_mu[k][i])/tm_sigma[k][i];
        }
        if (!isfinite(z)) return TM_INVALID;
        for(j=0;j<3;j++) v[j]+=z*tm_W[i][j];
    }
    for(j=0;j<3;j++) {
        if(!isfinite(v[j])) return TM_INVALID;
        if(v[j]>v[best]) best=j;
    }
    for(j=0;j<3;j++) {p[j]=expf(v[j]-v[best]);sum+=p[j];}
    for(i=0;i<3;i++){
        float raw=(i==0)?logf(x[3]+TM_H755_LOG_EPS):x[7+i];
        float z;
        if (rem) {
            const float mu=(1.0f-t)*tm_smu[k][i]+t*tm_smu[k+1][i];
            const float sd=(1.0f-t)*tm_ssigma[k][i]+t*tm_ssigma[k+1][i];
            if (!(sd>0.0f)) return TM_INVALID;
            z=(raw-mu)/sd;
        } else {
            z=(raw-tm_smu[k][i])/tm_ssigma[k][i];
        }
        for(j=0;j<2;j++) bin[j]+=z*tm_SW[i][j];
    }
    if(!isfinite(bin[0]) || !isfinite(bin[1])){
        p[0]=p[1]=p[2]=0.0f; return TM_INVALID;
    }
    m=fmaxf(bin[0],bin[1]);
    a=expf(bin[0]-m); b=expf(bin[1]-m);
    for(j=0;j<3;j++) p[j]=(a/(a+b))*(p[j]/sum);
    p[3]=b/(a+b);
    best=0;
    for(j=1;j<4;j++) if(p[j]>p[best]) best=j;
    return (uint8_t)best;
}
static inline void TM_Begin(TM_Window *w, unsigned ref) {
    const TM_Window blank={0};
    *w=blank; w->ref=ref; w->bad=(TM_SpeedIndex(ref)<0);
}
/* One record per fresh vibration sample. ms is relative PI time, 0..1999.
   The caller must drop invalid, stale or unsynchronized data, and invalidate
   an interrupted run. Mark each fresh current measurement just once. */
static inline void TM_Add(TM_Window *w, uint32_t ms, unsigned ref,
                          float xg, float yg, float zg, float rpm, float pwm,
                          unsigned new_i, float ma) {
    const float v[5]={xg,yg,zg,pwm,rpm};
    float a,b[4],inv;
    int i;
    if(w->bad || ref!=w->ref || ms>=2000u || w->n>=210u || new_i>1u ||
       (w->n && (ms<=w->last_ms || ms-w->last_ms>50u)) ||
       pwm<0 || pwm>40.1f || (new_i && !isfinite(ma))) {
        w->bad=1u;return;
    }
    for(i=0;i<5;i++) if(!isfinite(v[i])) {w->bad=1u;return;}
    w->last_ms=ms; inv=1.0f/(float)(++w->n);
    if(new_i){++w->ni;w->sum_i+=fabsf(ma);}
    a=6.283185307179586f*(float)ref*(float)ms/60000.0f;
    b[0]=cosf(a);b[1]=sinf(a);
    b[2]=b[0]*b[0]-b[1]*b[1];b[3]=2.0f*b[0]*b[1];
    /* Online centered variance and cross-products. */
    for(i=0;i<5;i++){
        const float d=v[i]-w->mean[i];
        w->mean[i]+=d*inv;
        if(i<4) w->m2[i]+=d*(v[i]-w->mean[i]);
    }
    for(i=0;i<4;i++){
        const float d=b[i]-w->wave[i];
        w->wave[i]+=d*inv;
        w->product[0][i]+=d*(rpm-w->mean[4]);
        w->product[1][i]+=d*(pwm-w->mean[3]);
    }
}
/* Keil Watch. One bucket per scored window. Percentages and measurements
   belong to the last scored window, not to the average of the run. */
typedef struct {
    uint32_t so_cua_so, normal, load, imbalance, stall, chua_ro;
    uint32_t set_cuoi, nhieu_moc;
    float normal_pct, load_pct, imbalance_pct, stall_pct;
    uint32_t nv, ni;
    float rms_g, rms_z_g, pwm_std, dong_ma;
    float rpm_1x, pwm_1x, rpm_2x, pwm_2x, rpm_tb, pwm_tb;
} TM4_Trial;

static volatile TM4_Trial v4_45, v4_75, v4_luot;
static volatile uint32_t v4_check;

static inline void TM4_Store(volatile TM4_Trial *d, const TM_Window *w,
                            const float x[10], const float p[4], uint8_t label)
{
    if (label>=4u) return;
    if (d->so_cua_so && d->set_cuoi!=w->ref) d->nhieu_moc=1u;
    d->set_cuoi=w->ref;
    if (100.0f*p[label]<60.0f) ++d->chua_ro;
    else if (label==TM_NORMAL) ++d->normal;
    else if (label==TM_LOAD) ++d->load;
    else if (label==TM_IMBALANCE) ++d->imbalance;
    else ++d->stall;
    d->normal_pct=100.0f*p[0]; d->load_pct=100.0f*p[1];
    d->imbalance_pct=100.0f*p[2]; d->stall_pct=100.0f*p[3];
    d->nv=w->n; d->ni=w->ni;
    d->rms_g=x[0]; d->rms_z_g=x[1]; d->pwm_std=x[2]; d->dong_ma=x[3];
    d->rpm_1x=x[4]; d->pwm_1x=x[5]; d->rpm_2x=x[6]; d->pwm_2x=x[7];
    d->rpm_tb=w->mean[4]; d->pwm_tb=x[9];
    ++d->so_cua_so;
}
static inline uint8_t TM4_EndCore(const TM_Window *w, float p[4], unsigned manual) {
    float x[10],inv;
    int i,h;
    p[0]=p[1]=p[2]=p[3]=0.0f;
    if(w->bad || w->n<180u || w->ni<18u || w->ni>22u || w->sum_i<=0) return TM_INVALID;
    inv=1.0f/(float)w->n;
    x[0]=sqrtf((w->m2[0]+w->m2[1]+w->m2[2])*inv);
    x[1]=sqrtf(w->m2[2]*inv);
    x[2]=sqrtf(w->m2[3]*inv);
    x[3]=w->sum_i/(float)w->ni;
    for(h=0;h<2;h++) for(i=0;i<2;i++){
        const float c=w->product[i][2*h],s=w->product[i][2*h+1];
        x[4+2*h+i]=sqrtf(2.0f*(c*c+s*s))*inv;
    }
    x[8]=w->mean[4]/(float)w->ref;
    x[9]=w->mean[3];
    if (manual) {
        const uint8_t label=TM_Predict(w->ref,x,p);
        TM4_Store(&v4_luot,w,x,p,label);
        if (w->ref==45u || w->ref==75u)
            TM4_Store(w->ref==45u ? &v4_45 : &v4_75,w,x,p,label);
        return label;
    }
    return TM_Predict(w->ref,x,p);
}
static inline uint8_t TM_End(const TM_Window *w, float p[4]) {
    return TM4_EndCore(w,p,0u);
}
static inline uint8_t TM4_ManualEnd(const TM_Window *w, float p[4]) {
    return TM4_EndCore(w,p,1u);
}
/* Only pass 10 valid windows in order. Default argmax breaks ties like MATLAB. */
static inline uint8_t TM_RunLabel(const float probs[10][4],float mean_p[4]) {
    float total[4]={0,0,0,0};
    int i,j,best=0;
    mean_p[0]=mean_p[1]=mean_p[2]=mean_p[3]=0;
    for(i=0;i<10;i++){
        float s=0;
        for(j=0;j<4;j++){
            const float v=probs[i][j];
            if(!isfinite(v) || v<0 || v>1.0f) return TM_INVALID;
            s+=v;total[j]+=v;
        }
        if(fabsf(s-1.0f)>1e-4f) return TM_INVALID;
    }
    for(j=0;j<4;j++){
        mean_p[j]=total[j]*0.1f;
        if(total[j]>total[best]) best=j;
    }
    return (uint8_t)best;
}
/* Smoke test on frozen feature examples. */
static inline unsigned TM_SelfTest(void) {
    static const float inputs[4][10]={
        {2.594907320e-02f, 7.314806901e-03f, 2.460544671e-01f, 7.250000000e+00f, 1.246707506e-01f, 6.034440890e-02f, 2.867021836e-02f, 2.298772346e-02f, 9.999316239e-01f, 1.350461538e+01f},
        {5.621690849e-02f, 2.134287703e-02f, 3.707284440e-01f, 1.220000000e+01f, 7.734304003e-01f, 2.274255561e-01f, 1.051549655e+00f, 1.626374608e-01f, 9.993846154e-01f, 2.541589744e+01f},
        {1.147720139e-01f, 1.107043698e-02f, 1.555763478e-01f, 1.775000000e+01f, 3.626201428e-01f, 7.062867597e-02f, 7.422145160e-02f, 1.056265518e-02f, 9.994666667e-01f, 3.476400000e+01f},
        {5.965226736e-03f, 3.443076824e-03f, 0.000000000e+00f, 2.087000000e+02f, 4.530462466e-02f, 0.000000000e+00f, 4.642382687e-02f, 0.000000000e+00f, 3.609701072e-04f, 4.000000000e+01f},
    };
    float p[4];
    /* Two arithmetic test vectors. These are not field observations. */
    static const float x45[10]={.040f,.010f,.26f,10.f,.20f,.05f,.14f,.022f,1.f,19.2f};
    static const float x75[10]={.070f,.020f,.26f,16.f,.42f,.07f,.35f,.040f,1.f,30.2f};
    v4_check = 0u;
    if (TM_Predict(45u,x45,p)!=TM_NORMAL ||
        !(fabsf(p[0]-.47887401f)<.0002f) ||
        !(fabsf(p[3]-.00784145f)<.0002f)) return 0u;
    if (TM_Predict(75u,x75,p)!=TM_LOAD ||
        !(fabsf(p[1]-.91878789f)<.0002f) ||
        !(fabsf(p[3]-.00940901f)<.0002f)) return 0u;
    if (TM_Predict(52u,x45,p)!=TM_NORMAL ||
        !(fabsf(p[0]-.83393532f)<.0002f) ||
        !(fabsf(p[3]-.00416444f)<.0002f)) return 0u;
    if (TM_Predict(83u,x75,p)!=TM_LOAD ||
        !(fabsf(p[1]-.85301845f)<.0002f) ||
        !(fabsf(p[3]-.00222672f)<.0002f)) return 0u;
    if (TM_SpeedIndex(29u)>=0 || TM_SpeedIndex(91u)>=0) return 0u;
    v4_check = TM_Predict(30u,inputs[0],p)==TM_NORMAL &&
           TM_Predict(60u,inputs[1],p)==TM_LOAD &&
           TM_Predict(90u,inputs[2],p)==TM_IMBALANCE &&
           TM_Predict(90u,inputs[3],p)==TM_STALL;
    return (unsigned)v4_check;
}
#endif
