/* Opaque x-io Fusion bridge. No duplicated AHRS implementation. */
#include "FusionAhrs.h"
#include <stdlib.h>
void *bimu_fusion_new(float sample_rate_hz) {
    FusionAhrs *f = malloc(sizeof(*f));
    if (!f) return NULL;
    FusionAhrsInitialise(f);
    FusionAhrsSettings s = fusionAhrsDefaultSettings;
    s.sampleRate=sample_rate_hz; s.convention=FusionConventionNwu; s.gain=0.5f;
    s.gyroscopeRange=500; s.accelerationRejection=10; s.rejectionTimeout=5;
    FusionAhrsSetSettings(f,&s);
    return f;
}
void bimu_fusion_free(void *p) { free(p); }
void bimu_fusion_reset(void *p, const float *q) {
    FusionAhrsRestart(p);
    FusionQuaternion value = {.array={q[0],q[1],q[2],q[3]}};
    FusionAhrsSetQuaternion(p,value);
}
void bimu_fusion_update(void *p,const float *g,const float *a,float dt,float *q) {
    FusionVector gyro={.array={g[0],g[1],g[2]}},acc={.array={a[0],a[1],a[2]}};
    FusionAhrsSetSamplePeriod(p,dt);
    FusionAhrsUpdateNoMagnetometer(p,gyro,acc);
    FusionQuaternion value=FusionAhrsGetQuaternion(p);
    for (unsigned i=0;i<4;i++) q[i]=value.array[i];
}
