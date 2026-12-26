#ifndef OPS_H
#define OPS_H
#include <stdint.h>
#include <stdbool.h>
/* Only foreground code mutates or reads this snapshot. No drive authorization. */
typedef enum { OPS_NO=0, OPS_IDLE=1, OPS_WHEELS_ZERO=2, OPS_ENCODERS_STILL=3 } OpsQuiet;
typedef struct {
    int32_t x100,y100,yaw1000,vx1000,vy1000,ax1000,ay1000;
    uint16_t seq;
} OpsRaw;
typedef struct {
    OpsRaw raw;
    uint32_t at,frames,epoch,gaps,corrupt,reject,stale,io,accepted;
    int32_t corrected_mdeg;
    float bias_mdeg_s;
    bool live,calibrated;
    uint8_t learning;
} OpsView;
typedef struct {
    OpsView view;
    struct {
        struct {int32_t x,y,vx,vy;int16_t yaw;uint16_t dt;} sample[41];
        uint8_t head,count;
        bool one_frame;
    } noise;
    uint8_t bytes[38],n,quiet;
    uint32_t start,learned_at;
    int32_t x0,y0;
    float block_mdeg,correction_mdeg;
    struct {
        uint32_t start,block;
        int32_t x,y,total,part;
        float low,high;
        uint8_t count;
        bool active;
    } cold;
    bool elevated;
} Ops;
uint16_t Ops_Crc16(const uint8_t *p,unsigned n);
void Ops_Init(Ops *s);
void Ops_ResetLearning(Ops *s);
void Ops_Tick(Ops *s,uint32_t ms);
void Ops_Fault(Ops *s);
void Ops_Byte(Ops *s,uint8_t b,uint32_t ms,OpsQuiet rest);
bool Ops_Pose(const Ops *s,uint32_t ms,OpsView *out);
#endif
