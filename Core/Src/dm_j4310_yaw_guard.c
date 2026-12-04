#include "dm_j4310_yaw_guard.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4, "Motor protocol requires 32-bit float");

static bool valid_limits(DM_Limits l)
{
    return isfinite(l.pmax) && isfinite(l.vmax) && isfinite(l.tmax) &&
        l.pmax > 0 && l.pmax <= 1000 && l.vmax > 0 && l.vmax <= 1000 &&
        l.tmax > 0 && l.tmax <= 1000;
}
static uint32_t encode(float value, float lo, float hi, unsigned bits)
{
    const uint32_t top = (1UL << bits) - 1U;
    float scaled = (value - lo) * (float)top / (hi - lo);
    if (scaled <= 0) return 0;
    if (scaled >= (float)top) return top;
    return (uint32_t)(scaled + 0.5f);
}
static float decode(uint32_t value, float maximum, unsigned bits)
{
    return (float)value * (2.0f * maximum) /
        (float)((1UL << bits) - 1U) - maximum;
}
bool DM_PackMIT(uint16_t id, DM_Limits limits, float p, float v,
                float kp, float kd, float torque, DM_Frame *out)
{
    if (!out || id == 0 || id > 15 || !valid_limits(limits) ||
        !isfinite(p) || !isfinite(v) || !isfinite(kp) || !isfinite(kd) ||
        !isfinite(torque) || fabsf(p) > limits.pmax || fabsf(v) > limits.vmax ||
        fabsf(torque) > limits.tmax || kp < 0 || kp > 500 || kd < 0 || kd > 5)
        return false;
    uint32_t pi = encode(p, -limits.pmax, limits.pmax, 16);
    uint32_t vi = encode(v, -limits.vmax, limits.vmax, 12);
    uint32_t ki = encode(kp, 0, 500, 12);
    uint32_t di = encode(kd, 0, 5, 12);
    uint32_t ti = encode(torque, -limits.tmax, limits.tmax, 12);
    *out = (DM_Frame){.id = id, .len = 8};
    out->data[0] = (uint8_t)(pi >> 8);
    out->data[1] = (uint8_t)pi;
    out->data[2] = (uint8_t)(vi >> 4);
    out->data[3] = (uint8_t)((vi << 4) | (ki >> 8));
    out->data[4] = (uint8_t)ki;
    out->data[5] = (uint8_t)(di >> 4);
    out->data[6] = (uint8_t)((di << 4) | (ti >> 8));
    out->data[7] = (uint8_t)ti;
    return true;
}

bool DM_DecodeFeedback(const DM_Frame *f, uint16_t motor_id,
                       uint16_t master_id, DM_Limits l, DM_Feedback *out)
{
    if (!f || !out || f->id != master_id || f->len != 8 ||
        motor_id == 0 || motor_id > 15 ||
        (f->data[0] & 15U) != motor_id || !valid_limits(l)) return false;
    out->status = f->data[0] >> 4;
    out->position = decode(((uint32_t)f->data[1] << 8) | f->data[2], l.pmax, 16);
    out->velocity = decode(((uint32_t)f->data[3] << 4) | (f->data[4] >> 4), l.vmax, 12);
    out->torque = decode(((uint32_t)(f->data[4] & 15U) << 8) | f->data[5], l.tmax, 12);
    out->mos_c = f->data[6];
    out->rotor_c = f->data[7];
    return true;
}

float DM_Smooth(float x)
{
    if (x <= 0) return 0;
    if (x >= 1) return 1;
    return x*x*x * (10.0f + x * (-15.0f + 6.0f*x));
}
float DM_ProfileVelocity(uint32_t t, float v)
{
    if (t < DM_RAMP_MS) return v * DM_Smooth((float)t / DM_RAMP_MS);
    if (t < DM_RAMP_MS + DM_HOLD_MS) return v;
    if (t < 2U*DM_RAMP_MS + DM_HOLD_MS)
        return v * (1.0f - DM_Smooth((float)(t-DM_RAMP_MS-DM_HOLD_MS) / DM_RAMP_MS));
    return 0;
}

static bool config_ok(const DM_Controller *m)
{
    DM_Config c = m->config;
    return m->send && c.motor_id >= 1 && c.motor_id <= 15 &&
        c.master_id < 0x7ff && c.master_id != c.motor_id &&
        isfinite(c.velocity) && fabsf(c.velocity) >= .01f && fabsf(c.velocity) <= .3f &&
        /* Kp*DM_TRACK_RAD + Kd*|v| must stay below DM_TORQUE_LIMIT_NM. */
        isfinite(c.kp) && c.kp >= 1.0f && c.kp <= 10.0f &&
        isfinite(c.kd) && c.kd >= .05f && c.kd <= 2.0f &&
        c.kp*DM_TRACK_RAD+c.kd*fabsf(c.velocity)<=DM_TORQUE_LIMIT_NM &&
        isfinite(c.current_fraction) && c.current_fraction >= .01f && c.current_fraction <= .1f;
}
static void state(DM_Controller *m, DM_State next, uint32_t now)
{
    m->state = next;
    m->state_at = now;
    m->stable = false;
}
static DM_Frame special(const DM_Controller *m, uint8_t code)
{
    DM_Frame f = {.id = m->config.motor_id, .len = 8};
    memset(f.data, 0xff, sizeof(f.data));
    f.data[7] = code;
    return f;
}
bool DM_Active(const DM_Controller *m)
{
    return m->state >= DM_PRECHECK && m->state <= DM_WAIT_OFF;
}
void DM_Init(DM_Controller *m, DM_Config config, DM_Send send, void *user)
{
    memset(m, 0, sizeof(*m));
    m->config = config;
    m->send = send;
    m->user = user;
}
bool DM_Arm(DM_Controller *m)
{
    if ((m->state != DM_IDLE && m->state != DM_DONE) || !config_ok(m)) return false;
    m->armed = true;
    return true;
}
bool DM_Start(DM_Controller *m, uint32_t now)
{
    if (!m->armed || (m->state != DM_IDLE && m->state != DM_DONE) || !config_ok(m)) return false;
    DM_Config c = m->config;
    DM_Send cb = m->send;
    void *user = m->user;
    DM_Init(m, c, cb, user);
    m->now = m->last_poll = now;
    m->last_tx = now-DM_PERIOD_MS;
    state(m, DM_PRECHECK, now);
    return true;
}
void DM_Emergency(DM_Controller *m, DM_Fault fault, uint32_t now)
{
    if (m->state == DM_FAULT) return;
    m->fault_velocity=m->feedback.velocity;
    m->fault = fault;
    m->command_velocity = 0;
    m->armed = false;
    m->waiting = false;
    state(m, DM_FAULT, now);
    m->last_tx = now;
    if (m->send && m->config.motor_id >= 1 && m->config.motor_id <= 15) {
        DM_Frame f = special(m, 0xfd);
        (void)m->send(m->user, &f);
    }
}
static bool transmit(DM_Controller *m, const DM_Frame *f, uint32_t now)
{
    m->last_tx = now;
    if (m->send(m->user, f)) return true;
    DM_Emergency(m, DM_TX_ERROR, now);
    return false;
}
static bool send_special(DM_Controller *m, uint8_t code, uint32_t now)
{
    DM_Frame f = special(m, code);
    return transmit(m, &f, now);
}
static bool send_mit(DM_Controller *m, float p, float v, float kp, float torque, uint32_t now)
{
    DM_Frame f;
    if(m->have_feedback&&m->feedback.status==1 &&
       fabsf(kp*(p-m->feedback.position)+m->config.kd*(v-m->feedback.velocity)+torque)>DM_TORQUE_LIMIT_NM-.01f){
        DM_Emergency(m,DM_OVER_TORQUE,now);return false;
    }
    if (!DM_PackMIT(m->config.motor_id, m->limits, p, v, kp, m->config.kd, torque, &f)) {
        DM_Emergency(m, DM_BAD_CONFIG, now);
        return false;
    }
    m->command_velocity = v;
    return transmit(m, &f, now);
}
/* Damping only (Kp=0): used before and while enabling, never moves the target. */
static bool send_velocity(DM_Controller *m, float v, uint32_t now)
{
    return send_mit(m, 0, v, 0, 0, now);
}
/* Kd*v alone (0.1 N*m) did not break static friction on hardware, so the
 * running profile integrates a position target and adds Kp*(target-pos). */
static bool send_track(DM_Controller *m, float v, uint32_t now)
{
    m->target_position += v * (float)(uint32_t)(now-m->target_at) / 1000.0f;
    m->target_at = now;
    /* Low-speed friction candidate, limited to 0.08 N*m and faded smoothly
     * with speed so normal release and reversal have no torque step. */
    float friction=m->manual?copysignf(.08f*DM_Smooth(fabsf(v)/.01f),v):0;
    return send_mit(m, m->target_position, v, m->config.kp, friction, now);
}

/* Manual V1.4 p26: TIMEOUT units are 50us; OC_Value limits phase current.
 * All writes are volatile. No parameter-save command is ever generated. */
static const uint8_t registers[] = {
    0x0a,0x14,0x00,0x3c,0x15,0x16,0x17,0x03,0x16,0x16,0x03,0x03,0x09,0x09
};
static bool known_parameter_register(uint8_t reg)
{
    for(unsigned i=0;i<sizeof(registers);i++) if(registers[i]==reg)return true;
    return false;
}
static bool write_step(unsigned step) { return step==8 || step==10 || step==12; }
static uint32_t float_bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}
static float bits_float(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}
static uint32_t read_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8) |
        ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
static void precheck_request(DM_Controller *m, uint32_t now)
{
    DM_Frame f = {.id = 0x7ff, .len = 4};
    f.data[0] = (uint8_t)m->config.motor_id;
    f.data[1] = (uint8_t)(m->config.motor_id >> 8);
    f.data[2] = 0x33;
    f.data[3] = registers[m->step];
    if (write_step(m->step)) {
        uint32_t value = m->step==8 ? float_bits(1.0f) :
            (m->step==10 ? float_bits(m->current_limit) : DM_TIMEOUT_COUNTS);
        f.len = 8;
        f.data[2] = 0x55;
        for (unsigned i=0; i<4; ++i) f.data[4+i] = (uint8_t)(value >> (8*i));
    }
    m->waiting = true;
    m->request_at = now;
    (void)transmit(m, &f, now);
}
static bool parameter_ok(DM_Controller *m, uint32_t bits)
{
    float value = bits_float(bits);
    switch (m->step) {
    case 0: return bits == 1; /* Refuse non-MIT, never auto-switch mode. */
    case 1: return isfinite(value) && fabsf(value-10.0f) < .01f;
    case 2:
        m->supply_uv=value;
        return isfinite(value) && value>10.0f && value<=28.0f;
    case 3:
        m->supply_voltage=value;
        /* V1.4 pp6/17: 24V motor supply >=15V, UV_Value is RID 0x00.
         * Read the actual protection setting; never lower it. Keep >=1V margin
         * above both the manufacturer minimum and the motor's own threshold. */
        return isfinite(value) && value>=fmaxf(m->config.supply_24v_verified?16.0f:20.0f,m->supply_uv+1.0f) && value<=28.0f;
    case 4: m->limits.pmax=value; return isfinite(value) && value >= 3.14159f && value <= 100;
    case 5: m->limits.vmax=value; return isfinite(value) && value > 0 && value <= 1000;
    case 6: m->limits.tmax=value; return isfinite(value) && value >= .1f && value <= 20;
    case 7:
        if (!isfinite(value) || value<=0 || value>.98f) return false;
        m->current_limit=fminf(value,m->config.current_fraction);
        return true;
    case 8: case 9:
        if (!isfinite(value) || fabsf(value-1.0f)>.00001f) return false;
        m->limits.vmax=value;
        return true;
    case 10: case 11:
        return isfinite(value) && fabsf(value-m->current_limit) < .00001f;
    case 12: case 13: return bits == DM_TIMEOUT_COUNTS;
    default: return false;
    }
}
void DM_OnFrame(DM_Controller *m, const DM_Frame *f, uint32_t now)
{
    m->now = now;
    /* Enforce deadlines BEFORE accepting queued RX: old feedback must never
     * refresh the watchdog, nor enable a motor after a stalled main loop. */
    if (DM_Active(m)) {
        if ((uint32_t)(now-m->last_poll)>DM_MAX_GAP_MS) {
            DM_Emergency(m,DM_LOOP_LATE,now); return;
        }
        if (m->state==DM_PRECHECK && m->waiting &&
            (uint32_t)(now-m->request_at)>=DM_PARAM_MS) {
            DM_Emergency(m,DM_PARAMETER_TIMEOUT,now); return;
        }
        if ((m->state==DM_WAIT_DISABLED || m->state==DM_WAIT_PRIMED ||
             m->state==DM_WAIT_ENABLED || m->state==DM_WAIT_OFF) &&
            (uint32_t)(now-m->state_at)>=DM_START_MS) {
            DM_Emergency(m,DM_NO_FEEDBACK,now); return;
        }
        if ((m->state==DM_RUNNING || m->state==DM_STOPPING || m->state==DM_SETTLING) &&
            (!m->have_feedback || (uint32_t)(now-m->last_rx)>=DM_FEEDBACK_MS)) {
            DM_Emergency(m,DM_NO_FEEDBACK,now); return;
        }
    }
    /* Parameter replies share CAN ID and length with MIT feedback. Demultiplex
     * them before decoding: an idle mode probe must never refresh feedback or
     * turn bytes 00 33 0A ... into a fictitious shaft position/velocity. */
    bool parameter_reply=f->id==m->config.master_id && f->len==8 &&
        f->data[0]==m->config.motor_id && f->data[1]==0 &&
        (f->data[2]==0x33 || f->data[2]==0x55) && known_parameter_register(f->data[3]);
    if (parameter_reply) {
        if (m->state==DM_PRECHECK && m->waiting &&
            f->data[2]==(write_step(m->step)?0x55:0x33) &&
            f->data[3]==registers[m->step]) {
            m->parameter_register=f->data[3];
            m->parameter_bits=read_le32(&f->data[4]);m->parameter_at=now;
            if (!parameter_ok(m,m->parameter_bits)) {
                DM_Emergency(m,DM_BAD_PARAMETER,now);
                return;
            }
            m->waiting=false;
            ++m->step;
            if (m->step==8 || m->step==sizeof(registers)) {
                state(m,DM_WAIT_DISABLED,now);
                (void)send_special(m,0xfd,now);
            }
        }
        return;
    }
    if (m->state == DM_IDLE || m->state == DM_PRECHECK) return;
    DM_Feedback fb;
    if (!DM_DecodeFeedback(f, m->config.motor_id, m->config.master_id, m->limits, &fb)) return;
    m->feedback = fb;
    m->last_rx = now;
    m->have_feedback = true;
    if (m->state == DM_DONE || m->state == DM_FAULT) return;
    if (fb.status > 1) { DM_Emergency(m, DM_MOTOR_ERROR, now); return; }
    if (fb.mos_c >= 65 || fb.rotor_c >= 65) { DM_Emergency(m, DM_TOO_HOT, now); return; }
    if (fabsf(fb.velocity) > (m->manual?fminf(.8f,fmaxf(.15f,3*fabsf(m->manual_velocity)+.05f)):.8f)) { DM_Emergency(m, DM_TOO_FAST, now); return; }
    if (m->state == DM_WAIT_DISABLED) {
        if (fb.status == 0 && fabsf(fb.velocity) < .05f) {
            if(m->manual_cancel){m->armed=false;state(m,DM_DONE,now);return;}
            /* Worst-case profile travel is |v|*(ramp+hold); it must not cross +/-PMAX. */
            float span = m->manual ? 0.0f : fabsf(m->config.velocity) * (float)(DM_RAMP_MS+DM_HOLD_MS) / 1000.0f;
            if (m->step < sizeof(registers)) {
                /* Never change mapping/current/timeout on an enabled motor. */
                state(m, DM_PRECHECK, now);
            } else if (fabsf(fb.position)+span+(m->manual?.1f:DM_PMAX_MARGIN_RAD) > m->limits.pmax) {
                DM_Emergency(m, DM_BAD_PARAMETER, now);
            } else {
                state(m, DM_WAIT_PRIMED, now);
                (void)send_velocity(m, 0, now);
            }
        }
        return;
    }
    if (m->state == DM_WAIT_PRIMED) {
        if (fb.status != 0) { DM_Emergency(m,DM_MOTOR_ERROR,now); return; }
        if (fabsf(fb.velocity) < .05f) {
            state(m,DM_WAIT_ENABLED,now);
            (void)send_special(m,0xfc,now);
        }
        return;
    }
    if (m->state == DM_WAIT_ENABLED) {
        if (fb.status == 1) {
            m->run_at = m->target_at = now;
            m->target_position = fb.position;
            m->have_position = true;
            m->previous_position = fb.position;
            state(m, DM_RUNNING, now);
        }
        return;
    }
    if (m->state == DM_WAIT_OFF) {
        if (fb.status == 0 && (!m->manual_cancel || fabsf(fb.velocity)<.05f)) { m->armed = false; state(m, DM_DONE, now); }
        return;
    }
    if (fb.status != 1) { DM_Emergency(m, DM_MOTOR_ERROR, now); return; }
    if (m->have_position) {
        float delta = fb.position-m->previous_position;
        const float pi = 3.14159265358979323846f;
        if (delta > pi) delta -= 2*pi;
        if (delta < -pi) delta += 2*pi;
        if (fabsf(delta) > .25f) { DM_Emergency(m, DM_SENSOR_JUMP, now); return; }
        m->travel += fabsf(delta);
        if (!m->manual && m->travel > 2.0f) { DM_Emergency(m, DM_TOO_FAR, now); return; }
    }
    m->previous_position = fb.position;
    m->have_position = true;
    if (fabsf(fb.torque) > DM_TORQUE_LIMIT_NM) { DM_Emergency(m, DM_OVER_TORQUE, now); return; }
    /* No wrap here: the motor's own Kp term sees the unwrapped error too. */
    if (fabsf(m->target_position-fb.position) > DM_TRACK_RAD) {
        DM_Emergency(m, DM_TRACKING, now); return;
    }
    if (m->state == DM_SETTLING) {
        if (fabsf(fb.velocity) >= .05f) m->stable = false;
        else if (!m->stable) { m->stable = true; m->stable_at = now; }
        else if ((uint32_t)(now-m->stable_at) >= DM_STABLE_MS) {
            state(m, DM_WAIT_OFF, now);
            (void)send_special(m, 0xfd, now);
        }
    }
}
void DM_Stop(DM_Controller *m, uint32_t now)
{
    if (m->state == DM_RUNNING) {
        m->stop_velocity = m->command_velocity;
        state(m, DM_STOPPING, now);
    } else if (m->state == DM_PRECHECK || m->state == DM_WAIT_DISABLED ||
               m->state == DM_WAIT_PRIMED || m->state == DM_WAIT_ENABLED)
        DM_Emergency(m, DM_EMERGENCY, now);
}
void DM_Poll(DM_Controller *m, uint32_t now)
{
    m->now = now;
    if (m->manual && !m->manual_cancel && (uint32_t)(now-m->manual_ms)>=150u &&
        m->state>=DM_PRECHECK && m->state<=DM_RUNNING) DM_Stop(m,now);
    if (m->state == DM_IDLE || m->state == DM_DONE) { m->last_poll = now; return; }
    if (m->state == DM_FAULT) {
        if ((uint32_t)(now-m->state_at) < 300 && (uint32_t)(now-m->last_tx) >= 20) {
            m->last_tx = now;
            DM_Frame f = special(m, 0xfd);
            if (m->send) (void)m->send(m->user, &f);
        }
        m->last_poll = now;
        return;
    }
    if ((uint32_t)(now-m->last_poll) > DM_MAX_GAP_MS) {
        DM_Emergency(m, DM_LOOP_LATE, now);
        return;
    }
    m->last_poll = now;
    if (m->state == DM_PRECHECK) {
        if (!m->waiting) precheck_request(m, now);
        else if ((uint32_t)(now-m->request_at) >= DM_PARAM_MS)
            DM_Emergency(m, DM_PARAMETER_TIMEOUT, now);
        return;
    }
    if (m->state == DM_WAIT_DISABLED || m->state == DM_WAIT_PRIMED ||
        m->state == DM_WAIT_ENABLED || m->state == DM_WAIT_OFF) {
        if ((uint32_t)(now-m->state_at) >= DM_START_MS) {
            DM_Emergency(m, DM_NO_FEEDBACK, now);
            return;
        }
    } else if (!m->have_feedback || (uint32_t)(now-m->last_rx) >= DM_FEEDBACK_MS) {
        DM_Emergency(m, DM_NO_FEEDBACK, now);
        return;
    }
    if ((uint32_t)(now-m->last_tx) < DM_PERIOD_MS) return;
    switch (m->state) {
    case DM_WAIT_DISABLED: case DM_WAIT_OFF:
        (void)send_special(m, 0xfd, now);
        break;
    case DM_WAIT_PRIMED: case DM_WAIT_ENABLED:
        (void)send_velocity(m, 0, now);
        break;
    case DM_RUNNING:
        if(m->manual){
            /* Brake before the protocol position range. The 0.5 rad margin
             * exceeds tracking error plus the 100 ms stop distance at 0.2 rad/s.
             * Permit a fresh inward command to leave the margin after stopping. */
            float bound=m->limits.pmax-DM_PMAX_MARGIN_RAD;
            if ((m->manual_velocity>0 && fmaxf(m->target_position,m->feedback.position)>=bound) ||
                (m->manual_velocity<0 && fminf(m->target_position,m->feedback.position)<=-bound)) {
                DM_Stop(m,now);
                (void)send_track(m,m->command_velocity,now);
                break;
            }
            float delta=m->manual_velocity-m->command_velocity;
            float step=0.4f*(float)(uint32_t)(now-m->target_at)*0.001f;
            float next=m->command_velocity+fmaxf(-step,fminf(step,delta));
            (void)send_track(m,next,now);
            break;
        }
        if ((uint32_t)(now-m->run_at) >= 2U*DM_RAMP_MS+DM_HOLD_MS)
            state(m, DM_SETTLING, now);
        (void)send_track(m, DM_ProfileVelocity(now-m->run_at, m->config.velocity), now);
        break;
    case DM_STOPPING: {
        uint32_t t = now-m->state_at;
        uint32_t duration=m->manual?100u:DM_STOP_MS;
        float v = m->stop_velocity * (1.0f-DM_Smooth((float)t/(float)duration));
        if (t >= duration) state(m, DM_SETTLING, now);
        (void)send_track(m, v, now);
        break;
    }
    case DM_SETTLING:
        if ((uint32_t)(now-m->state_at) >= DM_SETTLE_MS)
            DM_Emergency(m, DM_STOP_TIMEOUT, now);
        else (void)send_velocity(m, 0, now);
        break;
    default: break;
    }
}
bool DM_Reset(DM_Controller *m)
{
    if (m->state != DM_FAULT && m->state != DM_DONE) return false;
    if (m->state == DM_FAULT && ((uint32_t)(m->now-m->state_at) < 300 ||
        (m->have_feedback && (uint32_t)(m->now-m->last_rx) < DM_FEEDBACK_MS && m->feedback.status != 0)))
        return false;
    DM_Config c = m->config;
    DM_Send cb = m->send;
    void *user = m->user;
    DM_Init(m, c, cb, user);
    return true;
}
/* Normal cancellation before any nonzero MIT target was emitted. Finish only
 * the parameter reads needed to decode a fresh disabled/zero-speed response.
 * Never continue into enable or parameter writes after cancellation. */
bool DM_CancelManual(DM_Controller *m,uint32_t now)
{
 if(!m||!m->manual)return false;
 if(m->state==DM_RUNNING){DM_Stop(m,now);return true;}
 if(m->state<DM_PRECHECK||m->state>DM_WAIT_ENABLED)return false;
 m->manual_cancel=true;m->manual_velocity=0;
 if(m->step>=8){state(m,DM_WAIT_OFF,now);return send_special(m,0xfd,now);}
 /* step<8: parameter/loop deadlines still apply, but no enable is permitted. */
 return true;
}
bool DM_ManualJog(DM_Controller *m,float velocity,uint32_t now)
{
    if(!m||!isfinite(velocity)||fabsf(velocity)>0.2f)return false;
    if(m->manual_cancel && DM_Active(m))return false;
    if(velocity==0){DM_Stop(m,now);return true;}
    if(m->manual && (uint32_t)(now-m->manual_ms)>=150u && DM_Active(m)){
        DM_Stop(m,now);return false;
    }
    if(m->state==DM_IDLE||m->state==DM_DONE){
        /* The standalone test profile needs a >=0.01 rad/s configuration.
         * Manual reference ramps may start far below it: this value is only
         * for preflight validity; manual_velocity below remains the true target. */
        m->config.velocity=copysignf(fmaxf(.01f,fabsf(velocity)),velocity);
        if(!DM_Arm(m)||!DM_Start(m,now))return false;
        m->manual=true;
    }
    if(!m->manual||m->state<DM_PRECHECK||m->state>DM_RUNNING)return false;
    m->manual_ms=now;m->manual_velocity=velocity;return true;
}
const char *DM_StateName(DM_State s)
{
    static const char *const names[] = {"IDLE","PRECHECK","WAIT_DISABLED","WAIT_PRIMED","WAIT_ENABLED",
        "RUNNING","STOPPING","SETTLING","WAIT_OFF","DONE","FAULT"};
    return (unsigned)s < sizeof(names)/sizeof(names[0]) ? names[s] : "INVALID";
}
const char *DM_FaultName(DM_Fault f)
{
    static const char *const names[] = {"NONE","BAD_CONFIG","PARAMETER_TIMEOUT","BAD_PARAMETER",
        "NO_FEEDBACK","MOTOR_ERROR","TOO_FAST","TOO_FAR","TOO_HOT","LOOP_LATE",
        "TX_ERROR","EMERGENCY","SENSOR_JUMP","STOP_TIMEOUT","TRACKING","OVER_TORQUE"};
    return (unsigned)f < sizeof(names)/sizeof(names[0]) ? names[f] : "INVALID";
}
