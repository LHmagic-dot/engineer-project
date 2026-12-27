/* PC wire times -> real EN1/CAN gates and PV command scheduler, with no
 * hardware. The delay of a CAN2 stop proof is varied explicitly. It is
 * a model input, not inferred from position or motor feedback. */
#include "encoder_replay_fixture.h"
#include "mechanism_parallel.h"
#include <assert.h>

enum { MAX_VECTORS = 256 };
typedef struct {
    int ms;
    unsigned seq;
    int16_t value[3];
} Vector;
typedef struct {
    int begin, end;
    unsigned count;
    Vector v[MAX_VECTORS];
} Trace;
typedef struct {
    int now, zero[3], last[3], direction[3], changes[3];
    unsigned waiting, ever, delay[3];
} Output;

static unsigned frames, vectors, sweeps, no_proof, projected_turns, injections;

static bool dispatch(void *ctx, unsigned a, int16_t value) {
    Output *m = ctx;
    assert(a < 3 && abs(value) <= (a ? 130 : 650));
    if (a) assert(!(value % 10));
    unsigned bit = 1u << a;
    if (!value && m->last[a]) {
        m->zero[a] = m->now;
        m->waiting |= bit;
    }
    if (value) {
        /* Neither an old sign nor an opposite sign may restart before proof. */
        assert(!(m->waiting & bit));
        if (m->direction[a] * value < 0) ++m->changes[a];
        m->direction[a] = value > 0 ? 1 : -1;
        m->ever |= bit;
    }
    m->last[a] = value;
    return true;
}

static int simulate(const Trace *tr, unsigned offset, unsigned variant, unsigned missing) {
    static const unsigned delay[][3] = {
        {240, 144, 184}, {360, 184, 144}, {500, 230, 230}
    };
    Output m = {0};
    memcpy(m.delay, delay[variant], sizeof m.delay);
    PV_State pv;
    PV_Init(&pv, dispatch, &m);
    const uint32_t base = UINT32_MAX - 630u;
    check(PV_Arm(&pv, base, 7));
    pv.linked_jog = true; /* measured UBH sessions */
    /* All 39 possibilities for next 13 ms slot and first of three axes. */
    pv.cursor = (uint8_t)(offset / 13u);
    pv.last_dispatch += offset % 13u;
    unsigned next = 0;
    for (int ms = tr->begin; ms <= tr->end; ++ms) {
        uint32_t now = base + (uint32_t)(ms - tr->begin);
        m.now = ms;
        while (next < tr->count && tr->v[next].ms == ms) {
            const Vector *v = &tr->v[next++];
            check(PV_Command(&pv, (uint16_t)v->seq, v->value, now));
        }
        uint8_t ready = 7, proved = 0;
        for (unsigned a = 0; a < 3; ++a) {
            unsigned bit = 1u << a;
            if (!(m.waiting & bit)) continue;
            if ((missing & bit) || (unsigned)(ms - m.zero[a]) < m.delay[a]) {
                ready &= (uint8_t)~bit;
            } else {
                proved |= bit;
                m.waiting &= ~bit;
            }
        }
        pv.yaw_holding = (proved & 1u) != 0;
        PV_Poll(&pv, now, ready, proved);
        check(!pv.fault && pv.armed);
        for (unsigned a = 0; a < 3; ++a)
            if (m.waiting & (1u << a)) check(pv.phase[a] == 2 && !m.last[a]);
    }
    check(next == tr->count && m.ever == 7);
    for (unsigned a = 0; a < 3; ++a) {
        int count = 0, prev = 0;
        for (unsigned i = 0; i < tr->count; ++i) {
            int value = tr->v[i].value[a];
            if (!value) continue;
            if (prev * value < 0) ++count;
            prev = value;
        }
        if (missing & (1u << a)) {
            check(!m.changes[a] && pv.phase[a] == 2);
        } else {
            check(m.changes[a] == count);
            if (!missing) projected_turns += (unsigned)count;
        }
    }
    PV_Stop(&pv, base + (uint32_t)(tr->end - tr->begin));
    check(!pv.fault && !pv.active && !pv.armed && !pv.pending_stop);
    check(!m.last[0] && !m.last[1] && !m.last[2]);
    check(!PV_Command(&pv, 1, tr->v[0].value, pv.last_poll + 1u));
    if (missing) no_proof++;
    else sweeps++;
    return 0;
}

static int faults(const Trace *tr) {
    const Vector *first = &tr->v[0];
    check(first->value[0] && first->value[1] && first->value[2]);
    const uint32_t base = UINT32_MAX - 75u;
    for (unsigned mode = 0; mode < 5; ++mode) {
        PV_State pv;
        Output m = {0};
        PV_Init(&pv, dispatch, &m);
        check(PV_Arm(&pv, base, 7));
        check(PV_Command(&pv, 1, first->value, base));
        for (unsigned i = 0; i <= 90; ++i) {
            m.now = (int)i;
            PV_Poll(&pv, base+i, 7, 0);
        }
        check(m.ever == 7 && !pv.fault);
        if (mode == 0) {
            /* Replaying an old sequence at 149 ms cannot refresh the lease. */
            for (unsigned i = 91; i <= 149; ++i) PV_Poll(&pv, base+i, 7, 0);
            check(!PV_Command(&pv, 1, first->value, base+149));
            PV_Poll(&pv, base+150, 7, 0);
            check(pv.fault_reason == PV_COMMAND_TIMEOUT);
        } else if (mode == 1) {
            PV_Poll(&pv, base+121, 7, 0);
            check(pv.fault_reason == PV_LOOP_LATE);
        } else {
            PV_Poll(&pv, base+91, (uint8_t)(7u ^ (1u << (mode-2u))), 0);
            check(pv.fault_reason == PV_NOT_READY && pv.fault_axis == mode-2u);
        }
        check(pv.fault && !pv.armed && !pv.active && !pv.pending_stop);
        check(!m.last[0] && !m.last[1] && !m.last[2]);
        check(!PV_Arm(&pv, base+151, 7));
        ++injections;
    }
    return 0;
}

static int leg(unsigned idx, unsigned rpm, unsigned n) {
    Trace tr = {.begin = -1, .end = -1};
    check(rpm == 12 || rpm == 20 || rpm == 30 || rpm == 40);
    check(n > 0 && n < 5000);
    tick = UINT32_MAX - 3650u;
    sent = 0;
    OpsPort_Init(); CanBridge_Init(); Slcan_Init(); Replay_ResetWheels();
    check(CanBridge_Open());
    int ms = 0;
    for (unsigned i = 0; i < n; ++i) {
        int at, value;
        char op[3];
        unsigned id;
        check(scanf("%d%u%2s%d", &at, &id, op, &value) == 4);
        if (!i) ms = at;
        check(at >= ms && at-ms < 200);
        while (ms < at) { check(!check_link(idx, ms)); ++ms; ++tick; }
        CanBridge_NoteHostActivity();
        if (!strcmp(op, "UB")) {
            check(tr.begin < 0 && ms >= 0);
            tr.begin = ms;
        } else if (!strcmp(op, "UV")) {
            check(tr.begin >= 0 && tr.end < 0 && tr.count < MAX_VECTORS);
            Vector *p = &tr.v[tr.count++];
            p->ms = ms;
            p->seq = (unsigned)value;
            check(p->seq == tr.count);
            for (unsigned a = 0; a < 3; ++a) {
                int x;
                check(scanf("%d", &x) == 1);
                check(abs(x) <= (a ? 130 : 650));
                p->value[a] = (int16_t)x;
            }
            vectors++;
        } else if (!strcmp(op, "US")) {
            check(tr.count && ms >= tr.begin);
            if (tr.end < 0) tr.end = ms;
        } else {
            check((!strcmp(op,"PE") && id == 0) || (id >= 1 && id <= 4));
            check(!can_event(id, op, value, rpm));
            ++frames;
        }
    }
    check(tr.count && tr.end > tr.begin && MP_ChassisStill(tick));
    check(!CanBridge_OpsTrip() && !CanBridge_WheelTimeoutMask());
    for (unsigned off=0; off<39; ++off) {
        for (unsigned v=0; v<3; ++v) check(!simulate(&tr, off, v, 0));
        for (unsigned a=0; a<3; ++a) check(!simulate(&tr, off, 1, 1u<<a));
    }
    return faults(&tr);
}

int main(void) {
    unsigned rpm, n, legs=0;
    while (scanf("%u%u", &rpm, &n) == 2) {
        ++legs;
        check(!leg(legs, rpm, n));
    }
    check(feof(stdin) && legs==10 && renewals==1316 && vectors==622);
    check(projected_turns==48u*39u*3u && sweeps==1170 && no_proof==1170 && injections==50);
    printf("PASS EN1 CAN replay: %u legs, %u bus events, %u PE, %u ms linked checks\n",
           legs,frames,renewals,checked);
    printf("PASS PV replay: %u vectors, %u phase/delay patterns, %u modelled reversals, "
           "%u withheld-proof patterns, %u fault injections\n",
           vectors,sweeps,projected_turns,no_proof,injections);
    return 0;
}
