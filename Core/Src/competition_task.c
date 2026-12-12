#include "competition_task.h"
#include <string.h>

/* 2027 preliminary round: two batches, the same three distinct colors.
 * The fourth group specifies processing positions ONLY. */
bool CompetitionTask_Parse(CompetitionTask *out, const uint8_t *data, size_t len)
{
    if (!out || !data || len != TASK_CODE_LEN ||
        data[3] != '+' || data[7] != '+' || data[11] != '+') return false;

    CompetitionTask next = {0};
    uint8_t base[7] = {0};
    for (unsigned b = 0; b < TASK_BATCHES; ++b) {
        unsigned colors = 0, slots = 0;
        for (unsigned i = 0; i < TASK_ITEMS; ++i) {
            unsigned c = data[8*b+i], p = data[8*b+4+i];
            if (c < '1' || c > '6' || p < '1' || p > '3') return false;
            c -= '0';
            p -= '0';
            if ((colors & (1u << c)) || (slots & (1u << p))) return false;
            colors |= 1u << c;
            slots |= 1u << p;
            if (b == 0) base[c] = (uint8_t)p;
            if (!base[c]) return false;
            next.batch[b][i] = (TaskItem){c, p, base[c], b+1};
        }
    }
    memcpy(next.code, data, TASK_CODE_LEN);
    *out = next;
    return true;
}

bool CompetitionTask_Transfer(const CompetitionTask *task, unsigned index, TaskTransfer *out)
{
    if (!task || !task->code[0] || !out || index >= TASK_TRANSFERS) return false;
    unsigned b = index / (4 * TASK_ITEMS), i = index % TASK_ITEMS;
    const TaskItem item = task->batch[b][i];
    const uint8_t carrier = (uint8_t)(i + 1);
    TaskTransfer step = {.batch = (uint8_t)(b+1), .color = item.color};
    switch ((index / TASK_ITEMS) % 4) {
    case 0:
        step.from = ZONE_SOURCE; /* selected by color, no fixed position */
        step.to = ZONE_CARRIER;
        step.to_slot = carrier;
        break;
    case 1:
        step.from = ZONE_CARRIER;
        step.from_slot = carrier;
        step.to = ZONE_PROCESS;
        step.to_slot = item.processing_slot;
        break;
    case 2:
        step.from = ZONE_PROCESS;
        step.from_slot = item.processing_slot;
        step.to = ZONE_CARRIER;
        step.to_slot = carrier;
        break;
    default:
        step.from = ZONE_CARRIER;
        step.from_slot = carrier;
        step.to = ZONE_STORAGE;
        step.to_slot = item.storage_slot;
        step.layer = item.layer;
        break;
    }
    *out = step;
    return true;
}
