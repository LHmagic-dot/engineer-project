#ifndef COMPETITION_TASK_H
#define COMPETITION_TASK_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { TASK_CODE_LEN = 15, TASK_BATCHES = 2, TASK_ITEMS = 3 };
typedef struct {
    uint8_t color, processing_slot, storage_slot, layer;
} TaskItem;

typedef struct {
    char code[TASK_CODE_LEN + 1];
    TaskItem batch[TASK_BATCHES][TASK_ITEMS]; /* QR order, positions are 1-based */
} CompetitionTask;

/* Fixed-length binary payload. Invalid input never overwrites a valid plan. */
bool CompetitionTask_Parse(CompetitionTask *out, const uint8_t *data, size_t len);

/* A logical transfer is one pick and one placement, not a motor command.
 * Carrier slot is abstract pick order, not a calibrated turntable index. */
typedef enum { ZONE_SOURCE, ZONE_CARRIER, ZONE_PROCESS, ZONE_STORAGE } TaskZone;
typedef struct {
    TaskZone from, to;
    uint8_t batch, color, from_slot, to_slot, layer;
} TaskTransfer;
enum { TASK_TRANSFERS = TASK_BATCHES * 4 * TASK_ITEMS };
bool CompetitionTask_Transfer(const CompetitionTask *task, unsigned index, TaskTransfer *out);
#endif
