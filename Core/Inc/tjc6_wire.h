#ifndef TJC6_WIRE_H
#define TJC6_WIRE_H
#include <stddef.h>
#include <stdint.h>
typedef struct {uint8_t bytes[160];uint16_t size,expected;uint8_t ff,overflow;} tjc6_reply_t;
size_t tjc6_encode(uint8_t *out,size_t capacity,const char *command);
void tjc6_reply_clear(tjc6_reply_t *r);
int tjc6_feed(tjc6_reply_t *r,uint8_t byte);
#endif
