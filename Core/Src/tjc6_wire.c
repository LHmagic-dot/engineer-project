#include "tjc6_wire.h"
#include <string.h>
size_t tjc6_encode(uint8_t *out,size_t capacity,const char *command){
    if(!out || !command)return 0;
    size_t n=0;
    while(command[n]){
        if((unsigned char)command[n]<32 || (unsigned char)command[n]>126 || n>=capacity || capacity-n<4)return 0;
        n++;
    }
    if(!n || capacity<n+3)return 0;
    memcpy(out,command,n);memset(out+n,255,3);return n+3;
}
void tjc6_reply_clear(tjc6_reply_t *r){memset(r,0,sizeof *r);}
int tjc6_feed(tjc6_reply_t *r,uint8_t byte){
    if(r->overflow){
        r->ff=byte==255 ? (uint8_t)(r->ff+1) : 0;
        return r->ff==3;
    }
    if(!r->size){
        if(byte==0x71)r->expected=8;
        else if(byte==0x65)r->expected=7;
        else if(byte==0x66)r->expected=5;
        else if(byte<0x25 || byte==0x86 || byte==0x87 || byte==0x88)r->expected=4;
    }
    if(r->size>=sizeof r->bytes){r->overflow=1;r->ff=byte==255 ? 1 : 0;return 0;}
    r->bytes[r->size++]=byte;
    if(r->expected){
        if(r->size<r->expected)return 0;
        return r->bytes[r->size-1]==255 && r->bytes[r->size-2]==255 && r->bytes[r->size-3]==255;
    }
    r->ff=byte==255 ? (uint8_t)(r->ff+1) : 0;
    return r->ff==3;
}
