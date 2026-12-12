/* Real USART2 producer + PiLink consumer. No HAL, serial port or board. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define __MAIN_H
#define USART1 1
#define USART2 2
#define USART3 3
#define USART6 6
#define HAL_OK 0
#define HAL_UART_STATE_BUSY_RX 1
typedef struct { unsigned Instance, TxXferSize, RxState, hdmarx; } UART_HandleTypeDef;
UART_HandleTypeDef huart1={.Instance=USART1},huart2={.Instance=USART2};
#define __HAL_DMA_GET_COUNTER(h) (h)
static int io(UART_HandleTypeDef *u,uint8_t *data,unsigned n){
    (void)u;(void)data;(void)n;return HAL_OK;
}
#define HAL_UART_Transmit_IT io
#define HAL_UART_Receive_IT io
#define HAL_UART_Receive_DMA io
void Tjc6_Error(void){}
void Tjc6_TxComplete(void){}
void NavIo_UartError(UART_HandleTypeDef *u){(void)u;}
uint32_t HAL_GetTick(void){return 0;}
#define stats uart_stats
#include "../Core/Src/uart_io.c"
#undef stats
#include "../Core/Src/pi_link.c"
static unsigned delivered;
static void accept(const uint8_t *data){
    assert(!memcmp(data,"452+321+254+312",15));delivered++;
}
int main(void){
    UartIo_Init();
    for(unsigned n=0;n<=PI_DMA_SIZE;++n){
        huart2.hdmarx=n;
        assert(Pi_DmaWritePos()==(PI_DMA_SIZE-n)%PI_DMA_SIZE);
    }
    huart2.hdmarx=18;
    PiLink_Init(accept);
    memcpy(pi_dma_buf+PI_DMA_SIZE-18,"\xA5\x01" "452+321+254+312" "\x5A",18);
    huart2.hdmarx=0;PiLink_Service();
    huart2.hdmarx=PI_DMA_SIZE;PiLink_Service();
    assert(delivered==1 && PiLink_Stats()->bytes==18);
    puts("PASS: USART2 NDTR zero and reload deliver exactly one Pi frame");
    return 0;
}

