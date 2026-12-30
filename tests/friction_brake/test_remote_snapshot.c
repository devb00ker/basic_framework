#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "remote_control.h"
#include "daemon.h"
/* Only the UART transport and daemon service are substituted. */
typedef struct { uint8_t recv_buff[21]; } USARTInstance;
typedef struct {
    void (*module_callback)(void);
    UART_HandleTypeDef *usart_handle;
    unsigned recv_buff_size;
} USART_Init_Config_s;
static USARTInstance test_uart;
static DaemonInstance test_watchdog;
USARTInstance *USARTRegister(USART_Init_Config_s *c);
void USARTServiceInit(USARTInstance *u);
#include "../../modules/remote/remote_control.c"

USARTInstance *USARTRegister(USART_Init_Config_s *c)
{ assert(c->recv_buff_size==21);return &test_uart; }
void USARTServiceInit(USARTInstance *u) { assert(u==&test_uart); }
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *c)
{
    test_watchdog=(DaemonInstance){.reload_count=c->reload_count};return &test_watchdog;
}
uint8_t DaemonIsOnline(DaemonInstance *d) { return d && d->temp_count>0; }
void DaemonReload(DaemonInstance *d) { d->temp_count=d->reload_count; }

static void bits(uint8_t *p,unsigned start,unsigned size,uint16_t value)
{
    for (unsigned i=0;i<size;++i) {
        const uint8_t mask=(uint8_t)(1u<<((start+i)%8));
        if ((value>>i)&1u) p[(start+i)/8]|=mask;
        else p[(start+i)/8]&=(uint8_t)~mask;
    }
}
static RemoteControlSnapshot frame(uint8_t mode,uint8_t pause,uint8_t left)
{
    memset(test_uart.recv_buff,0,21);
    test_uart.recv_buff[0]=0xa9;test_uart.recv_buff[1]=0x53;
    for (unsigned i=0;i<4;++i) bits(test_uart.recv_buff,16+i*11,11,1024);
    bits(test_uart.recv_buff,60,2,mode);bits(test_uart.recv_buff,62,1,pause);
    bits(test_uart.recv_buff,63,1,left);bits(test_uart.recv_buff,65,11,1024);
    const uint16_t crc=VT03CRC16(test_uart.recv_buff,19);
    test_uart.recv_buff[19]=(uint8_t)crc;test_uart.recv_buff[20]=(uint8_t)(crc>>8);
    RemoteControlRxCallback();
    RemoteControlSnapshot s;RemoteControlGetSnapshot(&s);return s;
}
int main(void)
{
    RemoteControlSnapshot s;RemoteControlGetSnapshot(&s);assert(!s.online);
    UART_HandleTypeDef handle={0};RemoteControlInit(&handle);
    s=frame(1,0,1);assert(s.online && s.mode==1 && !s.pause && s.custom_left && s.switch_right==RC_SW_MID);
    const uint32_t running=s.generation;
    s=frame(1,0,0);assert(s.generation==running && !s.custom_left); /* Normal release preserves brake generation. */
    s=frame(1,1,0);assert(s.pause && s.switch_right==RC_SW_UP && s.generation!=running);
    const uint32_t paused=s.generation;
    s=frame(1,0,0);assert(!s.pause && s.generation!=paused && s.generation!=running);
    const uint32_t unpaused=s.generation;
    s=frame(2,0,0);assert(s.mode==2 && s.switch_right==RC_SW_DOWN && s.generation!=unpaused);
    const uint32_t nav=s.generation;
    s=frame(1,0,0);assert(s.generation!=nav && s.generation!=unpaused);
    const uint32_t before_bad=s.generation;
    test_uart.recv_buff[20]^=1;RemoteControlRxCallback();RemoteControlGetSnapshot(&s);
    assert(s.generation==before_bad && vt03_crc_error_count==1);
    test_watchdog.temp_count=0;RCLostCallback(NULL);RemoteControlGetSnapshot(&s);
    assert(!s.online && s.generation!=before_bad);
    const uint32_t lost=s.generation;
    s=frame(1,0,0);assert(s.online && s.generation!=lost);
    const uint32_t reconnect=s.generation;
    RemoteControlInit(&handle);RemoteControlGetSnapshot(&s);assert(s.generation!=reconnect);
    rc_generation=UINT32_MAX;s=frame(0,0,0);assert(s.generation==1);
    puts("PASS: actual VT03 CRC/parser/live snapshot: release keeps generation; Pause/mode/loss/reinit advance it, bad CRC cannot change it, and wrap skips zero.");
    return 0;
}
