#include "openmv.h"
#include <assert.h>
#include <stdio.h>
typedef struct {uint8_t bytes[64]; unsigned n; bool fail;} tx_t;
static bool tx(void *ctx,uint8_t b){tx_t*t=ctx;if(t->fail)return false;assert(t->n<64);t->bytes[t->n++]=b;return true;}
static void feed(openmv_t*s,const uint8_t*p,size_t n,uint32_t ms){for(size_t i=0;i<n;i++)openmv_feed(s,p[i],ms);}
static void test_duplicate_ready_does_not_rewind_capture(void)
{
    openmv_t s;
    tx_t t = {0};
    const uint8_t ready[] = {255, 'R', 'P', 'D', 'A', 'R', 'T'};
    openmv_init(&s, tx, &t);
    assert(openmv_begin(&s, 0x11, 0));
    feed(&s, ready, sizeof(ready), 10);
    assert(openmv_start_capture(&s, 20));
    /* A mode retransmission queued during H7 initialization may produce
     * another READY after F411 already sent AB. It must not cancel the timer. */
    feed(&s, ready, sizeof(ready), 30);
    assert(s.state == OMV_WAKE_WAIT);
    openmv_tick(&s, 120);
    assert(s.state == OMV_STREAM && t.bytes[t.n - 1U] == 0x55U);
    feed(&s, ready, sizeof(ready), 130);
    assert(s.state == OMV_STREAM);
    openmv_tick(&s, 2621);
    assert(s.state == OMV_COMPLETE);
    feed(&s, ready, sizeof(ready), 2630);
    assert(s.state == OMV_COMPLETE);
    assert(openmv_begin(&s, 0x11, 3000));
    openmv_tick(&s, 11001);
    assert(s.state == OMV_TIMEOUT);
    feed(&s, ready, sizeof(ready), 11010);
    assert(s.state == OMV_TIMEOUT);
    assert(openmv_begin(&s, 0x11, 11020));
    feed(&s, ready, sizeof(ready), 11030);
    assert(s.state == OMV_READY);
    assert(s.ignored_ready_packets == 4U && s.ready_packets == 6U);
    assert(openmv_state_name(OMV_STREAM)[0] == 'S');
}
int main(void)
{
    test_duplicate_ready_does_not_rewind_capture();
    openmv_t s; tx_t t={0}; const uint8_t ready[]={255,'R','P','D','A','R','T'};
    const uint8_t blob[]={255,1,0,0,20,30,40};
    openmv_init(&s,tx,&t);assert(!openmv_begin(&s,0,0));assert(openmv_begin(&s,0x11,0));
    assert(t.bytes[0]==0x11);openmv_tick(&s,501);assert(t.n==2);
    feed(&s,ready,7,1600);assert(s.state==OMV_READY&&s.ready_packets==1);
    assert(openmv_start_capture(&s,1700));assert(t.bytes[2]==0xAB);
    openmv_tick(&s,1800);assert(t.bytes[3]==0x55&&s.state==OMV_STREAM);
    feed(&s,blob,7,1900);assert(s.observation.x==256&&s.observation.y==20);
    assert(s.observation.center_x==271.0f&&s.observation.fresh);
    openmv_tick(&s,2051);assert(!s.observation.fresh);
    const uint8_t bad[]={255,255,255,255,255,0,0};feed(&s,bad,7,2100);assert(s.invalid_packets!=0);
    openmv_tick(&s,2200);feed(&s,blob,7,2201);assert(s.packets==2);
    openmv_rx_gap(&s);assert(s.count==0&&!s.observation.fresh);
    openmv_tick(&s,4401);assert(s.state==OMV_COMPLETE);
    openmv_begin(&s,0x22,UINT32_MAX-200U);openmv_tick(&s,300);assert(s.state==OMV_WAIT_READY);
    openmv_tick(&s,9000);assert(s.state==OMV_TIMEOUT);
    t.fail=true;assert(!openmv_begin(&s,0x11,10000)&&s.tx_errors==1);
    t.fail=false;feed(&s,ready,7,10010);t.fail=true;
    assert(!openmv_start_capture(&s,10020)&&s.state==OMV_READY);
    t.fail=false;assert(openmv_start_capture(&s,10030));t.fail=true;
    openmv_tick(&s,10130);assert(s.state==OMV_TIMEOUT);
    t.fail=false;assert(openmv_begin(&s,0x11,11000));feed(&s,ready,7,11000);assert(openmv_start_capture(&s,11001));openmv_tick(&s,11101);
    const uint8_t ff_payload[]={255,0,255,0,100,10,10};
    feed(&s,ff_payload,7,11110);feed(&s,blob,7,11111);assert(s.observation.x==256);
    feed(&s,ready,7,11112);assert(s.state==OMV_STREAM&&!s.observation.fresh);
    assert(openmv_begin(&s,0x11,11113));feed(&s,ready,7,11114);
    assert(openmv_start_capture(&s,11200));openmv_tick(&s,11300);openmv_tick(&s,14000);
    assert(s.state==OMV_COMPLETE&&!s.observation.fresh);
    puts("openmv tests passed");return 0;
}
