#include "app_boot_enter.h"
#include "../AppB/service_budget.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef struct {wire_v3_header_t h;uint8_t payload[32];size_t n;unsigned sends;uint8_t reject;} link_t;
static int send_ack(const wire_v3_header_t *h,const uint8_t *p,size_t n,void *user)
{link_t *l=user;l->sends++;if(l->reject)return 0;l->h=*h;l->n=n;memcpy(l->payload,p,n);return 1;}
static wire_v3_frame_t request(uint8_t bytes[18],uint8_t nonce,uint32_t id)
{
  wire_payload_boot_enter_req_t p;memset(p.request_nonce,nonce,16);
  wire_v3_frame_t f={.header={.kind=WIRE_KIND_BOOT_ENTER_REQ,.attempt_sequence=id},.payload=bytes};
  memset(f.header.boot_id,7,16);f.payload_length=(uint16_t)wire_schema_encode_boot_enter_req(bytes,18,&p);return f;
}
static wire_v3_frame_t completed(link_t *l)
{wire_v3_frame_t f={.header=l->h,.payload=l->payload,.payload_length=(uint16_t)l->n};return f;}
int main(void)
{
  app_b_service_budget_t budget={0};
  assert(!app_b_rx_gap(&budget,APP_B_RX_GAP_CYCLES));
  assert(app_b_rx_gap(&budget,APP_B_RX_GAP_CYCLES+1U)&&budget.rx_gap_exceeded==1);
  app_b_task_elapsed(&budget,APP_B_TASK_CYCLES);assert(!budget.task_suspended);
  app_b_task_elapsed(&budget,APP_B_TASK_CYCLES+1U);assert(budget.task_suspended&&budget.task_exceeded==1);
  app_boot_enter_t s;app_boot_enter_init(&s);link_t link={0};uint8_t bytes[18],boot[16];memset(boot,7,16);
  assert(app_boot_enter_boot_ready(boot,1)&&!app_boot_enter_boot_ready(boot,0));
  uint8_t empty_boot[16]={0};assert(!app_boot_enter_boot_ready(empty_boot,1));
  wire_v3_frame_t f=request(bytes,1,3);
  assert(app_boot_enter_consume(&s,&f,boot,0,10) && !s.pending);
  boot[0]=8;app_boot_enter_consume(&s,&f,boot,1,10);assert(!s.pending);boot[0]=7;
  f.payload_length--;app_boot_enter_consume(&s,&f,boot,1,10);assert(!s.pending);f.payload_length++;
  assert(app_boot_enter_consume(&s,&f,boot,1,UINT32_MAX-100U)&&s.pending);
  app_boot_enter_service(&s,UINT32_MAX-90U,send_ack,&link);assert(s.queued&&link.sends==1);
  app_boot_enter_consume(&s,&f,boot,1,UINT32_MAX-80U);
  app_boot_enter_service(&s,UINT32_MAX-70U,send_ack,&link);assert(link.sends==1&&!app_boot_enter_take_reset(&s));
  wire_v3_frame_t ack=completed(&link);ack.header.attempt_sequence++;
  app_boot_enter_completed(&s,&ack,1,UINT32_MAX-60U);assert(!app_boot_enter_take_reset(&s));
  ack.header.attempt_sequence--;app_boot_enter_completed(&s,&ack,1,50);
  assert(app_boot_enter_take_reset(&s)&&!app_boot_enter_take_reset(&s));
  app_boot_enter_consume(&s,&f,boot,1,60);assert(!s.pending); /* Retired nonce. */
  f=request(bytes,2,4);app_boot_enter_consume(&s,&f,boot,1,100);
  link.reject=1;app_boot_enter_service(&s,200,send_ack,&link);assert(!s.queued);
  app_boot_enter_service(&s,600,send_ack,&link);assert(!s.pending&&s.timeouts==1);
  link.reject=0;f=request(bytes,3,5);app_boot_enter_consume(&s,&f,boot,1,700);
  app_boot_enter_service(&s,701,send_ack,&link);wire_v3_frame_t current=completed(&link);
  app_boot_enter_completed(&s,&ack,1,710);assert(!app_boot_enter_take_reset(&s)); /* Prior actual TC cannot satisfy new request. */
  app_boot_enter_completed(&s,&current,0,710);assert(!s.pending&&!app_boot_enter_take_reset(&s));
  f=request(bytes,4,6);app_boot_enter_consume(&s,&f,boot,1,800);
  app_boot_enter_service(&s,801,send_ack,&link);current=completed(&link);
  app_boot_enter_completed(&s,&current,1,1300);assert(!s.pending&&!app_boot_enter_take_reset(&s));
  for(unsigned i=5;i<=3U*APP_BOOT_ENTER_HISTORY;i++) {
    f=request(bytes,(uint8_t)i,i+10);app_boot_enter_consume(&s,&f,boot,1,2000+i*1000);
    assert(s.pending);app_boot_enter_service(&s,2500+i*1000,send_ack,&link);assert(!s.pending);
  }
  f=request(bytes,100,100);app_boot_enter_consume(&s,&f,boot,1,100000);assert(s.pending);
  app_boot_enter_service(&s,100001,send_ack,&link);current=completed(&link);
  app_boot_enter_completed(&s,&current,1,100002);assert(app_boot_enter_take_reset(&s));
  /* Counter/session reconstruction invalidates an accepted old request before
   * any old physical completion can authorize a reset. Main performs this
   * init in its wire_session rotation branch, alongside output invalidation. */
  app_boot_enter_init(&s);f=request(bytes,101,101);
  app_boot_enter_consume(&s,&f,boot,1,200000);
  app_boot_enter_service(&s,200001,send_ack,&link);ack=completed(&link);
  app_boot_enter_init(&s);boot[0]=9;
  app_boot_enter_completed(&s,&ack,1,200002);assert(!app_boot_enter_take_reset(&s));
  f=request(bytes,102,102);f.header.boot_id[0]=9;
  app_boot_enter_consume(&s,&f,boot,1,200003);assert(s.pending);
  app_boot_enter_service(&s,200004,send_ack,&link);current=completed(&link);
  app_boot_enter_completed(&s,&current,1,200005);assert(app_boot_enter_take_reset(&s));
  puts("runtime boot entry: session, protobuf, replay, TC, deadline and wrap passed");return 0;
}
