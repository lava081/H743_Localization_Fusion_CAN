#include "boot_request.h"
#include "stm32h743xx.h"
#define REQUEST_MAGIC UINT32_C(0x37424c52)
static uint32_t checksum(const uint32_t *p)
{
  uint32_t x=UINT32_C(0x8cf14d29);
  for(unsigned i=0;i<7;i++)x=(x<<5|x>>27)^p[i];
  return x;
}
static int backup_access(void)
{
  RCC->APB4ENR|=RCC_APB4ENR_RTCAPBEN;(void)RCC->APB4ENR;
  PWR->CR1|=PWR_CR1_DBP;
  for(unsigned i=0;i<1024;i++)if(PWR->CR1&PWR_CR1_DBP)return 1;
  return 0;
}
void boot_request_reset(void)
{
  /* BKP0..7 exclusively hold the checked one-shot marker, BKP8 retains reset
   * cause. No RTC clock source, calendar, PPS or backup-domain reset changes.
   * Backup registers avoid reading uninitialized SRAM ECC on first SWD reset. */
  __disable_irq();
  if(backup_access()) {
    uint32_t p[8]={REQUEST_MAGIC,~REQUEST_MAGIC,1,0,0,0,0,0};p[7]=checksum(p);
    volatile uint32_t *m=&RTC->BKP0R;
    /* Commit magic last, after invalidating any prior marker. */
    m[0]=0;for(unsigned i=1;i<8;i++)m[i]=p[i];__DSB();m[0]=p[0];
    __DSB();
  }
  __DSB();__ISB();NVIC_SystemReset();for(;;){}
}
uint8_t boot_request_consume(void)
{
  uint32_t reset=RCC->RSR;uint8_t accepted=0;
  if(backup_access()) {
    volatile uint32_t *m=&RTC->BKP0R;
    if((reset&RCC_RSR_SFTRSTF) && !(reset&(RCC_RSR_PORRSTF|RCC_RSR_BORRSTF))) {
      uint32_t p[8];for(unsigned i=0;i<8;i++)p[i]=m[i];
      accepted=p[0]==REQUEST_MAGIC && p[1]==~REQUEST_MAGIC && p[2]==1 &&
        !p[3] && !p[4] && !p[5] && !p[6] && p[7]==checksum(p);
    }
    for(unsigned i=0;i<8;i++)m[i]=0;
    RTC->BKP8R=reset;__DSB();
  }
  /* Prior flags preserved at BKP8R before clearing, so a prior POR does not
   * suppress a later genuine software-reset request indefinitely. */
  RCC->RSR|=RCC_RSR_RMVF;return accepted;
}

void boot_request_record_diagnostic(uint32_t code)
{if(backup_access()){RTC->BKP9R=code;__DSB();}}
