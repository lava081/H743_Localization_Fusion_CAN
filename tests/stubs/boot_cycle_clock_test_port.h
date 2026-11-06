#ifndef BOOT_CYCLE_CLOCK_TEST_PORT_H
#define BOOT_CYCLE_CLOCK_TEST_PORT_H
#include <stdint.h>
typedef struct {volatile uint32_t DEMCR;} boot_test_debug_t;
typedef struct {volatile uint32_t CTRL,CYCCNT,LAR,LSR;} boot_test_dwt_t;
extern boot_test_debug_t boot_test_debug;
extern boot_test_dwt_t boot_test_dwt;
void boot_test_cycle_nop(void);
#define CoreDebug (&boot_test_debug)
#define DWT (&boot_test_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk (UINT32_C(1)<<24)
#define DWT_CTRL_NOCYCCNT_Msk (UINT32_C(1)<<25)
#define DWT_CTRL_CYCCNTENA_Msk UINT32_C(1)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#define __NOP() boot_test_cycle_nop()
#endif
