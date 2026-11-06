/* Application commit metadata is reserved outside FLASH. */
MEMORY {
 FLASH : ORIGIN = 0x08020000, LENGTH = 1703904
 RAM : ORIGIN = 0x24000000, LENGTH = 512K
 DMA_RAM : ORIGIN = 0x30000000, LENGTH = 128K
}
_stack_start = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
 .dma (NOLOAD) : ALIGN(32) { __sdma = .; *(.dma .dma.*); . = ALIGN(32); __edma = .; } > DMA_RAM
}
/* cortex-m-rt defines __ebss after .bss; changing region there would make
 * Reset clear through the unmapped gap to D2 SRAM. .uninit boundary symbols
 * are inside that section, so this separate NOLOAD region belongs after it. */
INSERT AFTER .uninit;
ASSERT(SIZEOF(.dma) <= LENGTH(DMA_RAM), "DMA memory overflow");

ASSERT(__sbss == ADDR(.bss), "startup BSS start mismatch");
ASSERT(__ebss == ADDR(.bss) + SIZEOF(.bss), "startup BSS end escaped section");
ASSERT(__sdata == ADDR(.data), "startup DATA start mismatch");
ASSERT(__edata == ADDR(.data) + SIZEOF(.data), "startup DATA end escaped section");
ASSERT(__sbss >= ORIGIN(RAM) && __ebss <= ORIGIN(RAM) + LENGTH(RAM), "startup BSS outside AXI SRAM");
ASSERT(__sdata >= ORIGIN(RAM) && __edata <= ORIGIN(RAM) + LENGTH(RAM), "startup DATA outside AXI SRAM");
ASSERT(__suninit >= __ebss && __euninit <= ORIGIN(RAM) + LENGTH(RAM), "UNINIT outside AXI SRAM");
ASSERT(__sheap == __euninit && _stack_end == __euninit, "heap/stack boundary mismatch");
ASSERT(_stack_start == ORIGIN(RAM) + LENGTH(RAM), "MSP outside AXI SRAM");
ASSERT(__sdma == ADDR(.dma) && __edma == ADDR(.dma) + SIZEOF(.dma), "DMA section boundary mismatch");
ASSERT(__sdma >= ORIGIN(DMA_RAM) && __edma <= ORIGIN(DMA_RAM) + LENGTH(DMA_RAM), "DMA outside D2 SRAM1");
