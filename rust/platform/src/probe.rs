//! APP_B owns these three sensor UARTs exclusively, without DMA or interrupts.
//! The host remains owned by `boot::Board`; no method here addresses USART1.
use crate::board::{modify, read, uart_byte, write};
use embassy_stm32::{
    mode::Blocking,
    usart::{Uart, UartRx},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    GnssA,
    GnssB,
    Imu,
}
impl Port {
    fn base(self) -> usize {
        match self {
            Self::GnssA => 0x4000_4400,
            Self::GnssB => 0x4000_4800,
            Self::Imu => 0x4001_1400,
        }
    }
}

/// Created from the same HAL peripheral acquisition as the maintenance board.
/// Holding the HAL objects retains their unique pins, clocks and UART ownership.
pub struct Ports {
    _a: Uart<'static, Blocking>,
    _b: Uart<'static, Blocking>,
    _imu: UartRx<'static, Blocking>,
}
impl Ports {
    pub(crate) fn new(
        a: Uart<'static, Blocking>,
        b: Uart<'static, Blocking>,
        imu: UartRx<'static, Blocking>,
    ) -> Self {
        Self {
            _a: a,
            _b: b,
            _imu: imu,
        }
    }
    pub fn disable(&mut self, port: Port) {
        // Sole UART owner. A switch is only started after physical TX completion.
        unsafe { modify(port.base(), 1, 0) }
    }
    pub fn disabled(&self, port: Port) -> bool {
        unsafe { read(port.base() + 0x1c) & ((1 << 21) | (1 << 22)) == 0 }
    }
    pub fn enable_at(&mut self, port: Port, baud: u32) {
        // Board::new_with_probe uses reset-default HSI64/APB /1 and UART kernel
        // clocks, never runtime PLL clocks. All supported candidates use OVER16.
        // The caller has observed both ACKs low and owns no active TX or DMA.
        let base = port.base();
        unsafe {
            write(base + 0x0c, (64_000_000 + baud / 2) / baud);
            write(base + 0x2c, 0); // PRESC /1
            write(base + 0x18, 1 << 3); // RQR.RXFRQ: discard prior-candidate RX FIFO/RDR
            write(base + 0x20, 15); // clear stale receive errors
            modify(base, 1 << 15, 1); // OVER8=0, UE=1
        }
    }
    pub fn enabled(&self, port: Port) -> bool {
        let expected = if port == Port::Imu {
            1 << 22
        } else {
            (1 << 21) | (1 << 22)
        };
        unsafe { read(port.base() + 0x1c) & expected == expected }
    }
    pub fn read(&mut self, port: Port) -> Option<Result<u8, ()>> {
        let result = uart_byte(port.base());
        if matches!(result, Some(Err(()))) {
            // A receive discontinuity must not leave the broken frame queued.
            unsafe { write(port.base() + 0x18, 1 << 3) }
        }
        result
    }
    pub fn try_write(&mut self, port: Port, byte: u8) -> bool {
        if port == Port::Imu {
            return false;
        }
        let base = port.base();
        // TDR belongs solely to this object; no sensor DMA is configured.
        unsafe {
            if read(base + 0x1c) & (1 << 7) == 0 {
                return false;
            }
            write(base + 0x28, byte as u32);
        }
        true
    }
    pub fn tx_complete(&self, port: Port) -> bool {
        unsafe { read(port.base() + 0x1c) & (1 << 6) != 0 }
    }
}
