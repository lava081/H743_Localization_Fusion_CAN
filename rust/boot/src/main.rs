#![no_std]
#![no_main]
#[cortex_m_rt::entry]
fn main() -> ! {
    match h743_platform::boot::Board::new() {
        Ok(mut board) => h743_boot::run(&mut board),
        Err(error) => h743_platform::boot::init_failed(error),
    }
}
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        cortex_m::asm::wfi()
    }
}
