#![no_std]
#![no_main]
#[cortex_m_rt::entry]
fn main() -> ! {
    match h743_platform::boot::Board::new_with_probe() {
        Ok((mut board, _ports)) => h743_app_b::run(&mut board, |_| None),
        Err(_) => h743_platform::boot::reset_to_boot(),
    }
}
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    h743_platform::boot::reset_to_boot()
}
