#[path = "../build.rs"]
mod layout;
fn main() {
    layout::image("app_a");
}
