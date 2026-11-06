#[path = "../build.rs"]
mod layout;
fn main() {
    layout::image("boot");
}
