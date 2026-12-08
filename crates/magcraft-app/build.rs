fn main() {
    #[cfg(windows)]
    {
        let mut r = winresource::WindowsResource::new();
        r.set_icon("../../packaging/windows/magcraft.ico");
        r.set("FileDescription", "MagCraft");
        r.set("ProductName", "MagCraft");
        if let Err(e) = r.compile() {
            println!("cargo:warning=icon resource skipped: {e}");
        }
    }
}
