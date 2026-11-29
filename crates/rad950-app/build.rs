fn main() {
    #[cfg(windows)]
    {
        println!("cargo:rerun-if-changed=../../installer/rad950.ico");
        let mut res = winres::WindowsResource::new();
        res.set_icon("../../installer/rad950.ico");
        res.set("ProductName", "RAD-950");
        res.set("FileDescription", "RAD-950 HF Weak-Signal Digital Transceiver");
        if let Err(e) = res.compile() {
            println!("cargo:warning=winres icon embedding failed: {e}");
        }
    }
}
