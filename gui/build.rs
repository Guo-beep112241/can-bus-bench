fn main() {
    #[cfg(windows)]
    {
        let mut resource = winres::WindowsResource::new();
        resource.set_icon("../packaging/icon.ico");
        resource
            .compile()
            .expect("compile the Windows icon resource");
    }
}
