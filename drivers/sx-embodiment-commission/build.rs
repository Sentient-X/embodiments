fn main() {
    #[cfg(feature = "live-imitation")]
    {
        println!("cargo:rerun-if-changed=allisa_native.proto");
        prost_build::compile_protos(&["allisa_native.proto"], &["."])
            .expect("compile the attended learner protocol");
    }
}
