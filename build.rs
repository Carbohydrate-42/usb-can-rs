//! Generates the zencan object dictionary for `examples/zencan_slave.rs`.
//!
//! Only enabled by the `zencan-example` feature, so normal builds of the
//! library don't pull in `zencan-build`.

fn main() {
    #[cfg(feature = "zencan-example")]
    {
        println!("cargo:rerun-if-changed=examples/zencan_node.toml");
        if let Err(e) = zencan_build::build_node_from_device_config(
            "ZENCAN_CONFIG",
            "examples/zencan_node.toml",
        ) {
            panic!("failed to generate zencan node code: {e:?}");
        }
    }
}
