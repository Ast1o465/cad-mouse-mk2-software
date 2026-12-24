use hidapi::HidApi;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let api = HidApi::new()?;
    for dev in api.device_list() {
        println!(
            "VID:PID={:04x}:{:04x} page=0x{:04x} usage=0x{:04x} iface={} product={:?} mfg={:?} serial={:?} path={}",
            dev.vendor_id(),
            dev.product_id(),
            dev.usage_page(),
            dev.usage(),
            dev.interface_number(),
            dev.product_string(),
            dev.manufacturer_string(),
            dev.serial_number(),
            dev.path().to_string_lossy(),
        );
    }
    Ok(())
}
