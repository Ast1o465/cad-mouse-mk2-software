use hidapi::HidApi;
use std::time::{Duration, Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let api = HidApi::new()?;
    let dev_info = api
        .device_list()
        .find(|d| d.usage_page() == 0x0001 && d.usage() == 0x0008)
        .ok_or("CAD Mouse HID device not found")?;

    println!(
        "Opening {:04x}:{:04x} product={:?}",
        dev_info.vendor_id(),
        dev_info.product_id(),
        dev_info.product_string()
    );

    let device = dev_info.open_device(&api)?;
    let mut descriptor = [0u8; 256];
    match device.get_report_descriptor(&mut descriptor) {
        Ok(n) => {
            let bytes: Vec<String> = descriptor[..n].iter().map(|b| format!("{b:02X}")).collect();
            println!("descriptor n={n}: {}", bytes.join(" "));
        }
        Err(e) => println!("descriptor error: {e}"),
    }
    let mut buf = [0u8; 64];
    let start = Instant::now();
    let mut count = 0usize;

    while start.elapsed() < Duration::from_secs(5) && count < 20 {
        match device.read_timeout(&mut buf, 250) {
            Ok(0) => continue,
            Ok(n) => {
                let bytes: Vec<String> = buf[..n].iter().map(|b| format!("{b:02X}")).collect();
                println!("report n={n}: {}", bytes.join(" "));
                count += 1;
            }
            Err(e) => {
                println!("read error: {e}");
                break;
            }
        }
    }

    println!("read {count} report(s)");
    Ok(())
}
