use std::time::{Duration, Instant};

use rclrs::*;
use tf2_rs::*;

type Pointcloud = sensor_msgs::msg::PointCloud2;

fn parse_arg_value(args: &[String], key: &str, default: &str) -> String {
    args.iter()
        .position(|a| a == key)
        .and_then(|i| args.get(i + 1))
        .cloned()
        .unwrap_or_else(|| default.to_string())
}

fn parse_arg_f64(args: &[String], key: &str, default: f64) -> f64 {
    args.iter()
        .position(|a| a == key)
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(default)
}

fn f32_from_bytes_le(b: &[u8]) -> f32 {
    let arr: [u8; 4] = b.try_into().expect("slice len 4");
    f32::from_le_bytes(arr)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let target = parse_arg_value(&args, "--target", "map");
    let timeout_sec = parse_arg_f64(&args, "--timeout-sec", 5.0);

    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("tf2_rs_smoke_pointcloud_transform")?;

    // TF buffer + listener (must stay alive)
    let buffer = BufferCore::new(Duration::from_secs(10));
    let _listener = TransformListener::new(&node, buffer.clone())?;

    // We’ll receive one cloud on /cloud_in, transform it, and exit.
    let got_cloud = std::sync::Arc::new(std::sync::Mutex::new(None::<Pointcloud>));
    let got_cloud_cb = got_cloud.clone();

    let _sub = node.create_subscription::<Pointcloud, _>(
        "/cloud_in",
        move |msg: Pointcloud| {
            *got_cloud_cb.lock().unwrap() = Some(msg);
        },
    )?;

    let deadline = Instant::now() + Duration::from_secs_f64(timeout_sec);
    while Instant::now() < deadline {
        executor
            .spin(SpinOptions::spin_once().timeout(Duration::from_millis(50)))
            .first_error()
            .ok();

        // Wait until we got the input cloud
        let msg_opt = got_cloud.lock().unwrap().take();
        let Some(msg) = msg_opt else {
            continue;
        };

        // Lookup transform target <- source_frame
        let tf = match buffer.lookup_transform(&target, &msg.header.frame_id, LookupTime::Latest) {
            Ok(t) => t,
            Err(e) => {
                eprintln!("No transform yet: {e}");
                // put message back so we can try again
                *got_cloud.lock().unwrap() = Some(msg);
                continue;
            }
        };

        // Transform using your repo’s API (PointCloud2::apply_transform)
        let out = match msg.apply_transform(&tf) {
            Ok(o) => o,
            Err(e) => {
                eprintln!("transform_pointcloud2 failed: {e:?}");
                std::process::exit(2);
            }
        };

        // Validate the first point is approx (1,2,3).
        // We will publish a cloud with a single point at (0,0,0).
        // After applying map<-base_link with translation (1,2,3), expect (1,2,3).
        if out.data.len() < 12 {
            eprintln!("Bad cloud: data too short (len={})", out.data.len());
            std::process::exit(2);
        }

        let x = f32_from_bytes_le(&out.data[0..4]) as f64;
        let y = f32_from_bytes_le(&out.data[4..8]) as f64;
        let z = f32_from_bytes_le(&out.data[8..12]) as f64;

        let ok = (x - 1.0).abs() < 1e-3 && (y - 2.0).abs() < 1e-3 && (z - 3.0).abs() < 1e-3;
        if ok {
            println!("OK: transformed point -> ({x:.3}, {y:.3}, {z:.3}) in {}", out.header.frame_id);
            return Ok(());
        } else {
            eprintln!("BAD: got ({x}, {y}, {z}), expected approx (1,2,3)");
            std::process::exit(2);
        }
    }

    eprintln!("TIMEOUT: no successful transform within {}s", timeout_sec);
    std::process::exit(2);
}
