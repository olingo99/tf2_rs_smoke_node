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

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();

    // Frames: we will lookup target <- source (same as tf2_ros tools)
    let target = parse_arg_value(&args, "--target", "map");
    let source = parse_arg_value(&args, "--source", "base_link");
    let timeout_sec = parse_arg_f64(&args, "--timeout-sec", 5.0);

    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("tf2_rs_smoke_lookup")?;

    // Keep 10s of TF in the buffer (adjust as you like)
    let buffer = BufferCore::new(Duration::from_secs(10));
    // Listener must stay alive (don’t drop it)
    let _listener = TransformListener::new(&node, buffer.clone())?;

    let deadline = Instant::now() + Duration::from_secs_f64(timeout_sec);
    while Instant::now() < deadline {
        // Spin a bit to receive /tf and /tf_static
        let spin_res = executor.spin(
            SpinOptions::spin_once().timeout(Duration::from_millis(50))
        );

        if let Err(e) = spin_res.first_error() {
            if format!("{e:?}").contains("Timeout") {
                // ignore
            } else {
                return Err(Box::new(e));
            }
        }

        if let Ok(tf) = buffer.lookup_transform(&target, &source, LookupTime::Latest) {
            println!("OK: got transform {} <- {} : {:?}", target, source, tf);
            return Ok(());
        }
    }

    eprintln!("TIMEOUT: no transform {} <- {} within {}s", target, source, timeout_sec);
    std::process::exit(2);
}
