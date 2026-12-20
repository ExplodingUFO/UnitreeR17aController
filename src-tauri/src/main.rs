#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

fn main() {
    let mut args = std::env::args_os().skip(1);
    if args.next().is_some_and(|arg| arg == "--bench-sim") {
        let Some(port) = args
            .next()
            .and_then(|arg| arg.to_str()?.parse::<u16>().ok())
            .filter(|_| args.next().is_none())
        else {
            eprintln!("Usage: unitree-r17a-controller --bench-sim <port>");
            std::process::exit(2);
        };
        if let Err(error) = unitree_controller_lib::run_simulator(port) {
            eprintln!("{error}");
            std::process::exit(1);
        }
        return;
    }
    unitree_controller_lib::run();
}
