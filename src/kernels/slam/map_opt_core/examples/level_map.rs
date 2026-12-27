use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

use lingtu_map_opt_core::pipeline::level_map_bundle;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    if args.len() < 3 {
        eprintln!("usage: level_map <src_map_dir> <out_map_dir> [prior_weight]");
        return ExitCode::from(2);
    }
    let src = PathBuf::from(&args[1]);
    let out = PathBuf::from(&args[2]);
    let weight = args
        .get(3)
        .and_then(|s| s.parse::<f64>().ok())
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(1.0 / (0.025_f64.powi(2)));
    match level_map_bundle(&src, &out, weight) {
        Ok((n_priors, n_revisits, rep)) => {
            println!(
                "OK priors={n_priors} revisits={n_revisits} iters={} cost={:.4}->{:.4}",
                rep.iterations, rep.initial_cost, rep.final_cost
            );
            ExitCode::SUCCESS
        }
        Err(err) => {
            eprintln!("ERR: {err}");
            ExitCode::FAILURE
        }
    }
}
