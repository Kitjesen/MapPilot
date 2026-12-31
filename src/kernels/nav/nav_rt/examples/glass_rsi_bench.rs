//! Online closed-loop glass evaluation benchmark runner (G1..G18).
//!
//! Runs the exact scenario suite shared with `tests/glass_eval.rs` and prints
//! a compact Markdown summary table.

#[allow(dead_code)]
#[path = "../tests/integration/glass_eval.rs"]
mod suite;

fn main() {
    let scenarios = suite::build_scenarios();
    println!("| scenario | mode | reached | collisions | min_clr_m | glass_segs | final_segs | fp_segs | glass_p99_us | step_p99_us | final_xy |");
    println!("| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |");
    for sc in &scenarios {
        let m = suite::run_scenario(sc);
        println!(
            "| {} | {} | {} | {} | {:.3} | {} | {} | {} | {} | {} | ({:.2}, {:.2}) |",
            m.id,
            m.mode,
            m.reached,
            m.collisions,
            m.min_clr_m,
            m.glass_segs,
            m.final_glass_segs,
            m.fp_segs,
            m.glass_p99_us,
            m.step_p99_us,
            m.final_x,
            m.final_y
        );
    }
}
