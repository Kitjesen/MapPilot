//! Operator-friendly MCAP sensor replay entrypoint (`ltplay`), preferring raw estimator inputs.

#[path = "lingtu_dds_player.rs"]
#[allow(dead_code)]
mod player;

fn main() -> std::process::ExitCode {
    player::run_player_cli(true)
}
