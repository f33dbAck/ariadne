use ariadne::board::{Board, Op};
use ariadne::design::{design, shrink, stray, Purpose, from_json, to_json, Options};
use std::io::{BufRead, Write};
use std::process::ExitCode;

const HELP: &str = "ariadne: calculates a circuit board layout from a circuit

  ariadne solve CIRCUIT.json [-o DESIGN.json] [--seed N] [--attempts N] [--threads N]
                                [--margin MM] [--steps N] [--block-attempts N]
      Places and routes the circuit. Exits with 1 if no valid layout is found.
      The circuit's blocks are laid out first, each in its own N tries, and then
      placed as single pieces. --block-attempts 0 lays everything out at once.
  ariadne shrink CIRCUIT.json [same options] [--for batch|prototype] [--harm-price X]
      Also makes the board as small and cheap as it can, treating the outline
      as the largest size allowed. More attempts give better boards.
      --for prototype keeps to the size range that is cheap to order singly.
      --harm-price also weighs the circuit's couplings, X mm2 per unit.
  ariadne stray DESIGN.json [STEP]
      Lists the stray capacitance between nets in pF.
  ariadne label DESIGN.json [-o DESIGN.json]
      Places the printed labels again, leaving everything else as it is.
  ariadne check DESIGN.json
      Rebuilds a design and checks it again. Exits with 1 if a rule is broken.
  ariadne ops CIRCUIT.json
      Reads one operation per line (JSON) and answers each with one line (JSON).

See docs/INTERFACE.md for the formats.";

fn number<T: std::str::FromStr>(name: &str, v: &str) -> Result<T, String> {
    v.parse().map_err(|_| format!("{name}: {v} is not a valid number"))
}

fn solve(mut board: Board, args: &[String], small: bool) -> Result<(), String> {
    let mut opt = Options::default();
    if small {
        // Many shorter searches do better here than a few long ones.
        opt.attempts = 600;
        opt.arrange.steps = 80_000;
    }
    let mut output = None;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if !["-o", "--seed", "--attempts", "--threads", "--margin", "--steps", "--for", "--harm-price", "--block-attempts"].contains(&a.as_str()) {
            return Err(format!("unknown option {a}\n\n{HELP}"));
        }
        let v = it.next().ok_or(format!("{a} needs a value"))?;
        match a.as_str() {
            "-o" => output = Some(v),
            "--seed" => opt.first_seed = number(a, v)?,
            "--attempts" => opt.attempts = number(a, v)?,
            "--threads" => opt.threads = number(a, v)?,
            "--harm-price" => opt.harm_price = number(a, v)?,
            "--block-attempts" => opt.block_attempts = number(a, v)?,
            "--for" => {
                opt.purpose = match v.as_str() {
                    "batch" => Purpose::Batch,
                    "prototype" => Purpose::Prototype,
                    _ => return Err("--for takes batch or prototype".into()),
                }
            }
            "--steps" => opt.arrange.steps = number(a, v)?,
            _ => opt.margin = number(a, v)?,
        }
    }
    let t = std::time::Instant::now();
    let seed = if small {
        shrink(&mut board, &opt, |p| eprintln!("  try {}: {:.1} x {:.1} mm, {} vias, harm {:.3}", p.tries, p.width, p.height, p.joints, p.harm))?;
        opt.first_seed
    } else {
        design(&mut board, &opt)?
    };
    board.place_labels();
    let m = board.measure();
    eprintln!("{}: valid layout in {:.2} s (seed {seed}), {:.1} mm2, {:.1} mm of track, {} vias, {} of {} parts labelled", board.circuit.name, t.elapsed().as_secs_f64(), m.board_area_mm2, m.track_length_mm, m.vias, m.labels_placed, m.parts_placed);
    let text = serde_json::to_string_pretty(&to_json(&board, Some(seed))).unwrap();
    match output {
        Some(f) => std::fs::write(f, text).map_err(|e| format!("{f}: {e}")),
        None => Ok(println!("{text}")),
    }
}

fn ops(mut board: Board) -> Result<(), String> {
    let mut out = std::io::stdout().lock();
    for line in std::io::stdin().lock().lines() {
        let line = line.map_err(|e| e.to_string())?;
        if line.trim().is_empty() {
            continue;
        }
        let reply = match serde_json::from_str::<Op>(&line) {
            Ok(op) => serde_json::to_value(board.apply(&op)).unwrap(),
            Err(e) => serde_json::json!({"ok": false, "error": format!("can't read this operation: {e}")}),
        };
        writeln!(out, "{reply}").and_then(|_| out.flush()).map_err(|e| e.to_string())?;
    }
    Ok(())
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [cmd, file, rest @ ..] = args.as_slice() else { return Err(HELP.into()) };
    let text = std::fs::read_to_string(file).map_err(|e| format!("{file}: {e}"))?;
    match cmd.as_str() {
        "solve" => solve(Board::load(&text)?, rest, false),
        "shrink" => solve(Board::load(&text)?, rest, true),
        "ops" => ops(Board::load(&text)?),
        "stray" => {
            let step = rest.first().map_or(Ok(0.2), |v| number("STEP", v))?;
            Ok(println!("{}", serde_json::to_string_pretty(&stray(&from_json(&text)?, step)).unwrap()))
        }
        "label" => {
            let mut b = from_json(&text)?;
            b.place_labels();
            let seed = serde_json::from_str::<serde_json::Value>(&text).ok().and_then(|v| v["seed"].as_u64());
            let out = serde_json::to_string_pretty(&to_json(&b, seed)).unwrap();
            eprintln!("{}: {} of {} parts labelled", b.circuit.name, b.labels.len(), b.circuit.parts.len());
            match rest {
                [] => Ok(println!("{out}")),
                [o, f] if o == "-o" => std::fs::write(f, out).map_err(|e| format!("{f}: {e}")),
                _ => Err(HELP.into()),
            }
        }
        "check" => {
            let v = from_json(&text)?.check();
            println!("{}", serde_json::to_string_pretty(&v).unwrap());
            if v.is_empty() { Ok(()) } else { Err(format!("{} rules broken", v.len())) }
        }
        _ => Err(HELP.into()),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
