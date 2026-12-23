//! Prints `docs/corner-replay.svg`: the original and the revised controller at a
//! steering delay of 160 ms, drawn from their recorded samples.

use std::error::Error;
use std::io::{self, Write};

use unitlap::{Outcome, PurePursuit, Recording, record};

const DELAY_MS: usize = 160;
/// One loop of the animation. The drives play in real time and then rest.
const LOOP_MS: usize = 10_000;
/// Time between keyframes. The disk moves in a straight line from one to the
/// next, which keeps it within 2 cm of the recorded position.
const FRAME_MS: usize = 100;

/// The artwork. Ten units are one metre and y points down. Inside each panel the
/// origin is the start of the turn, as in the simulation.
///
/// The disk's radius of 0.9 m includes its outline.
///
/// The styles outside the media query show the end of both drives. That is the
/// whole picture wherever the animation does not run.
const TEMPLATE: &str = r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1030 680" role="img" aria-labelledby="title desc">
<title id="title">Two simulated drives through one corner with 160 ms of steering delay</title>
<desc id="desc">Both controllers drive at 11 m/s. The original, with a 2 m lookahead, swings wide and leaves the road at the end of the turn after @original-seconds@ s. The revised one, with a 4 m lookahead, stays near the centerline and finishes in @revised-seconds@ s.</desc>
<!-- Printed by examples/render_replay.rs. Change that file, not this one. -->
<style>
  text { font-family: -apple-system, "Segoe UI", Helvetica, Arial, sans-serif; fill: #f2f5f9 }
  .condition { font-size: 35px; font-weight: 600 }
  .name { font-size: 38px; font-weight: 700 }
  .setting { font-size: 34px; fill: #b4c0cf }
  .outcome { font-size: 104px; font-weight: 800; letter-spacing: -3px }
  .seconds { font-size: 66px; font-weight: 600; letter-spacing: -1px }
  path { fill: none }
  .original { --color: #ff8069 }
  .revised { --color: #6fe3b4 }
  .outcome { fill: var(--color) }
  .trace, .mark, .disk { stroke: var(--color) }
  .disk { fill: #f2f5f9; stroke-width: 4 }
  .trace { stroke-width: 3; stroke-linejoin: round }
  .faint { opacity: .35 }
  .mark { stroke-width: 5; stroke-linecap: round; stroke-linejoin: round }
  .original .disk { transform: translate(@original-end@) }
  .revised .disk { transform: translate(@revised-end@) }
  @media (prefers-reduced-motion: no-preference) {
    .disk, .drawn, .mark { animation: @loop@ linear infinite }
    .drawn { stroke-dasharray: 1 }
    .original .disk { animation-name: original }
    .original .drawn { animation-name: original-trace }
    .original .mark { animation-name: original-mark }
    .revised .disk { animation-name: revised }
    .revised .drawn { animation-name: revised-trace }
    .revised .mark { animation-name: revised-mark }
  }
  @keyframes original-trace { 0% { stroke-dashoffset: 1 } @original-percent@, 100% { stroke-dashoffset: 0 } }
  @keyframes original-mark { 0%, @original-percent@ { opacity: .3 } @original-lit@, 100% { opacity: 1 } }
  @keyframes revised-trace { 0% { stroke-dashoffset: 1 } @revised-percent@, 100% { stroke-dashoffset: 0 } }
  @keyframes revised-mark { 0%, @revised-percent@ { opacity: .3 } @revised-lit@, 100% { opacity: 1 } }
  @keyframes original {
@original-frames@
  }
  @keyframes revised {
@revised-frames@
  }
</style>
<defs>
  <g id="track">
    <path d="M-270 0H0A150 150 0 0 0 150-150V-520" stroke="#8a99ae" stroke-width="40"/>
    <path d="M-270 0H0A150 150 0 0 0 150-150V-520" stroke="#283447" stroke-width="37"/>
    <path d="M-250 0H0A150 150 0 0 0 150-150V-500" stroke="#8a99ae" stroke-width="1.5" stroke-dasharray="10 10"/>
    <path d="M-250-20V20" stroke="#f2f5f9" stroke-width="4"/>
    <path d="M130-502.5H170" stroke="#f2f5f9" stroke-width="5" stroke-dasharray="5"/>
    <path d="M135-497.5H170" stroke="#f2f5f9" stroke-width="5" stroke-dasharray="5"/>
  </g>
  <path id="original-path" pathLength="1" d="@original-path@"/>
  <path id="revised-path" pathLength="1" d="@revised-path@"/>
</defs>
<rect width="1030" height="680" fill="#0e1520"/>
<text class="condition" x="30" y="62">Same corner, 11 m/s, @delay@ ms steering delay</text>
<g class="original" transform="translate(300 630)">
  <use href="#track"/>
  <text class="name" x="-270" y="-442">Original</text>
  <text class="setting" x="-270" y="-396">2 m lookahead</text>
  <text class="outcome" x="-275" y="-205">Exit</text>
  <text class="seconds" x="-272" y="-130">@original-seconds@ s</text>
  <use class="trace faint" href="#original-path"/>
  <use class="trace drawn" href="#original-path"/>
  <circle class="disk" r="7"/>
  <path class="mark" d="M161.7-97.5A170 170 0 0 0 170-150V-170M188-143l18 18m0-18l-18 18"/>
</g>
<g class="revised" transform="translate(810 630)">
  <use href="#track"/>
  <text class="name" x="-270" y="-442">Revised</text>
  <text class="setting" x="-270" y="-396">4 m lookahead</text>
  <text class="outcome" x="-275" y="-205">Finish</text>
  <text class="seconds" x="-272" y="-130">@revised-seconds@ s</text>
  <use class="trace faint" href="#revised-path"/>
  <use class="trace drawn" href="#revised-path"/>
  <circle class="disk" r="7"/>
  <path class="mark" d="M188-500l8 8 14-17"/>
</g>
</svg>
"##;

fn main() -> Result<(), Box<dyn Error>> {
    let original = record(&mut PurePursuit::new(2.0)?, DELAY_MS)?;
    let revised = record(&mut PurePursuit::new(4.0)?, DELAY_MS)?;
    // The words in the artwork depend on these.
    assert_eq!(original.run().outcome, Outcome::Exit);
    assert_eq!(revised.run().outcome, Outcome::Finish);

    let svg = TEMPLATE
        .replace("@delay@", &DELAY_MS.to_string())
        .replace("@loop@", &format!("{LOOP_MS}ms"));
    let svg = fill(&svg, "original", &original);
    let svg = fill(&svg, "revised", &revised);
    io::stdout().write_all(svg.as_bytes())?;
    Ok(())
}

/// Replaces the placeholders of one drive.
fn fill(svg: &str, name: &str, recording: &Recording) -> String {
    let points = points(recording);
    let (end_ms, end) = points.last().expect("a run has samples");
    let frames: Vec<String> = points
        .iter()
        .map(|(time_ms, (x, y))| {
            // The disk stays at its last position for the rest of the loop.
            let hold = if time_ms == end_ms { ", 100%" } else { "" };
            let percent = percent(*time_ms);
            format!("    {percent}{hold} {{ transform: translate({x}px, {y}px) }}")
        })
        .collect();
    let path: Vec<String> = points
        .iter()
        .map(|(_, (x, y))| format!("{x} {y}"))
        .collect();

    [
        ("frames", frames.join("\n")),
        ("path", format!("M{}", path.join(" "))),
        ("end", format!("{}px, {}px", end.0, end.1)),
        ("percent", percent(*end_ms)),
        ("lit", percent(end_ms + 1)),
        ("seconds", format!("{:.3}", recording.run().seconds)),
    ]
    .iter()
    .fold(svg.to_owned(), |svg, (key, value)| {
        svg.replace(&format!("@{name}-{key}@"), value)
    })
}

/// The time in ms and the position in the drawing of every keyframe: one sample
/// per `FRAME_MS` and the one that ended the run.
fn points(recording: &Recording) -> Vec<(usize, (f64, f64))> {
    let samples = recording.samples();
    samples
        .iter()
        .filter(|sample| sample.time_ms % FRAME_MS == 0 || sample.time_ms + 1 == samples.len())
        .map(|sample| {
            // Rounds to whole centimetres, so each coordinate is at most 0.5 cm
            // off. Adding zero turns -0 into 0.
            let round = |metres: f64| (metres * 100.0).round() / 10.0 + 0.0;
            (
                sample.time_ms,
                (round(sample.pose.x), round(-sample.pose.y)),
            )
        })
        .collect()
}

/// A moment as a part of the loop.
fn percent(time_ms: usize) -> String {
    format!("{}%", time_ms as f64 * 100.0 / LOOP_MS as f64)
}
