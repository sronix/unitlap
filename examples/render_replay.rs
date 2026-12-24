//! Prints `docs/corner-replay.svg`: the original and the revised controller at a
//! steering delay of 160 ms, on a plan of the corner and as a plot of the
//! clearance to the road edge. Both are drawn from the recorded samples.

use std::error::Error;
use std::io::{self, Write};

use unitlap::{Outcome, PurePursuit, Recording, Sample, record};

const DELAY_MS: usize = 160;
/// One loop of the animation. The drives play in real time and then rest.
const LOOP_MS: usize = 10_000;
/// Time between keyframes. The disk moves in a straight line from one to the
/// next, which keeps it within 2 cm of the recorded position.
const FRAME_MS: usize = 100;

/// Scale of the plot. The guides and labels in the artwork use it too.
const PLOT_UNITS_PER_SECOND: f64 = 50.0;
const PLOT_UNITS_PER_METRE: f64 = 220.0;
/// How far in metres the plotted lines may be from any recorded clearance.
const PLOT_TOLERANCE: f64 = 0.0005;

/// The artwork, sized for a README column 860 pixels wide.
///
/// In the plan ten units are one metre, y points down and the origin is the start
/// of the turn, as in the simulation. The disks' radius of 0.9 m includes their
/// outline. The origin of the plot is the start of the drives at the road edge.
///
/// The styles outside the media queries show both complete drives. That is the
/// whole picture wherever the animation does not run. Narrow images get larger
/// type and fewer labels.
const TEMPLATE: &str = r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 860 410" role="img" aria-labelledby="title desc">
<title id="title">Two simulated drives through one corner with @delay@ ms of steering delay</title>
<desc id="desc">A plan of the corner and a plot of the clearance between the vehicle and the road edge over time. Both drives are at 11 m/s. With a 2 m lookahead the vehicle runs wide, recovers, then leaves the road at @original-seconds@ s. At that moment the vehicle with a 4 m lookahead is @gap@ m clear of the edge. It keeps at least 1 m of clearance and finishes at @revised-seconds@ s.</desc>
<!-- Printed by examples/render_replay.rs. Change that file, not this one. -->
<style>
  svg { --paper: #f7f4ed; --ink: #1d1b18; --line: #a39c8f; --original: #cf3a10; --revised: #1743b5 }
  text { font: 13px "Helvetica Neue", Helvetica, Arial, sans-serif; font-variant-numeric: tabular-nums; fill: var(--ink) }
  .title { font-size: 17px; font-weight: 700; letter-spacing: -.1px }
  .strong { font-weight: 700 }
  .minor { font-size: 12px; fill: #5f594f }
  .plot text { paint-order: stroke; stroke: var(--paper); stroke-width: 4 }
  .end { text-anchor: end }
  .middle { text-anchor: middle }
  .original { fill: var(--original) }
  .revised { fill: var(--revised) }
  path { fill: none; stroke: var(--ink) }
  .paper { fill: var(--paper) }
  .road { stroke: #e6e0d4 }
  .light { stroke: var(--paper) }
  .hair { stroke: var(--line); stroke-width: .75 }
  .trace { stroke-width: 2.4; stroke-linejoin: round }
  .trace.original { fill: none; stroke: var(--original) }
  .trace.revised { fill: none; stroke: var(--revised); stroke-dasharray: 7 2.5 }
  circle.revised { fill: none; stroke: var(--revised); stroke-width: 2 }
  .plan .trace { stroke-width: 3.2 }
  .plan .trace.revised { stroke-dasharray: 10 4 }
  .disk.revised { stroke-width: 2.8 }
  .callout { fill: none; stroke: var(--ink); stroke-width: 1.3 }
  .callout, .disk.original { transform: translate(@original-end@) }
  .disk.revised { transform: translate(@revised-end@) }
  .rule { stroke-width: 1.4; stroke-linecap: round; stroke-dasharray: 0 4.5 }
  .clock { visibility: hidden }
  @media (prefers-reduced-motion: no-preference) {
    .disk, .clock { animation: @loop@ linear infinite }
    .disk.original { animation-name: original }
    .disk.revised { animation-name: revised }
    .clock { visibility: visible; animation-name: clock }
  }
  @media (max-width: 560px) {
    text, .minor { font-size: 24px }
    .title { font-size: 24px; transform: translateY(-8px) }
    .second { transform: translateY(4px) }
    .trace { stroke-width: 3.6 }
    .plan .trace { stroke-width: 5 }
    .plot circle { r: 5.5px }
    .rule { stroke-width: 2.4; stroke-dasharray: 0 7 }
    .hair { stroke-width: 1.4 }
    .note { font-size: 21px; transform: translateY(6px) }
    .wide { display: none }
  }
  @keyframes clock { 0% { transform: none } @revised-percent@, 100% { transform: translate(@revised-clock@px) } }
  @keyframes original {
@original-frames@
  }
  @keyframes revised {
@revised-frames@
  }
</style>
<defs>
  <pattern id="hatch" width="5" height="5" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
    <path d="M0 0V5" stroke-width=".7"/>
  </pattern>
</defs>
<rect class="paper" width="860" height="410"/>

<text class="title" x="40" y="52">@delay@ ms steering delay</text>
<text class="second" x="40" y="74">Both drives at 11 m/s</text>
<g transform="translate(40 128)">
  <path class="trace original" d="M0-4.5H34"/>
  <circle class="original" cx="17" cy="-4.5" r="6.3"/>
  <text x="44">2 m lookahead<tspan class="minor wide" dx="6">original</tspan></text>
</g>
<g transform="translate(40 158)">
  <path class="trace revised" d="M0-4.5H34"/>
  <circle class="paper" cx="17" cy="-4.5" r="6.3"/>
  <circle class="revised" cx="17" cy="-4.5" r="5.3"/>
  <text x="44">4 m lookahead<tspan class="minor wide" dx="6">revised</tspan></text>
</g>

<g class="plan" transform="translate(215 372) scale(.7)">
  <path d="M-320 0H0A150 150 0 0 0 150-150V-540" stroke-width="40"/>
  <path d="M-320 0H0A150 150 0 0 0 150-150V-540" stroke-width="37" class="road"/>
  <path d="M32.4-29.3A125 125 0 0 0 120.7-117.6" stroke-width="7"/>
  <path d="M32.4-29.3A125 125 0 0 0 120.7-117.6" stroke-width="5" stroke-dasharray="8" class="light"/>
  <path d="M-250-20V20" stroke-width="3"/>
  <path d="M130-502.5H170M135-497.5H170" stroke-width="5" stroke-dasharray="5"/>
  <path class="hair wide" d="M-8-150H8M0-158V-142M0-150L106.1-43.9" style="stroke-width:1.1"/>
  <path class="trace original" d="@original-path@"/>
  <path class="trace revised" d="@revised-path@"/>
  <circle class="callout wide" r="21"/>
  <circle class="disk original" r="9"/>
  <circle class="disk revised" r="7.6"/>
</g>
<g class="wide">
  <text class="minor" x="40" y="350">Start</text>
  <text class="minor" x="222" y="262">15 m radius</text>
  <path d="M336 22H346M342 278H350" stroke-width=".9"/>
  <text class="minor" x="350" y="26">Finish</text>
  <text class="minor" x="354" y="282">Exit</text>
</g>

<text class="title" x="420" y="52">Clearance to the road edge</text>
<g class="plot" transform="translate(420 352)">
  <path class="hair" d="M0-110H400M0-220H400"/>
  <rect width="400" height="8" fill="url(#hatch)"/>
  <path class="trace original" d="@original-plot@"/>
  <path class="trace revised" d="@revised-plot@"/>
  <!-- A veil over what is still ahead, with a pointer on the time axis. -->
  <g class="clock">
    <rect class="paper" y="-250" width="440" height="249" opacity=".5"/>
    <path class="hair" d="M0-250V0"/>
    <path d="M0 1L4.5 9H-4.5Z" style="fill:var(--ink);stroke:none"/>
  </g>
  <path class="rule" d="M@original-clock@ 0V@gap-height@"/>
  <path d="M0 0H400" stroke-width="1.5"/>
  <circle class="original" cx="@original-clock@" cy="@original-height@" r="4"/>
  <circle class="paper" cx="@revised-clock@" cy="@revised-height@" r="4"/>
  <circle class="revised" cx="@revised-clock@" cy="@revised-height@" r="4"/>
  <circle class="paper" cx="@original-clock@" cy="@gap-height@" r="4"/>
  <circle class="revised" cx="@original-clock@" cy="@gap-height@" r="4"/>
  <text class="strong revised" x="228" y="-160">@gap@ m clear</text>
  <text class="minor note" x="228" y="-144">as the original exits</text>
  <text x="228" y="-10"><tspan class="strong original">Exit</tspan> @original-seconds@ s</text>
  <text class="end" x="400" y="-258"><tspan class="strong revised">Finish</tspan> @revised-seconds@ s</text>
  <text class="minor wide" x="4" y="-10">Road edge</text>
  <text class="minor end" x="-8" y="-216">1.0 m</text>
  <text class="minor end" x="-8" y="-106">0.5</text>
  <text class="minor end" x="-8" y="4">0</text>
  <text class="minor middle" x="100" y="26">2</text>
  <text class="minor middle" x="200" y="26">4</text>
  <text class="minor middle" x="300" y="26">6</text>
  <text class="minor middle" x="400" y="26">8 s</text>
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
    // What the revised drive has left at the moment the original one exits.
    let gap = revised.samples()[original.samples().len() - 1].clearance;
    let svg = svg
        .replace("@gap@", &format!("{gap:.2}"))
        .replace("@gap-height@", &plot_y(gap));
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
    let samples = recording.samples();
    let plot: Vec<String> = simplify(samples)
        .iter()
        .map(|sample| format!("{} {}", plot_x(sample.time_ms), plot_y(sample.clearance)))
        .collect();

    [
        ("frames", frames.join("\n")),
        ("path", format!("M{}", path.join(" "))),
        ("plot", format!("M{}", plot.join(" "))),
        ("end", format!("{}px, {}px", end.0, end.1)),
        ("percent", percent(*end_ms)),
        ("clock", plot_x(*end_ms)),
        ("height", plot_y(samples[samples.len() - 1].clearance)),
        ("seconds", format!("{:.3}", recording.run().seconds)),
    ]
    .iter()
    .fold(svg.to_owned(), |svg, (key, value)| {
        svg.replace(&format!("@{name}-{key}@"), value)
    })
}

/// The time in ms and the position in the plan of every keyframe: one sample per
/// `FRAME_MS` and the one that ended the run.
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

/// Picks the samples that the plot needs: the first, the last and, between them,
/// enough for straight lines to stay within `PLOT_TOLERANCE` of every sample.
fn simplify(samples: &[Sample]) -> Vec<Sample> {
    let (first, last) = (samples[0], samples[samples.len() - 1]);
    let slope = (last.clearance - first.clearance) / (last.time_ms - first.time_ms) as f64;
    let error = |sample: &Sample| {
        let elapsed = (sample.time_ms - first.time_ms) as f64;
        (sample.clearance - first.clearance - slope * elapsed).abs()
    };
    let (worst, farthest) = samples
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| error(a).total_cmp(&error(b)))
        .expect("a run has samples");
    if error(farthest) <= PLOT_TOLERANCE {
        return vec![first, last];
    }
    let mut kept = simplify(&samples[..=worst]);
    kept.pop();
    kept.extend(simplify(&samples[worst..]));
    kept
}

fn plot_x(time_ms: usize) -> String {
    format!("{:.2}", time_ms as f64 / 1000.0 * PLOT_UNITS_PER_SECOND)
}

fn plot_y(clearance: f64) -> String {
    format!("{:.2}", -PLOT_UNITS_PER_METRE * clearance)
}

/// A moment as a part of the loop.
fn percent(time_ms: usize) -> String {
    format!("{}%", time_ms as f64 * 100.0 / LOOP_MS as f64)
}
