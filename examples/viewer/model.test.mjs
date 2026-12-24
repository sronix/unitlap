// Checks model.js, which the page contains, with nothing but Node:
//   node --test examples/viewer/model.test.mjs
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const names = [
  "endOf", "openingTime", "positionAt", "clearanceAt", "steeringAt", "stateAt", "moments", "metres",
  "reading", "seconds", "curvature", "differences", "drivenPath", "clearancePath", "steeringPath", "axisTimes",
  "seekOn", "createPlayer", "speedAt", "accelerationAt", "speedRange", "speedDifference", "steeringScale",
  "speedPath", "speedScale", "brakingPath", "brakedPath", "brakingStart",
];
const source = readFileSync(new URL("model.js", import.meta.url), "utf8");
const model = vm.runInThisContext(`(() => {${source}\nreturn { ${names.join(", ")} }; })()`);

// Ends at 23 ms, between two ticks, just over the edge.
const exit = {
  delay: 10, speed: 11, outcome: "exit", end: 23, lowest: 23, checkpoints: [],
  x: [0, 100, 200, 230], y: [0, 0, 10, 40],
  clearance: Array.from({ length: 24 }, (_, time) => (time === 23 ? -0.8125 : 22 - time)),
  requested: [0.25, -0.5, 1.7976931348623157e308], applied: [0, 0.25, -0.125],
};
// Ends at 40 ms, exactly on a tick that has no request.
const finish = {
  delay: 0, speed: 9.5, outcome: "finish", end: 40, lowest: 12, checkpoints: [11, 30],
  x: [0, 95, 190, 285, 380], y: [0, 0, 0, 0, 0],
  clearance: Array.from({ length: 41 }, (_, time) => 1000 + Math.abs(time - 12)),
  requested: [0, 0.05, 0.05, 0.1], applied: [0, 0.05, 0.05, 0.1],
};
const pair = [exit, finish];

// Brakes from 11 m/s to a stop within the millisecond at 12 ms, and moves off at 20 ms.
// The numbers are not to scale.
const paced = {
  ...exit, speed: null, range: [0, 11000],
  speeds: Array.from({ length: 24 }, (_, time) => (time <= 12 ? 11000 - 900 * time : time <= 20 ? 0 : 4 * (time - 20))),
  accelerations: Array.from({ length: 23 }, (_, time) => (time < 12 ? -7000 : time === 12 ? -3000 : time < 20 ? 0 : 4000)),
  states: [[0, "braking"], [13, "at rest"], [20, "accelerating"]], braking: [[0, 13]],
};
const steady = {
  ...finish, range: [9500, 9500], speeds: Array(41).fill(9500), accelerations: Array(40).fill(0),
  states: [[0, "steady"]], braking: [],
};

test("positions move between ticks and stop at the end", () => {
  const { positionAt } = model;
  assert.deepEqual(positionAt(exit, 0), [0, 0]);
  assert.deepEqual(positionAt(exit, 5), [50, 0]);
  assert.deepEqual(positionAt(exit, 10), [100, 0]);
  // The last interval is 3 ms long.
  assert.deepEqual(positionAt(exit, 20), [200, 10]);
  assert.deepEqual(positionAt(exit, 21), [210, 20]);
  assert.deepEqual(positionAt(exit, 23), [230, 40]);
  assert.deepEqual(positionAt(exit, 40), [230, 40]);
  assert.deepEqual(positionAt(finish, 39), [370.5, 0]);
  assert.deepEqual(positionAt(finish, 40), [380, 0]);
});

test("steering changes only at a tick and holds at the end", () => {
  const applied = (drive, time) => model.steeringAt(drive, time).applied;
  assert.deepEqual([0, 9, 10, 19, 20, 23, 40].map((time) => applied(exit, time)),
    [0, 0, 0.25, 0.25, -0.125, -0.125, -0.125]);
  assert.deepEqual([29, 30, 39, 40, 99].map((time) => applied(finish, time)), [0.05, 0.1, 0.1, 0.1, 0.1]);
  assert.equal(model.steeringAt(exit, 20).requested, Number.MAX_VALUE);
});

test("a run that ended is marked as held", () => {
  assert.equal(model.stateAt(exit, 22), "driving");
  assert.equal(model.stateAt(exit, 23), "exit at 0.023\u00a0s");
  assert.equal(model.stateAt(exit, 24), "exit at 0.023\u00a0s, held");
  assert.equal(model.clearanceAt(exit, 24), -0.8125);
});

test("the pair opens at the first exit and lasts until the later end", () => {
  assert.equal(model.openingTime(pair), 23);
  assert.equal(model.openingTime([finish, finish]), 0);
  assert.equal(model.openingTime([{ ...exit, end: 50 }, exit]), 23);
  assert.equal(model.endOf(pair), 40);
});

test("the moments are the recorded ones", () => {
  const listed = (drive) => model.moments(drive).map(({ kind, time, value }) => [kind, time, value]);
  assert.deepEqual(listed(exit), [["exit", 23, "0.023 s"]]);
  assert.deepEqual(listed(finish), [
    ["checkpoint", 11, "0.011 s"], ["checkpoint", 30, "0.030 s"], ["lowest", 12, "1.000 m"],
    ["finish", 40, "0.040 s"],
  ]);
  // A drive can also come closest to the edge just as it finishes or runs out of time.
  for (const outcome of ["finish", "timeout"]) {
    assert.deepEqual(listed({ ...finish, outcome, checkpoints: [], lowest: 40 }), [
      ["lowest", 40, "1.028 m"], [outcome, 40, "0.040 s"],
    ]);
  }
});

test("numbers have a fixed form and never a negative zero", () => {
  const { metres, seconds, curvature } = model;
  assert.deepEqual([1100, 0, -0, -1, -12].map(metres), ["1.100", "0.000", "0.000", "−0.001", "−0.012"]);
  assert.deepEqual([0, 4329, 15000].map(seconds), ["0.000", "4.329", "15.000"]);
  for (let time = 0; time <= 15000; time += 1) {
    const text = String(time).padStart(4, "0");
    assert.equal(seconds(time), `${text.slice(0, -3)}.${text.slice(-3)}`);
  }
  assert.deepEqual([0, -0, 1e-9, -1e-9, 0.0826, -0.5, 999].map(curvature),
    ["0.000", "0.000", "0.000", "0.000", "+0.083", "−0.500", "+999.000"]);
  assert.deepEqual([1234, -Number.MAX_VALUE, Number.MAX_VALUE].map(curvature),
    ["+1.23e3", "−1.80e308", "+1.80e308"]);
});

test("clearances under a millimetre are given in millimetres", () => {
  const shown = (length) => model.reading(length).join(" ");
  assert.deepEqual([1079, 1, 0, -0, -1, -12].map(shown),
    ["1.079 m", "0.001 m", "0.000 m", "0.000 m", "−0.001 m", "−0.012 m"]);
  assert.deepEqual([0.158, -0.8106606, -0.119445, -0.279238, 0.9999].map(shown),
    ["0.158 mm", "−0.811 mm", "−0.119 mm", "−0.279 mm", "1.000 mm"]);
  // Too little for three decimals, but not zero.
  assert.deepEqual([-0.0004, 2e-9, -5e-324].map(shown), ["−4e-4 mm", "2e-9 mm", "−5e-324 mm"]);
});

test("a difference needs two values from the same time", () => {
  assert.deepEqual(model.differences(pair, 20), { clearance: ["+1.006", "m"], applied: "+0.175" });
  // 1011 mm and -0.8125 mm, to a whole millimetre because the first is not finer.
  assert.deepEqual(model.differences(pair, 23), { clearance: ["+1.012", "m"], applied: "+0.175" });
  assert.deepEqual(model.differences(pair, 24), { clearance: ["–", ""], applied: "–" });
});

test("a difference is only as fine as both of its values", () => {
  const between = (a, b) => {
    const drives = [a, b].map((length) => ({ ...finish, clearance: Array(41).fill(length) }));
    return model.differences(drives, 0).clearance.join(" ");
  };
  assert.equal(between(0.158, -0.811), "−0.969 mm");
  assert.equal(between(0.5, 0.5), "0.000 m");
  assert.equal(between(1, 0.75), "0.000 m");
  assert.equal(between(2, -0.75), "−0.003 m");
});

test("paths have every measurement and end with the drive", () => {
  assert.equal(model.drivenPath(exit), "M0 0L1 0L2 -0.1L2.3 -0.4");
  const points = model.clearancePath(exit).slice(1).split("L");
  assert.equal(points.length, 24);
  assert.deepEqual([points[0], points[22], points[23]], ["0 -22", "22 0", "23 0.8125"]);
  // Steps, and no point where nothing changes.
  assert.equal(model.steeringPath(exit), "M0 0.0H10V-2500.0H20V1250.0H23");
  assert.equal(model.steeringPath(finish), "M0 0.0H10V-500.0H30V-1000.0H40");
});

test("the time axis fits short and long drives", () => {
  assert.deepEqual(model.axisTimes(450), [0, 200, 400]);
  assert.deepEqual(model.axisTimes(2966), [0, 500, 1000, 1500, 2000, 2500]);
  assert.deepEqual(model.axisTimes(4000), [0, 1000, 2000, 3000, 4000]);
});

test("a plot is sought by click and by drag, and only inside it", () => {
  const listeners = {};
  let captured = null;
  const area = {
    addEventListener: (type, listener) => { listeners[type] = listener; },
    getBoundingClientRect: () => ({ left: 100, width: 400 }),
    setPointerCapture: (id) => { captured = id; },
    hasPointerCapture: (id) => captured === id,
  };
  const sought = [];
  model.seekOn(area, (part) => sought.push(part));
  const send = (type, clientX, button = 0) => listeners[type]({ clientX, button, pointerId: 7 });

  send("pointermove", 200);
  send("pointerdown", 200, 2);
  send("pointermove", 200);
  send("pointerdown", 200);
  assert.deepEqual(sought, []);
  // A drag goes on outside the plot and stays at its ends.
  for (const x of [300, 600, 0]) send("pointermove", x);
  captured = null;
  send("pointermove", 300);
  send("click", 200);
  assert.deepEqual(sought, [0.5, 1, 0, 0.25]);
});

test("titles and scales are not part of what can be dragged", () => {
  const page = readFileSync(new URL("page.html", import.meta.url), "utf8");
  const layers = page.match(/<div class="moving">.*?<\/div>/gs);
  assert.equal(layers.length, 3);
  // Nothing in these layers but the marks and the cursor.
  for (const layer of layers) {
    assert.equal(layer.replace(/<[^>]*>/g, "").trim(), "");
    assert.doesNotMatch(layer, /label|<h2|legend/);
  }
});

test("speeds belong to a moment and accelerations to the millisecond after it", () => {
  const at = (drive, time) => [model.speedAt(drive, time), model.accelerationAt(drive, time)];
  assert.deepEqual([0, 12, 13, 19, 20, 21].map((time) => at(paced, time)),
    [[11000, -7000], [200, -3000], [0, 0], [0, 0], [0, 4000], [4, 4000]]);
  // The last sample has a speed, but no millisecond follows it. Both are held later.
  assert.deepEqual([22, 23, 40].map((time) => at(paced, time)), [[8, 4000], [12, 4000], [12, 4000]]);
  assert.deepEqual(at(steady, 99), [9500, 0]);
});

test("the state says what the vehicle does and not what was requested", () => {
  assert.deepEqual([0, 12, 13, 19, 20, 22].map((time) => model.stateAt(paced, time)),
    ["braking", "braking", "at rest", "at rest", "accelerating", "accelerating"]);
  assert.equal(model.stateAt(paced, 23), "exit at 0.023\u00a0s");
  assert.equal(model.stateAt(paced, 24), "exit at 0.023\u00a0s, held");
  assert.equal(model.stateAt(steady, 39), "steady");
});

test("a speed difference is B minus A and ends with the shorter drive", () => {
  const between = (time) => model.speedDifference([paced, steady], time);
  assert.deepEqual([0, 12, 23, 24, 40].map(between), ["−1.500", "+9.300", "+9.488", "–", "–"]);
  assert.equal(model.speedDifference([steady, paced], 12), "−9.300");
  assert.equal(model.speedDifference([steady, steady], 40), "0.000");
});

test("a constant speed has one number and a changing one a range", () => {
  assert.equal(model.speedRange(steady), "9.5 m/s");
  assert.equal(model.speedRange(exit), "11 m/s");
  assert.equal(model.speedRange(paced), "0.0 to 11.0 m/s");
  assert.equal(model.speedRange({ speed: null, range: [11000, 11020] }), "11.0 m/s");
});

test("the speed plot has every sample and fits what the drives use", () => {
  const points = model.speedPath(paced).slice(1).split("L");
  assert.equal(points.length, 24);
  assert.deepEqual([points[0], points[12], points[13], points[23]], ["0 -11000", "12 -200", "13 0", "23 -12"]);

  const scale = (...range) => model.speedScale([{ range }, { range }]);
  assert.deepEqual(scale(11000, 14920).labels, [10000, 15000]);
  assert.deepEqual(scale(11000, 16892).labels, [10000, 15000, 20000]);
  assert.deepEqual(scale(0, 14920).labels, [0, 5000, 10000, 15000]);
  assert.deepEqual(scale(0, 20000).labels, [0, 10000, 20000]);
  assert.deepEqual(scale(15000, 15000).labels, [15000, 20000]);
  assert.deepEqual(model.speedScale([steady, paced]).labels, [0, 5000, 10000, 15000]);
  for (const range of [[0, 20000], [11000, 11000], [10000, 15000]]) {
    const { labels, top, height, rows, tick } = scale(...range);
    // The limits are inside the plot, and the braking is below them and inside too.
    assert.ok(top < -labels.at(-1) && -labels.at(-1) <= -range[1]);
    assert.ok(-labels[0] >= -range[0]);
    assert.ok(rows[0] - tick > -labels[0] && rows[1] - tick > rows[0] + tick);
    assert.ok(rows[1] + tick < top + height);
  }
});

test("the curvature plot has room for the tighter turns of slow drives", () => {
  const scale = (...applied) => model.steeringScale([{ applied: [0] }, { applied }]);
  // 10 m/s² at 9.5 m/s is less than 0.111 1/m.
  assert.deepEqual([scale(0.0826), scale(-0.111), scale(0.119), scale(0, -0.25)], [0.1, 0.1, 0.25, 0.25]);
});

test("braking has a mark where it begins and a line as long as it lasts", () => {
  const twice = { ...paced, braking: [[0, 13], [20, 21]] };
  assert.equal(model.brakingPath(twice, 100, 10), "M0 90V110M0 100H13M20 90V110M20 100H21");
  assert.equal(model.brakingPath(steady, 100, 10), "");
  // On the plan from the tick before to the one after, or to the end of the drive.
  assert.equal(model.brakedPath(twice), "M0 0L1 0L2 -0.1M2 -0.1L2.3 -0.4");
  assert.equal(model.brakedPath(steady), "");
});

test("braking points of both runs are sought in order and around the ends", () => {
  const pair = [{ braking: [[530, 840], [6100, 6670]] }, { braking: [[530, 600], [2000, 2010]] }];
  const next = (time) => model.brakingStart(pair, time, true);
  const back = (time) => model.brakingStart(pair, time, false);
  assert.deepEqual([0, 529, 530, 2000, 6100, 9000].map(next), [530, 530, 2000, 6100, 530, 530]);
  assert.deepEqual([9000, 6100, 2000, 531, 530, 0].map(back), [6100, 2000, 530, 530, 6100, 6100]);
});

// A player whose frames come only when the test asks for them.
function player(duration, time = 0) {
  const waiting = new Map();
  const shown = [];
  let last = 0;
  const controls = model.createPlayer(
    (...state) => shown.push(state),
    (callback) => { last += 1; waiting.set(last, callback); return last; },
    (frame) => waiting.delete(frame),
  );
  controls.load(duration, time);
  return {
    ...controls,
    waiting,
    now: () => shown.at(-1),
    frame(at) {
      const callbacks = [...waiting.values()];
      waiting.clear();
      callbacks.forEach((callback) => callback(at));
      return shown.at(-1);
    },
  };
}

test("playback follows elapsed time, stops at the end and can be repeated", () => {
  const clock = player(1000);
  assert.deepEqual(clock.now(), [0, false]);
  clock.toggle();
  // The first frame only starts the clock.
  assert.deepEqual(clock.frame(5000), [0, true]);
  assert.deepEqual(clock.frame(5016.7), [16, true]);
  assert.deepEqual(clock.frame(5900), [900, true]);
  assert.deepEqual(clock.frame(6100), [1000, false]);
  assert.equal(clock.waiting.size, 0);
  clock.toggle();
  assert.deepEqual(clock.frame(9000), [0, true]);
  assert.deepEqual(clock.frame(9100), [100, true]);
});

test("there is never more than one frame waiting", () => {
  const clock = player(1000);
  clock.play();
  clock.play();
  clock.restart();
  assert.equal(clock.waiting.size, 1);
  clock.frame(0);
  assert.equal(clock.waiting.size, 1);
  clock.restart();
  assert.equal(clock.waiting.size, 1);
  clock.toggle();
  assert.equal(clock.waiting.size, 0);
});

test("a jump, a step and a new pair all stop the playback", () => {
  for (const [act, expected] of [
    [(clock) => clock.seek(321), 321],
    [(clock) => clock.step(1), 501],
    [(clock) => clock.step(-1), 499],
    [(clock) => clock.load(700, 43), 43],
  ]) {
    const clock = player(1000);
    clock.play();
    clock.frame(0);
    clock.frame(500.4);
    act(clock);
    assert.deepEqual(clock.now(), [expected, false]);
    assert.equal(clock.waiting.size, 0);
  }
});

test("times stay whole and inside the drive", () => {
  const clock = player(1000, 23);
  assert.deepEqual(clock.now(), [23, false]);
  for (const [time, expected] of [[-5, 0], [1e9, 1000], [12.6, 13]]) {
    clock.seek(time);
    assert.deepEqual(clock.now(), [expected, false]);
  }
  clock.seek(1000);
  clock.step(1);
  assert.deepEqual(clock.now(), [1000, false]);
});

test("steps of 100 ms go both ways from any time and stop at the ends", () => {
  const clock = player(7638, 4329);
  const step = (change) => { clock.step(change); return clock.now(); };
  assert.deepEqual([-100, 100].map(step), [[4229, false], [4329, false]]);
  // The first and the last step can be shorter.
  clock.seek(29);
  assert.deepEqual([-100, -100, 100].map(step), [[0, false], [0, false], [100, false]]);
  clock.seek(7600);
  assert.deepEqual([100, 100, -100].map(step), [[7638, false], [7638, false], [7538, false]]);

  clock.seek(4329);
  clock.play();
  clock.frame(0);
  clock.frame(20.5);
  assert.deepEqual(step(-100), [4249, false]);
  assert.equal(clock.waiting.size, 0);
});

test("a change of speed neither jumps nor loses slow frames", () => {
  const clock = player(1000);
  clock.setRate(0.1);
  clock.play();
  clock.frame(0);
  for (let frame = 1; frame <= 100; frame += 1) clock.frame(frame * 8);
  assert.ok(Math.abs(clock.now()[0] - 80) <= 1);
  const [before] = clock.now();
  clock.setRate(1);
  const [after] = clock.frame(810);
  assert.ok(after - before >= 9 && after - before <= 11);
});
