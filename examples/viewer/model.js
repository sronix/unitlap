"use strict";

// What the page shows at a given time, without touching the document. Nothing is
// simulated here: every value is looked up in the measurements. Times are whole
// milliseconds and lengths whole millimetres. Clearances under one have more digits.
// Speeds and accelerations are in mm/s and mm/s². Only drives on a page with changing
// speed have them.

const TICK_MS = 10;

const endOf = (pair) => Math.max(...pair.map((drive) => drive.end));

// The page opens at the first exit, or at the start if neither run leaves the road.
function openingTime(pair) {
  const exits = pair.filter((drive) => drive.outcome === "exit");
  return exits.length ? Math.min(...exits.map((drive) => drive.end)) : 0;
}

// There is a position at every control tick and one at the end. Between two of them
// the marker moves in a straight line.
function positionAt(drive, time) {
  const held = Math.min(time, drive.end);
  const index = Math.floor(held / TICK_MS);
  const last = drive.x.length - 1;
  if (index >= last) return [drive.x[last], drive.y[last]];
  const from = index * TICK_MS;
  const part = (held - from) / (Math.min(from + TICK_MS, drive.end) - from);
  return [drive.x, drive.y].map((at) => at[index] + (at[index + 1] - at[index]) * part);
}

const clearanceAt = (drive, time) => drive.clearance[Math.min(time, drive.end)];

// Steering holds from one tick to the next. No tick follows the end of a drive, so
// the last one also counts there.
function steeringAt(drive, time) {
  const tick = Math.floor(Math.min(time, drive.end) / TICK_MS);
  const index = Math.min(tick, drive.applied.length - 1);
  return { requested: drive.requested[index], applied: drive.applied[index] };
}

// The speed at this moment.
const speedAt = (drive, time) => drive.speeds[Math.min(time, drive.end)];

// The change of speed over the millisecond that begins now. None follows the end of a
// drive, so the last one also counts there.
const accelerationAt = (drive, time) => drive.accelerations[Math.min(time, drive.end - 1)];

function stateAt(drive, time) {
  if (time < drive.end) {
    return drive.states ? drive.states.findLast(([from]) => from <= time)[1] : "driving";
  }
  const ended = `${drive.outcome} at ${seconds(drive.end)}\u00a0s`;
  return time === drive.end ? ended : `${ended}, held`;
}

// The times in a drive that are worth jumping to, in the order of the page.
function moments(drive) {
  const list = drive.checkpoints.map((time, index) => ({
    kind: "checkpoint", label: `${index + 1}`, spoken: `Checkpoint ${index + 1}`, time,
    value: `${seconds(time)} s`,
  }));
  // An exit is always the lowest clearance of its drive, and it has its own entry below.
  if (drive.outcome !== "exit") {
    list.push({
      kind: "lowest", label: "Lowest", spoken: `Lowest clearance at ${seconds(drive.lowest)} s,`,
      time: drive.lowest, value: reading(drive.clearance[drive.lowest]).join(" "),
    });
  }
  const label = capitalized(drive.outcome);
  list.push({
    kind: drive.outcome, label, spoken: label, time: drive.end, value: `${seconds(drive.end)} s`,
  });
  return list;
}

const capitalized = (text) => text[0].toUpperCase() + text.slice(1);
const seconds = (time) => (time / 1000).toFixed(3);
const metres = (length) => (length < 0 ? "−" : "") + (Math.abs(length) / 1000).toFixed(3);

// A clearance and its unit: metres, or millimetres where metres would hide the digits.
function reading(length) {
  const size = Math.abs(length);
  if (size === 0 || size >= 1) return [metres(length), "m"];
  const text = size.toFixed(3);
  return [(length < 0 ? "−" : "") + (text === "0.000" ? size.toExponential(0) : text), "mm"];
}

const signed = (text) => (/^−|^0\.000$/.test(text) ? text : `+${text}`);

// Three decimals, or an exponent for requests too long for the table.
function curvature(value) {
  const size = Math.abs(value);
  const text = size < 1000 ? size.toFixed(3) : size.toExponential(2).replace("+", "");
  return signed(value < 0 && text !== "0.000" ? `−${text}` : text);
}

// One speed, or the lowest and the highest of a drive that can change it.
function speedRange({ speed, range }) {
  if (speed !== null) return `${speed} m/s`;
  const [slowest, fastest] = range.map((value) => (value / 1000).toFixed(1));
  return slowest === fastest ? `${slowest} m/s` : `${slowest} to ${fastest} m/s`;
}

const hasEnded = (pair, time) => pair.some((drive) => time > drive.end);

const speedDifference = (pair, time) => (hasEnded(pair, time) ? "–"
  : signed(metres(speedAt(pair[1], time) - speedAt(pair[0], time))));

// Second run minus first. A held value belongs to another time, so then there is none.
// Most clearances are whole millimetres, and then their difference is no finer.
function differences(pair, time) {
  if (hasEnded(pair, time)) return { clearance: ["–", ""], applied: "–" };
  const [a, b] = pair;
  const clearances = pair.map((drive) => clearanceAt(drive, time));
  const change = clearances[1] - clearances[0];
  const isFine = clearances.every((length) => Math.abs(length) < 1);
  const [number, unit] = reading(isFine ? change : Math.round(change));
  return {
    clearance: [signed(number), unit],
    applied: curvature(steeringAt(b, time).applied - steeringAt(a, time).applied),
  };
}

// The driven path on the plan, which has ten units to the metre and y pointing down.
const planPoint = ([x, y]) => [x / 100, -y / 100];
const drivenPath = (drive) =>
  "M" + drive.x.map((x, index) => planPoint([x, drive.y[index]]).join(" ")).join("L");

// Every measured clearance, in milliseconds and millimetres.
const clearancePath = (drive) =>
  "M" + drive.clearance.map((length, time) => `${time} ${-length}`).join("L");

// The applied curvature as steps, in milliseconds and 1/(10 km).
function steeringPath(drive) {
  const height = (value) => (-value * 1e4).toFixed(1);
  let path = `M0 ${height(drive.applied[0])}`;
  drive.applied.forEach((value, tick) => {
    if (tick && value !== drive.applied[tick - 1]) path += `H${tick * TICK_MS}V${height(value)}`;
  });
  return `${path}H${drive.end}`;
}

// The highest curvature with a label. Only slower drives can turn more tightly than the
// first one, up to 0.25 1/m.
const steeringScale = (pair) =>
  (pair.some(({ applied }) => applied.some((value) => Math.abs(value) > 0.115)) ? 0.25 : 0.1);

// Every measured speed, in milliseconds and mm/s.
const speedPath = (drive) =>
  "M" + drive.speeds.map((speed, time) => `${time} ${-speed}`).join("L");

// The part of the speeds that both drives use, in whole steps of 5 m/s, in the units of
// the path. Below it is room for the braking of each run.
function speedScale(pair) {
  const step = 5000;
  const low = Math.floor(Math.min(...pair.map(({ range }) => range[0])) / step) * step;
  const fastest = Math.max(...pair.map(({ range }) => range[1]));
  const high = Math.max(Math.ceil(fastest / step) * step, low + step);
  const size = high - low;
  const between = size > 3 * step ? 2 * step : step;
  return {
    labels: Array.from({ length: size / between + 1 }, (_, index) => low + index * between),
    top: -high - 0.1 * size,
    height: 1.6 * size,
    rows: [0.2, 0.4].map((part) => part * size - low),
    tick: 0.08 * size,
  };
}

// A line for each time that a drive brakes, with a mark where it begins. The mark also
// shows braking too short to have a visible length.
const brakingPath = (drive, row, tick) => drive.braking
  .map(([from, to]) => `M${from} ${row - tick}V${row + tick}M${from} ${row}H${to}`).join("");

// The same on the plan, where it follows the driven path.
const brakedPath = (drive) => drive.braking.map(([from, to]) => {
  const [first, last] = [Math.floor(from / TICK_MS), Math.ceil(to / TICK_MS)];
  const points = drive.x.slice(first, last + 1).map((x, index) => [x, drive.y[first + index]]);
  return `M${points.map((point) => planPoint(point).join(" ")).join("L")}`;
}).join("");

// Where one of the runs next begins to brake, or did before. After the last one comes the
// first again.
function brakingStart(pair, time, isForward) {
  const starts = pair.flatMap(({ braking }) => braking.map(([from]) => from)).sort((a, b) => a - b);
  return isForward
    ? starts.find((start) => start > time) ?? starts[0]
    : starts.findLast((start) => start < time) ?? starts.at(-1);
}

// Where the time axis has labels: every second, or closer together in short drives.
function axisTimes(duration) {
  const step = duration < 1500 ? 200 : duration < 3000 ? 500 : 1000;
  return Array.from({ length: Math.floor(duration / step) + 1 }, (_, index) => index * step);
}

// Calls seek with a part of the time axis, from 0 to 1, when the area is clicked or
// dragged. A press alone does nothing, because it may be the start of a vertical scroll.
function seekOn(area, seek) {
  const seekTo = (event) => {
    const { left, width } = area.getBoundingClientRect();
    seek(Math.min(Math.max((event.clientX - left) / width, 0), 1));
  };
  area.addEventListener("pointerdown", (event) => {
    if (!event.button) area.setPointerCapture(event.pointerId);
  });
  area.addEventListener("pointermove", (event) => {
    if (area.hasPointerCapture(event.pointerId)) seekTo(event);
  });
  area.addEventListener("click", seekTo);
}

// The one clock of the page. It calls show(time, isPlaying) after every change.
function createPlayer(show, requestFrame, cancelFrame) {
  let duration = 0;
  let elapsed = 0; // Not rounded, so that slow playback does not lose time.
  let rate = 1;
  let frame = null;
  let shownAt = null;

  const update = () => show(Math.floor(elapsed), frame !== null);
  const move = (time) => { elapsed = Math.min(Math.max(time, 0), duration); };

  function pause() {
    if (frame !== null) cancelFrame(frame);
    frame = null;
    update();
  }

  function advance(now) {
    if (shownAt !== null) move(elapsed + (now - shownAt) * rate);
    shownAt = now;
    frame = elapsed < duration ? requestFrame(advance) : null;
    update();
  }

  function play() {
    if (frame !== null) return;
    if (elapsed >= duration) elapsed = 0;
    shownAt = null;
    frame = requestFrame(advance);
    update();
  }

  function seek(time) {
    move(Math.round(time));
    pause();
  }

  return {
    play,
    pause,
    seek,
    toggle: () => (frame === null ? play() : pause()),
    // From the current position, in whole milliseconds.
    step: (change) => seek(Math.floor(elapsed) + change),
    restart: () => { seek(0); play(); },
    load: (newDuration, time) => { duration = newDuration; seek(time); },
    setRate: (newRate) => { rate = newRate; },
  };
}
