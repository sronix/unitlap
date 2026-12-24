"use strict";

// The report that a page of --regressions begins with. The page itself says which findings
// a case has and how far its runs are apart. Here that only gets words and a place. A pair
// is the two drives of a case, the baseline first.

// Each list of findings: what its numbers are, what they are called beside a track, and the
// measured moment that shows one.
const FINDINGS = {
  lost: {
    name: "Lost finishes", rule: "only the baseline finished",
    cue: "Candidate end in s", kind: "lost",
    action: "Choose a highlighted case to replay it from the end of the candidate's drive.",
    moment: ([, candidate]) => ({ label: `Lost: candidate ${candidate.outcome}`, time: candidate.end }),
  },
  slower: {
    name: "Slower finishes", rule: "both finished, candidate later",
    cue: "Extra time in ms", kind: "slower",
    action: "Candidate minus baseline. Choose a highlighted case to replay it from the baseline's finish.",
    moment: ([baseline]) => ({ label: "Slower: baseline finish", time: baseline.end }),
  },
  closer: {
    name: "Reduced clearance", rule: "both finished, smaller minimum",
    cue: "Minimum clearance change in mm", kind: "reduced",
    action: "Candidate minus baseline. Choose a highlighted case to replay it from the candidate's minimum.",
    moment: ([, candidate]) => ({ label: "Clearance: candidate's minimum", time: candidate.lowest }),
  },
};
const ALL = {
  name: "All cases",
  cue: "Bars for time and minimum clearance", kind: "with a finding",
  action: "Choose a case to replay it from its earliest finding.",
};

const isListed = (category, { findings }) => category === "all" || findings.includes(category);

// What choosing a case does, also if there is none to highlight.
function actionFor(category, cases) {
  if (category === "all") {
    return cases.some(({ findings }) => findings.length) ? ALL.action
      : "No case has a finding. Choose any case to replay both drives.";
  }
  return cases.some((item) => isListed(category, item)) ? FINDINGS[category].action
    : "No cases match. Choose any case to replay both drives.";
}

// The moments of all findings of a case.
const eventsOf = ({ findings }, pair) =>
  findings.map((finding) => ({ finding, ...FINDINGS[finding].moment(pair) }));

// Where a case opens: at the finding that was chosen or else at the earliest. A case without
// one has no such time and opens like any other pair.
function openingEvent(category, item, pair) {
  const events = eventsOf(item, pair);
  return events.find(({ finding }) => finding === category)
    ?? events.sort((a, b) => a.time - b.time)[0];
}

// What sets the runs of a case apart. With values it also has those of each run.
function describe({ findings, time, clearance }, pair, hasValues) {
  if (time === undefined) {
    const isNone = pair.every(({ outcome }) => outcome !== "finish");
    const kind = findings.includes("lost") ? "Lost finish"
      : isNone ? "Neither finished" : "Only the candidate finished";
    const ends = pair.map(({ outcome, end }, index) =>
      `${index ? "candidate" : "baseline"} ${outcome}${hasValues ? ` at ${seconds(end)} s` : ""}`);
    return `${kind}: ${ends.join(", ")}`;
  }
  const values = (texts) => (hasValues ? ` (${texts.join(" to ")})` : "");
  const times = values(pair.map(({ end }) => `${seconds(end)} s`));
  const minima = values(pair.map((drive) => reading(drive.clearance[drive.lowest]).join(" ")));
  const later = time ? `${Math.abs(time)} ms ${time > 0 ? "slower" : "faster"}` : "Same time";
  const room = clearance
    ? `${reading(Math.abs(clearance)).join(" ")} ${clearance < 0 ? "less" : "more"}` : "same";
  return `${later}${times}, ${room} minimum clearance${minima}`;
}

// The number in a case while a list is chosen. No difference reads as zero.
function valueOf(category, { findings, time, clearance }, [, candidate]) {
  if (category === "lost") return findings.includes("lost") ? seconds(candidate.end) : "";
  const value = { slower: time, closer: clearance }[category];
  if (value === undefined) return "";
  const size = Math.abs(value);
  const text = size && size < 1 ? "<1" : `${Math.round(size)}`;
  return `${value < 0 ? "−" : value ? "+" : ""}${text}`;
}

// Sentences about how the lists overlap and what is in none of them.
function notesOn(cases, pairs) {
  const count = (test) => cases.filter((item, index) => test(item, pairs[index])).length;
  const finishes = (pair) => pair.filter(({ outcome }) => outcome === "finish").length;
  const inCases = (number) => `in ${number} ${number === 1 ? "case" : "cases"}`;
  const both = count(({ findings }) => findings.length > 1);
  const neither = count((item, pair) => !finishes(pair));
  const unchanged = count(({ findings }, pair) => !findings.length && finishes(pair) === 2);
  const gained = count(({ findings }, pair) => !findings.length && finishes(pair) === 1);
  const isWorse = cases.some(({ findings }) => findings.length);
  return [
    !isWorse ? "There is no regression in any case."
      : both ? `${capitalized(inCases(both))} the candidate was slower and came closer to the edge.`
        : "In no case was the candidate both slower and closer to the edge.",
    neither ? `Neither driver finished ${inCases(neither)}.` : "At least one driver finished in every case.",
    ...(gained ? [`Only the candidate finished ${inCases(gained)}.`] : []),
    ...(unchanged ? [`Both finished without a finding ${inCases(unchanged)}.`] : []),
  ];
}

// What the longest bars stand for: the largest differences, whichever run was better.
function scaleOf(cases) {
  const largest = (measure) => Math.max(0, ...cases.map((item) => Math.abs(item[measure] ?? 0)));
  return { time: largest("time"), clearance: largest("clearance") };
}

function describeScale({ time, clearance }) {
  const ends = [
    ...(time ? [`${time} ms`] : []), ...(clearance ? [reading(clearance).join(" ")] : []),
  ];
  return ends.length ? `Longest bar: ${ends.join(" or ")}, worse or better. No bar is under 6 px.` : "";
}

// The place that a key leads to from a track and a delay, if it is one that moves. On a
// narrow screen the tracks are beside each other and the delays go down.
function placeAfter([track, delay], key, [tracks, delays], isUpright) {
  const across = { ArrowLeft: -1, ArrowRight: 1 }[key] ?? 0;
  const down = { ArrowUp: -1, ArrowDown: 1 }[key] ?? 0;
  if (key === "Home") return [track, 0];
  if (key === "End") return [track, delays - 1];
  if (!across && !down) return null;
  const [byTrack, byDelay] = isUpright ? [across, down] : [down, across];
  const within = (value, count) => Math.min(Math.max(value, 0), count - 1);
  return [within(track + byTrack, tracks), within(delay + byDelay, delays)];
}

// Focuses a case and scrolls only as far as it takes to show all of it, below the headings
// that stay in sight.
function reach(button) {
  button.focus({ preventScroll: true });
  button.scrollIntoView({ block: "nearest" });
}

// Puts the report before the replay and shows one of them at a time. It leaves the drawing
// and the clock to the page, which gives it what it needs for that.
function createReport({ data, marks, find, findAll, stamp, setText, select, seek, pause }) {
  const { setting, cases } = data.report;
  const replay = find("main");
  const overview = stamp("report");
  const matrix = find("#matrix", overview);
  const detail = find("#detail", overview);
  const size = [data.tracks.length, data.delays.length];
  const drawMark = (svg, outcome) => find("path", svg).setAttribute("d", marks[outcome]);
  const pairAt = ([track, delay]) => data.tracks[track].pairs[delay];
  const caseAt = ([track, delay]) => cases[track][delay];
  const titleOf = ([track, delay]) =>
    `${capitalized(data.tracks[track].name)}, ${data.delays[delay]} ms delay`;

  let category = "all";
  let current = [0, 0]; // The one case that the Tab key reaches.
  let scrolled = 0;
  let events = [];

  document.title = "UnitLap regression report";
  data.runs.forEach(({ name }, index) => setText(findAll(".change .name", overview)[index], name));
  setText(find(".setting", overview), setting);
  setText(find("#notes", overview), notesOn(cases.flat(), data.tracks.flatMap(({ pairs }) => pairs)).join(" "));

  const measures = { slower: "time", closer: "clearance" };
  const largest = scaleOf(cases.flat());
  setText(find("#scale", overview), describeScale(largest));
  drawMark(find(".sample.lost svg", overview), "exit");
  findAll(".sample.ends svg", overview).forEach((svg) => drawMark(svg, "exit"));

  function createCase(place) {
    const [item, pair] = [caseAt(place), pairAt(place)];
    const cell = stamp("case");
    const button = find("button", cell);
    button.setAttribute("aria-label", `${titleOf(place)}. ${describe(item, pair, true)}`);
    for (const [finding, measure] of Object.entries(measures)) {
      if (!item[measure]) continue;
      const bar = document.createElement("i");
      bar.className = `amount ${finding}`;
      bar.classList.toggle("better", !item.findings.includes(finding));
      bar.style.setProperty("--size", Math.abs(item[measure]) / largest[measure]);
      button.append(bar);
    }
    if (item.time === undefined) {
      const isLost = item.findings.includes("lost");
      button.classList.add(isLost ? "lost" : "ends");
      pair.forEach(({ outcome }, index) => {
        if (isLost && !index) return;
        const mark = stamp("mark");
        if (!isLost) mark.classList.add("ab"[index]);
        drawMark(mark, outcome);
        button.append(mark);
      });
    }
    button.addEventListener("click", () => open(place));
    button.addEventListener("focus", () => {
      moveTo(place);
      tell(place);
    });
    button.addEventListener("blur", settle);
    button.addEventListener("pointerenter", () => tell(place));
    button.addEventListener("pointerleave", settle);
    button.addEventListener("keydown", (event) => {
      if (event.altKey || event.ctrlKey || event.metaKey || event.shiftKey) return;
      const isUpright = getComputedStyle(matrix).gridAutoFlow.startsWith("column");
      const next = placeAfter(place, event.key, size, isUpright);
      if (!next) return;
      event.preventDefault();
      reach(buttonAt(next));
    });
    return { cell, button };
  }

  matrix.style.setProperty("--tracks", size[0]);
  matrix.style.setProperty("--delays", size[1]);
  find("[role=row]", matrix).append(...data.delays.map((delay) => {
    const head = stamp("delay-head");
    head.textContent = delay;
    return head;
  }));
  const rows = data.tracks.map(({ name }, track) => {
    const root = stamp("track-row");
    find("span", root).textContent = capitalized(name);
    const items = data.delays.map((_, delay) => createCase([track, delay]));
    root.append(...items.map(({ cell }) => cell));
    matrix.append(root);
    return { count: find("small", root), buttons: items.map(({ button }) => button) };
  });
  const buttonAt = ([track, delay]) => rows[track].buttons[delay];

  function moveTo(place) {
    buttonAt(current).tabIndex = -1;
    current = place;
    buttonAt(current).tabIndex = 0;
  }

  // The case under the pointer or with the focus.
  function tell(place) {
    setText(detail, place ? `${titleOf(place)}. ${describe(caseAt(place), pairAt(place), true)}` : "");
  }

  function settle() {
    tell(matrix.contains(document.activeElement) ? current : null);
  }

  function choose(newCategory) {
    category = newCategory;
    matrix.dataset.category = category;
    const { cue, kind } = FINDINGS[category] ?? ALL;
    setText(find("#cue", overview), cue);
    setText(find("#action", overview), actionFor(category, cases.flat()));
    let longest = 1;
    rows.forEach(({ count, buttons }, track) => {
      const listed = cases[track].filter(({ findings }) =>
        (category === "all" ? findings.length : findings.includes(category)));
      setText(count, `${listed.length} ${kind}`);
      buttons.forEach((button, delay) => {
        const place = [track, delay];
        button.classList.toggle("other", !isListed(category, caseAt(place)));
        const value = valueOf(category, caseAt(place), pairAt(place));
        setText(find(".value", button), value);
        longest = Math.max(longest, value.length);
      });
    });
    matrix.style.setProperty("--chars", longest);
    settle();
  }

  const found = cases.flat().filter(({ findings }) => findings.length).length;
  const lists = [["all", { ...ALL, rule: `${found} with a finding` }], ...Object.entries(FINDINGS)];
  find("#categories", overview).append(...lists.map(([key, { name, rule }]) => {
    const option = stamp("category");
    const input = find("input", option);
    find("b", option).textContent = cases.flat().filter((item) => isListed(key, item)).length;
    find(".name", option).textContent = name;
    find("small", option).textContent = rule;
    input.checked = key === category;
    input.addEventListener("change", () => choose(key));
    return option;
  }));

  const opened = stamp("opened-case");
  find("#setup").replaceChildren(opened);

  function open(place) {
    const [item, pair] = [caseAt(place), pairAt(place)];
    moveTo(place);
    findAll("[aria-current]", matrix).forEach((button) => button.removeAttribute("aria-current"));
    buttonAt(place).setAttribute("aria-current", "true");
    setText(find("h2", opened), titleOf(place));
    setText(find("p", opened), describe(item, pair, false));
    events = eventsOf(item, pair).map(({ label, time }) => {
      const button = stamp("event");
      find("span", button).textContent = label;
      find("b", button).textContent = `${seconds(time)} s`;
      button.addEventListener("click", () => seek(time));
      return { button, time };
    });
    find("#events", opened).replaceChildren(...events.map(({ button }) => button));
    find("#events", opened).hidden = !events.length;

    // The replay measures its drawings, so it has to be visible first.
    scrolled = window.scrollY;
    overview.hidden = true;
    replay.hidden = false;
    select(...place, openingEvent(category, item, pair)?.time);
    window.scrollTo(0, 0);
    find("#return", opened).focus({ preventScroll: true });
  }

  find("#return", opened).addEventListener("click", () => {
    pause();
    replay.hidden = true;
    overview.hidden = false;
    // The window may have another size than before, so the case can be anywhere by now.
    window.scrollTo(0, scrolled);
    reach(buttonAt(current));
  });
  const keepInSight = () => {
    const { activeElement } = document;
    if (matrix.contains(activeElement)) activeElement.scrollIntoView({ block: "nearest" });
  };
  new ResizeObserver(keepInSight).observe(matrix);
  // On a phone the bars of the browser come and go while scrolling, which must not undo it.
  if (window.matchMedia("(pointer: fine)").matches) window.addEventListener("resize", keepInSight);

  replay.hidden = true;
  replay.before(overview);
  moveTo(current);
  choose(category);

  return {
    show(time) {
      for (const { button, time: moment } of events) {
        if (time === moment) button.setAttribute("aria-current", "time");
        else button.removeAttribute("aria-current");
      }
    },
  };
}
