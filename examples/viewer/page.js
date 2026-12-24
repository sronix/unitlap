"use strict";

{
  const data = JSON.parse(document.getElementById("data").textContent);

  const find = (selector, root = document) => root.querySelector(selector);
  const findAll = (selector, root = document) => [...root.querySelectorAll(selector)];
  const stamp = (id) => document.getElementById(id).content.firstElementChild.cloneNode(true);
  const setText = (element, text) => {
    if (element.textContent !== text) element.textContent = text;
  };
  const place = (element, [x, y]) => element.setAttribute("transform", `translate(${x} ${y})`);

  // How a drive ended, on a grid from -5 to 5.
  const MARKS = {
    exit: "M-4-4L4 4M4-4L-4 4",
    finish: "M-3.5-3.5H3.5V3.5H-3.5Z",
    timeout: "M-4.5 0H4.5",
  };

  // The heights of the two plots in the units of their paths.
  const CLEARANCE = { top: -1200, height: 1260 };
  const STEERING = { top: -1200, height: 2400 };

  const timeline = find("#timeline");
  const playButton = find("#play");
  const plots = find("#plots");

  let track = null;
  let pair = null;
  let duration = 0;

  // Marks and type on the drawings keep their size on the screen. --u is the length of
  // one pixel in the units of the drawing.
  function fit(svg) {
    const { width, height } = svg.getBoundingClientRect();
    const box = svg.viewBox.baseVal;
    if (width && height) {
      svg.style.setProperty("--u", Math.max(box.width / width, box.height / height));
    }
  }
  const sizes = new ResizeObserver((entries) => entries.forEach((entry) => fit(entry.target)));

  function drawCourse(svg) {
    for (const path of findAll(".course path", svg)) path.setAttribute("d", track.road);
    find(".lines", svg).replaceChildren(...track.lines.map((line) => {
      const group = stamp("line").firstElementChild;
      const number = /^\d$/.test(line.label);
      group.classList.add(number ? "gate" : line.label === "Start" ? "start" : "finish");
      place(group, line.at);
      find(".bar", group).setAttribute("transform", `rotate(${line.turned})`);
      const [x, y] = line.toward;
      place(find(".label", group), [20 * x, 20 * y]);
      const text = find("text", group);
      // Words grow away from the road, and numbers sit in the middle of their circle.
      const gap = number ? 15 : 9;
      text.setAttribute("x", gap * x);
      text.setAttribute("y", number ? gap * y : (gap + 3) * y);
      text.setAttribute("text-anchor", number || !x ? "middle" : x < 0 ? "end" : "start");
      find("circle", group).setAttribute("cx", gap * x);
      find("circle", group).setAttribute("cy", gap * y);
      text.textContent = line.label;
      return group;
    }));
  }

  function createRun(names, index) {
    const root = stamp("run");
    const [plan, closeUp] = [find(".plan", root), find(".close-up", root)];
    const [own, other] = index ? [".b", ".a"] : [".a", ".b"];
    root.classList.add(own.slice(1));
    find("h2 b", root).textContent = names.name;
    find("#runs").append(root);
    [plan, closeUp, find(".ruler", root)].forEach((svg) => sizes.observe(svg));
    // The plan has only the run's own path. The close-up has both.
    find(`.trace${other}`, plan).remove();

    const clearanceTrace = find(`.clearance .trace${own}`, plots);
    const clearanceEnd = find(`.clearance .mark${own}`, plots);
    const clearanceDot = find(`.clearance .dot${own}`, plots);
    const steeringTrace = find(`.steering .trace${own}`, plots);
    const cell = (row) => find(`[data-row="${row}"] ${own}`);
    const cells = Object.fromEntries(
      ["state", "clearance", "requested", "applied", "delay", "speed"].map((row) => [row, cell(row)]),
    );
    let drive = null;
    let jumps = [];

    const inPlot = (element, time) => {
      element.style.left = `${(100 * time) / duration}%`;
      const depth = -drive.clearance[time] - CLEARANCE.top;
      element.style.top = `${(100 * depth) / CLEARANCE.height}%`;
    };

    function jumpTo(moment) {
      const button = stamp("jump");
      button.classList.add(moment.kind);
      find(".mark path", button).setAttribute("d", MARKS[moment.kind] ?? "");
      find(".label", button).textContent = moment.label;
      find(".label", button).setAttribute("aria-hidden", "true");
      find(".spoken", button).textContent = `${names.name}, ${moment.spoken} `;
      find("b", button).textContent = moment.value;
      button.addEventListener("click", () => player.seek(moment.time));
      return { button, time: moment.time };
    }

    return {
      load() {
        drive = pair[index];
        // Saved drives have no role, and their settings can differ.
        const settings = `${drive.delay} ms delay, ${drive.speed} m/s`;
        setText(find("h2 span", root), names.role || settings);
        plan.setAttribute("viewBox", track.frame.join(" "));
        plan.setAttribute(
          "aria-label",
          `Plan of the ${track.name}. ${names.name}: ${drive.outcome} at ${seconds(drive.end)} s.`,
        );
        place(find(".scale", plan), track.bar);
        find(".views", root).classList.toggle("wide", track.frame[2] > 2 * track.frame[3]);
        for (const svg of [plan, closeUp]) {
          drawCourse(svg);
          find(`.trace${own}`, svg).setAttribute("d", drivenPath(drive));
          place(find(".end", svg), planPoint([drive.x.at(-1), drive.y.at(-1)]));
          find(".end path", svg).setAttribute("d", MARKS[drive.outcome]);
          fit(svg);
        }
        find(`.trace${other}`, closeUp).setAttribute("d", drivenPath(pair[1 - index]));

        jumps = moments(drive).map(jumpTo);
        find(".jumps", root).replaceChildren(...jumps.map(({ button }) => button));
        clearanceTrace.setAttribute("d", clearancePath(drive));
        steeringTrace.setAttribute("d", steeringPath(drive));
        inPlot(clearanceEnd, drive.end);
        find("path", clearanceEnd).setAttribute("d", MARKS[drive.outcome]);
        setText(cells.delay, `${drive.delay}`);
        setText(cells.speed, `${drive.speed}`);
      },
      show(time) {
        const at = planPoint(positionAt(drive, time));
        place(find(".disk", plan), at);
        place(find(".disk", closeUp), at);
        place(find(".world", closeUp), at.map((value) => -value));
        inPlot(clearanceDot, Math.min(time, drive.end));

        const steering = steeringAt(drive, time);
        const isHeld = time > drive.end;
        setText(cells.state, stateAt(drive, time));
        setText(cells.clearance, metres(clearanceAt(drive, time)));
        setText(cells.requested, curvature(steering.requested));
        setText(cells.applied, curvature(steering.applied));
        setText(find(".held", root), isHeld ? `Held at ${seconds(drive.end)} s` : "");
        for (const { button, time: moment } of jumps) {
          const isPassed = time >= moment;
          button.classList.toggle("passed", isPassed);
          setText(find(".progress", button), isPassed ? ", passed" : ", upcoming");
          if (time === moment) button.setAttribute("aria-current", "time");
          else button.removeAttribute("aria-current");
        }
        for (const svg of [plan, closeUp]) {
          findAll(".gate", svg).forEach((gate, gateIndex) => {
            gate.classList.toggle("passed", time >= drive.checkpoints[gateIndex]);
          });
        }
      },
    };
  }

  function show(time, isPlaying) {
    runs.forEach((run) => run.show(time));
    const difference = differences(pair, time);
    setText(find('[data-row="clearance"] .difference'), difference.clearance);
    setText(find('[data-row="applied"] .difference'), difference.applied);
    findAll(".elapsed").forEach((element) => setText(element, seconds(time)));
    findAll(".cursor").forEach((cursor) => {
      cursor.style.left = `${(100 * time) / duration}%`;
    });
    timeline.value = time;
    timeline.setAttribute("aria-valuetext", `${seconds(time)} seconds`);
    setText(playButton, isPlaying ? "Pause" : time === duration ? "Replay" : "Play");
  }

  const player = createPlayer(
    show,
    (callback) => requestAnimationFrame(callback),
    (frame) => cancelAnimationFrame(frame),
  );
  const runs = data.runs.map(createRun);

  function select(trackIndex, pairIndex) {
    track = data.tracks[trackIndex];
    pair = track.pairs[pairIndex];
    duration = endOf(pair);

    runs.forEach((run) => run.load());
    for (const [name, { top, height }] of [[".clearance", CLEARANCE], [".steering", STEERING]]) {
      find(`${name} .traces`, plots).setAttribute("viewBox", `0 ${top} ${duration} ${height}`);
    }
    find("#axis").replaceChildren(...axisTimes(duration).map((time) => {
      const label = document.createElement("span");
      label.textContent = time / 1000;
      label.style.left = `${(100 * time) / duration}%`;
      return label;
    }));
    setText(find(".duration"), seconds(duration));
    timeline.max = duration;
    // This also stops a playback that still belongs to the last pair.
    player.load(duration, openingTime(pair));

    const results = pair.map((drive, index) =>
      `${data.runs[index].name}: ${drive.outcome} at ${seconds(drive.end)} s`);
    setText(find("#selection"), `${capitalized(track.name)}. ${results.join(". ")}.`);
  }

  // The choice of track and delay. A page with one pair has none.
  function createSetup() {
    let [trackIndex, pairIndex] = data.first;
    const setup = find("#setup");
    if (!data.delays.length) {
      setup.replaceWith(stamp("course-name"));
      setText(find("#course-name"), capitalized(data.tracks[0].name));
      return;
    }
    const delay = find("#delay");
    const strips = findAll(".strip", setup);
    delay.max = data.delays.at(-1);
    delay.step = data.delays[1] - data.delays[0];
    delay.value = data.delays[pairIndex];

    const showDelay = () => {
      setText(find("#delay-value"), `${data.delays[pairIndex]} ms`);
      delay.setAttribute("aria-valuetext", `${data.delays[pairIndex]} milliseconds`);
    };
    // How each run ends at every delay, below the slider's positions.
    const showStrips = () => strips.forEach((strip, index) => {
      const drives = data.tracks[trackIndex].pairs.map((both) => both[index]);
      const finishes = drives.filter((drive) => drive.outcome === "finish").length;
      setText(
        find(".spoken", strip),
        `${data.runs[index].name} finishes at ${finishes} of ${drives.length} delays`,
      );
      find(".marks", strip).replaceChildren(...drives.map((drive, position) => {
        const mark = stamp("mark");
        find("path", mark).setAttribute("d", MARKS[drive.outcome]);
        mark.classList.add(drive.outcome);
        mark.style.left = `${(100 * position) / (drives.length - 1)}%`;
        return mark;
      }));
    });

    find("#tracks").append(...data.tracks.map(({ name }, index) => {
      const option = stamp("track");
      const input = find("input", option);
      find("span", option).textContent = capitalized(name);
      input.checked = index === trackIndex;
      input.addEventListener("change", () => {
        trackIndex = index;
        showStrips();
        select(trackIndex, pairIndex);
      });
      return option;
    }));
    delay.addEventListener("input", () => {
      pairIndex = data.delays.indexOf(delay.valueAsNumber);
      showDelay();
      select(trackIndex, pairIndex);
    });
    showDelay();
    showStrips();
  }

  data.runs.forEach(({ short }, index) => {
    findAll(`.key.${"ab"[index]} b`).forEach((name) => setText(name, short));
  });
  setText(find("#difference"), `${data.runs[1].short} − ${data.runs[0].short}`);
  createSetup();
  select(...data.first);

  playButton.addEventListener("click", player.toggle);
  find("#restart").addEventListener("click", player.restart);
  find("#back").addEventListener("click", () => player.step(-1));
  find("#forward").addEventListener("click", () => player.step(1));
  const rate = find("#rate");
  rate.addEventListener("change", () => player.setRate(Number(rate.value)));
  timeline.addEventListener("input", () => player.seek(timeline.valueAsNumber));
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) player.pause();
  });

  // The plots share the time axis of the timeline and can be clicked and dragged like
  // it. A press alone does nothing, because it may be the start of a vertical scroll.
  const scrub = (event) => {
    const { left, width } = plots.getBoundingClientRect();
    player.seek(((event.clientX - left) / width) * duration);
  };
  plots.addEventListener("pointerdown", (event) => {
    if (!event.button) plots.setPointerCapture(event.pointerId);
  });
  plots.addEventListener("click", scrub);
  plots.addEventListener("pointermove", (event) => {
    if (plots.hasPointerCapture(event.pointerId)) scrub(event);
  });
}
