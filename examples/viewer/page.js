"use strict";

{
  const data = JSON.parse(document.getElementById("data").textContent);
  // Whether a drive can change its speed. If not, the page has nothing about that.
  const isPaced = "speeds" in data.tracks[0].pairs[0][0];
  for (const run of [...data.runs, ...(data.baselines ?? [])]) {
    run.name = capitalized(run.name);
    run.short = capitalized(run.short);
  }

  const find = (selector, root = document) => root.querySelector(selector);
  const findAll = (selector, root = document) => [...root.querySelectorAll(selector)];
  const stamp = (id) => document.getElementById(id).content.firstElementChild.cloneNode(true);
  const setText = (element, text) => {
    if (element.textContent !== text) element.textContent = text;
  };
  const setReading = (cell, [number, unit]) => {
    setText(find("span", cell), number);
    setText(find("small", cell), unit);
  };
  const place = (element, [x, y]) => element.setAttribute("transform", `translate(${x} ${y})`);

  // How a drive ended, on a grid from -5 to 5.
  const MARKS = {
    exit: "M-4-4L4 4M4-4L-4 4",
    finish: "M-3.5-3.5H3.5V3.5H-3.5Z",
    timeout: "M-4.5 0H4.5",
  };

  // The height of the clearance plot in the units of its paths.
  const CLEARANCE = { top: -1200, height: 1260 };

  const timeline = find("#timeline");
  const playButton = find("#play");
  const plots = find("#plots");

  let track = null;
  let pair = null;
  let names = data.runs;
  let speeds = null; // The scale of their plot.
  let duration = 0;
  let report = null; // Only a page that begins with one has it.

  // Marks and type on the drawings keep their size on the screen. --u is the length of
  // one pixel in the units of the drawing, also for the ruler beside it.
  function fit(svg) {
    const { width, height } = svg.getBoundingClientRect();
    const box = svg.viewBox.baseVal;
    if (width && height) {
      svg.parentElement.style.setProperty("--u", Math.max(box.width / width, box.height / height));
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

  // The plot, the row and the difference that only changing speeds need.
  function createSpeedPanel() {
    find("main").classList.add("paced");
    find(".steering", plots).previousElementSibling.before(stamp("speed"));
    const row = find('[data-row="speed"]');
    row.lastElementChild.classList.add("difference");
    row.after(find("tr", stamp("acceleration")));
  }

  function createRun(index) {
    const root = stamp("run");
    const [plan, closeUp] = [find(".plan", root), find(".close-up", root)];
    const [own, other] = index ? [".b", ".a"] : [".a", ".b"];
    root.classList.add(own.slice(1));
    find("#runs").append(root);
    [plan, closeUp].forEach((svg) => sizes.observe(svg));
    // The plan has only the run's own path. The close-up has both.
    find(`.trace${other}`, plan).remove();
    // Where the run brakes, below its path.
    const braked = isPaced ? [plan, closeUp].map((svg) => {
      const band = find(`.trace${own}`, svg).cloneNode();
      band.setAttribute("class", `braked ${own.slice(1)}`);
      find(".trace", svg).before(band);
      return band;
    }) : [];

    const clearanceTrace = find(`.clearance .trace${own}`, plots);
    const clearanceEnd = find(`.clearance .mark${own}`, plots);
    const clearanceDot = find(`.clearance .dot${own}`, plots);
    const steeringTrace = find(`.steering .trace${own}`, plots);
    const speedDot = find(`.speed .dot${own}`, plots);
    const cell = (row) => find(`[data-row="${row}"] ${own}`);
    const rows = ["state", "clearance", "requested", "applied", "delay", "speed", "acceleration"];
    const cells = Object.fromEntries(rows.map((row) => [row, cell(row)]));
    let drive = null;
    let jumps = [];

    const inPlot = (element, time, value, { top, height }) => {
      element.style.left = `${(100 * time) / duration}%`;
      element.style.top = `${(100 * (-value - top)) / height}%`;
    };

    function jumpTo(moment) {
      const button = stamp("jump");
      button.classList.add(moment.kind);
      find(".mark path", button).setAttribute("d", MARKS[moment.kind] ?? "");
      find(".label", button).textContent = moment.label;
      find(".label", button).setAttribute("aria-hidden", "true");
      find(".spoken", button).textContent = `${names[index].name}, ${moment.spoken} `;
      find("b", button).textContent = moment.value;
      button.addEventListener("click", () => player.seek(moment.time));
      return { button, time: moment.time };
    }

    return {
      load() {
        drive = pair[index];
        const { name, role } = names[index];
        setText(find("h2 b", root), name);
        // Only the built-in drives have a role. The settings of others can differ.
        setText(find("h2 span", root), role || `${drive.delay} ms delay, ${speedRange(drive)}`);
        plan.setAttribute("viewBox", track.frame.join(" "));
        plan.setAttribute(
          "aria-label",
          `Plan of the ${track.name}. ${name}: ${drive.outcome} at ${seconds(drive.end)} s.`,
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
        inPlot(clearanceEnd, drive.end, drive.clearance[drive.end], CLEARANCE);
        find("path", clearanceEnd).setAttribute("d", MARKS[drive.outcome]);
        setText(cells.delay, `${drive.delay}`);
        if (!isPaced) {
          setText(cells.speed, `${drive.speed}`);
          return;
        }
        find(`.speed .trace${own}`, plots).setAttribute("d", speedPath(drive));
        find(`.speed .braking${own}`, plots)
          .setAttribute("d", brakingPath(drive, speeds.rows[index], speeds.tick));
        braked.forEach((band) => band.setAttribute("d", brakedPath(drive)));
      },
      show(time) {
        const at = planPoint(positionAt(drive, time));
        place(find(".disk", plan), at);
        place(find(".disk", closeUp), at);
        place(find(".world", closeUp), at.map((value) => -value));
        const held = Math.min(time, drive.end);
        inPlot(clearanceDot, held, clearanceAt(drive, time), CLEARANCE);
        if (isPaced) {
          const speed = speedAt(drive, time);
          inPlot(speedDot, held, speed, speeds);
          setText(cells.speed, metres(speed));
          setText(cells.acceleration, signed(metres(accelerationAt(drive, time))));
        }

        const steering = steeringAt(drive, time);
        const isHeld = time > drive.end;
        setText(cells.state, stateAt(drive, time));
        setReading(cells.clearance, reading(clearanceAt(drive, time)));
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
    report?.show(time);
    const difference = differences(pair, time);
    setReading(find('[data-row="clearance"] .difference'), difference.clearance);
    setText(find('[data-row="applied"] .difference'), difference.applied);
    if (isPaced) setText(find('[data-row="speed"] .difference'), speedDifference(pair, time));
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
  if (isPaced) createSpeedPanel();
  const runs = [0, 1].map(createRun);

  // The lines and labels of a plot at these heights in the units of its paths.
  function drawScale(plot, { top, height }, marks) {
    find(".traces", plot).setAttribute("viewBox", `0 ${top} ${duration} ${height}`);
    find(".hair", plot).setAttribute("d", marks.map(([at]) => `M0 ${-at}H${duration}`).join(""));
    findAll(".scale-label", plot).forEach((label) => label.remove());
    plot.prepend(...marks.map(([at, text]) => {
      const label = document.createElement("span");
      label.className = "scale-label";
      label.textContent = text;
      label.style.top = `${(100 * (-at - top)) / height}%`;
      return label;
    }));
  }

  function showNames() {
    names.forEach(({ short }, index) => {
      findAll(`.key.${"ab"[index]} b`).forEach((name) => setText(name, short));
    });
    // On a narrow screen this breaks before the minus sign and not inside a name.
    const [a, b] = names.map(({ short }) => short.replace(" ", "\u00a0"));
    setText(find("#difference"), `${b} −\u00a0${a}`);
  }

  // Without a time the pair opens where every other one does.
  function select(trackIndex, pairIndex, time) {
    track = data.tracks[trackIndex];
    pair = track.pairs[pairIndex];
    duration = endOf(pair);
    if (data.baselines) names = [data.baselines[pairIndex], data.runs[1]];
    showNames();

    const { top, height } = CLEARANCE;
    find(".clearance .traces", plots).setAttribute("viewBox", `0 ${top} ${duration} ${height}`);
    const limit = steeringScale(pair);
    drawScale(find(".steering", plots), { top: -12000 * limit, height: 24000 * limit }, [
      [10000 * limit, `+${limit}`], [0, "0"], [-10000 * limit, `−${limit}`],
    ]);
    if (isPaced) {
      speeds = speedScale(pair);
      const plot = find(".speed", plots);
      drawScale(plot, speeds, speeds.labels.map((speed) => [speed, speed / 1000]));
      const braking = pair.map((drive, index) => {
        const count = drive.braking.length;
        return `${names[index].name} has ${count} braking ${count === 1 ? "point" : "points"}`;
      });
      plot.setAttribute("aria-label", `Speed of both runs over time. ${braking.join(". ")}.`);
      const isNone = pair.every((drive) => !drive.braking.length);
      for (const button of findAll(".speed-panel button", plots)) button.disabled = isNone;
    }
    runs.forEach((run) => run.load());
    find("#axis").replaceChildren(...axisTimes(duration).map((time) => {
      const label = document.createElement("span");
      label.textContent = time / 1000;
      label.style.left = `${(100 * time) / duration}%`;
      return label;
    }));
    setText(find(".duration"), seconds(duration));
    timeline.max = duration;
    // This also stops a playback that still belongs to the last pair.
    player.load(duration, time ?? openingTime(pair));

    const results = pair.map((drive, index) =>
      `${names[index].name}: ${drive.outcome} at ${seconds(drive.end)} s`);
    setText(find("#selection"), `${capitalized(track.name)}. ${results.join(". ")}.`);
  }

  // The choice of the first run, beside a second one that stays the same.
  function createBaselines(setup) {
    const about = stamp("course-name");
    about.textContent = `${capitalized(data.tracks[0].name)}. ${data.runs[1].name}, compared with:`;
    find(".delay", setup).remove();
    setup.prepend(about);
    find("legend", setup).textContent = "Compared with";
    find("#tracks").append(...data.baselines.map(({ name }, index) => {
      const option = stamp("track");
      find("span", option).textContent = name;
      find("input", option).checked = !index;
      find("input", option).addEventListener("change", () => select(0, index));
      return option;
    }));
  }

  // The choice of track and delay. A page with one pair has none, and a report is one itself.
  function createSetup() {
    if (data.report) {
      const { seek, pause } = player;
      const page = { data, marks: MARKS, find, findAll, stamp, setText, select, seek, pause };
      report = createReport(page);
      return;
    }
    let [trackIndex, pairIndex] = data.first;
    const setup = find("#setup");
    if (data.baselines) {
      createBaselines(setup);
      return;
    }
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

  createSetup();
  select(...data.first);

  playButton.addEventListener("click", player.toggle);
  find("#restart").addEventListener("click", player.restart);
  find("#back").addEventListener("click", () => player.step(-100));
  find("#forward").addEventListener("click", () => player.step(100));
  const rate = find("#rate");
  rate.addEventListener("change", () => player.setRate(Number(rate.value)));
  timeline.addEventListener("input", () => player.seek(timeline.valueAsNumber));
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) player.pause();
  });

  if (isPaced) {
    const seekBraking = (isForward) =>
      player.seek(brakingStart(pair, timeline.valueAsNumber, isForward));
    find("#brake-back").addEventListener("click", () => seekBraking(false));
    find("#brake-next").addEventListener("click", () => seekBraking(true));
  }

  // All plots share the time axis of the timeline and can be dragged like it. Their
  // titles, scales and margins do nothing.
  for (const area of findAll(".plot .moving")) {
    seekOn(area, (part) => player.seek(part * duration));
  }
}
