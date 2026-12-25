// Checks the words, numbers and times of report.js with nothing but Node:
//   node --test examples/viewer/report.test.mjs
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const names = ["FINDINGS", "isListed", "actionFor", "eventsOf", "openingEvent", "describe", "valueOf", "notesOn", "scaleOf", "describeScale", "placeAfter", "reach"];
const read = (name) => readFileSync(new URL(name, import.meta.url), "utf8");
const [model, script, style] = ["model.js", "report.js", "report.css"].map(read);
const report = vm.runInThisContext(`(() => {${model}\n${script}\nreturn { ${names.join(", ")} }; })()`);

// The style sheet without its comments, apart from its media queries.
const plain = style.replace(/\/\*[^]*?\*\//g, "");
const query = /@media([^{]+)\{((?:[^{}]*\{[^{}]*\})*)\s*\}/g;
const queries = [...plain.matchAll(query)].map(([, condition, rules]) => ({ condition, rules }));
const base = plain.replace(query, "");

// The last value that these rules give to a property of exactly this selector.
function declared(rules, selector, property) {
  const values = [...rules.matchAll(/([^{}]+)\{([^{}]*)\}/g)]
    .filter(([, selectors]) => selectors.split(",").some((one) => one.trim() === selector))
    .flatMap(([, , body]) => body.split(";").map((line) => line.split(/:(.*)/s).map((part) => part?.trim())))
    .filter(([name]) => name === property);
  return values.at(-1)?.[1];
}

// A drive with its lowest clearance, in mm, at the given time.
const drive = (outcome, end, lowest, least) => ({ outcome, end, lowest, clearance: { [lowest]: least } });
const finish = drive("finish", 7065, 4100, 360);
const later = drive("finish", 7117, 4057, 95);
const exit = drive("exit", 3990, 3990, -0.4);
const timeout = drive("timeout", 15000, 700, 1100);

const both = { findings: ["slower", "closer"], time: 52, clearance: -265 };
const slower = { findings: ["slower"], time: 1, clearance: 48 };
const closer = { findings: ["closer"], time: -3, clearance: -0.4 };
const better = { findings: [], time: -12, clearance: 20 };
const tie = { findings: [], time: 0, clearance: 0 };
const lost = { findings: ["lost"] };
const none = { findings: [] };

test("each finding has its own measured moment", () => {
  const events = (item, pair) => report.eventsOf(item, pair).map(({ label, time }) => [label, time]);
  assert.deepEqual(events(both, [finish, later]), [
    ["Slower: baseline finish", 7065], ["Clearance: candidate's minimum", 4057],
  ]);
  assert.deepEqual(events(lost, [finish, exit]), [["Lost: candidate exit", 3990]]);
  assert.deepEqual(events(lost, [finish, timeout]), [["Lost: candidate timeout", 15000]]);
  assert.deepEqual(events(none, [exit, exit]), []);
});

test("a case opens at the chosen finding or else at its earliest", () => {
  const opens = (category, item, pair) => report.openingEvent(category, item, pair)?.time;
  const pair = [finish, later];
  assert.deepEqual(["slower", "closer", "all", "lost"].map((key) => opens(key, both, pair)), [7065, 4057, 4057, 4057]);
  // Neither finding goes first when the minimum comes after the baseline's finish.
  const end = [finish, { ...later, lowest: 7100, clearance: { 7100: 95 } }];
  assert.deepEqual(["slower", "closer", "all"].map((key) => opens(key, both, end)), [7065, 7100, 7065]);
  assert.equal(opens("closer", slower, pair), 7065);
  assert.equal(opens("lost", lost, [finish, exit]), 3990);
  // The page then opens it like any other pair.
  for (const item of [none, better, tie]) assert.equal(opens("all", item, pair), undefined);
});

test("a case is in every list that has it and always among all", () => {
  const lists = (item) => ["all", ...Object.keys(report.FINDINGS)].filter((key) => report.isListed(key, item));
  assert.deepEqual([both, slower, lost, none].map(lists),
    [["all", "slower", "closer"], ["all", "slower"], ["all", "lost"], ["all"]]);
});

test("the action fits what there is to choose", () => {
  const { actionFor, FINDINGS } = report;
  const cases = [both, lost, none];
  assert.equal(actionFor("all", cases), "Choose a case to replay it from its earliest finding.");
  for (const key of ["lost", "slower", "closer"]) {
    assert.equal(actionFor(key, cases), FINDINGS[key].action);
    assert.match(actionFor(key, cases), /Choose a highlighted case/);
    // Nothing is highlighted then, but every case still opens.
    for (const others of [[none, tie, better], key === "lost" ? [both] : [lost]]) {
      assert.equal(actionFor(key, others), "No cases match. Choose any case to replay both drives.");
    }
  }
  assert.equal(actionFor("all", [none, tie, better]), "No case has a finding. Choose any case to replay both drives.");
});

test("differences say which way they go", () => {
  const say = (item, hasValues = false) => report.describe(item, [finish, later], hasValues);
  assert.equal(say(both), "52 ms slower, 0.265 m less minimum clearance");
  assert.equal(say(both, true),
    "52 ms slower (7.065 s to 7.117 s), 0.265 m less minimum clearance (0.360 m to 0.095 m)");
  assert.equal(say(better), "12 ms faster, 0.020 m more minimum clearance");
  assert.equal(say(closer), "3 ms faster, 0.400 mm less minimum clearance");
  assert.equal(say(tie), "Same time, same minimum clearance");
});

test("a drive that did not finish is not compared", () => {
  const say = (item, ...pair) => report.describe(item, pair, true);
  assert.equal(say(lost, finish, exit), "Lost finish: baseline finish at 7.065 s, candidate exit at 3.990 s");
  assert.equal(say(none, exit, timeout), "Neither finished: baseline exit at 3.990 s, candidate timeout at 15.000 s");
  assert.equal(say(none, exit, finish),
    "Only the candidate finished: baseline exit at 3.990 s, candidate finish at 7.065 s");
});

test("numbers belong to the chosen list and never hide a difference", () => {
  const shown = (category, items) => items.map((item) => report.valueOf(category, item, [finish, exit]));
  const items = [both, slower, closer, better, tie, lost, none];
  assert.deepEqual(shown("all", items), Array(7).fill(""));
  assert.deepEqual(shown("lost", items), ["", "", "", "", "", "3.990", ""]);
  assert.deepEqual(shown("slower", items), ["+52", "+1", "−3", "−12", "0", "", ""]);
  assert.deepEqual(shown("closer", items), ["−265", "+48", "−<1", "+20", "0", "", ""]);
});

test("the notes say what is in two lists and what is in none, for every count", () => {
  const notes = (...entries) => report.notesOn(entries.map(([item]) => item), entries.map(([, pair]) => pair));
  const [worse, lose, fail] = [[both, [finish, later]], [lost, [finish, exit]], [none, [exit, timeout]]];
  assert.deepEqual(notes(worse, worse, fail), [
    "In 2 cases the candidate was slower and came closer to the edge.",
    "Neither driver finished in 1 case.",
  ]);
  assert.deepEqual(notes(worse, lose, fail, fail), [
    "In 1 case the candidate was slower and came closer to the edge.",
    "Neither driver finished in 2 cases.",
  ]);
  assert.deepEqual(notes(lose), [
    "In no case was the candidate both slower and closer to the edge.",
    "At least one driver finished in every case.",
  ]);
  assert.deepEqual(notes([tie, [finish, finish]], [none, [exit, finish]]), [
    "There is no regression in any case.",
    "At least one driver finished in every case.",
    "Only the candidate finished in 1 case.",
    "Both finished without a finding in 1 case.",
  ]);
});

test("each list names its numbers and their unit", () => {
  const cues = Object.values(report.FINDINGS).map(({ cue }) => cue);
  assert.deepEqual(cues, ["Candidate end in s", "Extra time in ms", "Minimum clearance change in mm"]);
});

test("the scale does not call its largest differences better or worse", () => {
  const say = (cases) => report.describeScale(report.scaleOf(cases));
  const cases = [both, slower, lost, none];
  assert.deepEqual(report.scaleOf(cases), { time: 52, clearance: 265 });
  // The same runs the other way around, where the largest differences are gains.
  const swapped = cases.map((item) => ("time" in item ? { ...item, time: -item.time, clearance: -item.clearance } : item));
  assert.equal(say(swapped), say(cases));
  assert.equal(say(cases), "Longest bar: 52 ms or 0.265 m, worse or better. No bar is under 6 px.");
  assert.match(say([{ ...tie, clearance: 0.4 }]), /^Longest bar: 0.400 mm, /);
  assert.equal(say([tie, lost]), "");
});

test("the shortest bar is as long as the legend and the README say, with room inside", () => {
  const least = Number.parseFloat(declared(base, ".amount", "--least"));
  assert.ok(least - 2 >= 4, "a border of 1 px on both sides");
  assert.ok(report.describeScale({ time: 1, clearance: 0 }).includes(`No bar is under ${least} px`));
  assert.ok(read("../../README.md").includes(`at least ${least} px long`));
});

test("the arrow keys follow the layout and stop at its edges", () => {
  const after = (place, key, isUpright = false) => report.placeAfter(place, key, [5, 21], isUpright);
  assert.deepEqual(after([1, 5], "ArrowRight"), [1, 6]);
  assert.deepEqual(after([1, 5], "ArrowUp"), [0, 5]);
  assert.deepEqual(after([1, 5], "ArrowRight", true), [2, 5]);
  assert.deepEqual(after([1, 5], "ArrowUp", true), [1, 4]);
  assert.deepEqual([after([0, 0], "ArrowLeft"), after([4, 20], "ArrowDown")], [[0, 0], [4, 20]]);
  // From the fourth track to the fifth and back, in both layouts.
  for (const [isUpright, on, back] of [[false, "ArrowDown", "ArrowUp"], [true, "ArrowRight", "ArrowLeft"]]) {
    assert.deepEqual([after([3, 5], on, isUpright), after([4, 5], back, isUpright)], [[4, 5], [3, 5]]);
    assert.deepEqual(after([4, 5], on, isUpright), [4, 5]);
  }
  assert.deepEqual([after([2, 5], "Home"), after([2, 5], "End")], [[2, 0], [2, 20]]);
  for (const key of ["Enter", " ", "Tab", "a"]) assert.equal(after([1, 5], key), null);
});

test("a case is focused first and then scrolled to, no farther than it takes", () => {
  const calls = [];
  report.reach({
    focus: (options) => calls.push(["focus", options]),
    scrollIntoView: (options) => calls.push(["scroll", options]),
  });
  assert.equal(JSON.stringify(calls), '[["focus",{"preventScroll":true}],["scroll",{"block":"nearest"}]]');
});

test("long numbers have room in the narrowest window of each layout", () => {
  // Helvetica and Arial at 12 px: a digit, a sign and a point.
  const width = (text) => [...text].reduce((sum, letter) => sum + (letter === "." ? 3.4 : /\d/.test(letter) ? 6.7 : 7.1), 0);
  const numbers = [6042, -1100, 187, -926].map((value) =>
    report.valueOf("slower", { findings: ["slower"], time: value }, [finish, finish]));
  numbers.push(report.valueOf("lost", lost, [finish, timeout]));
  assert.deepEqual(numbers, ["+6042", "−1100", "+187", "−926", "15.000"]);

  // Columns of delays, beside the names of the tracks and inside margins of 16 px, with a
  // scrollbar and one line between two columns.
  const columnsOf = (template) => Number.parseFloat(template.split("/")[1]);
  const pixels = (text) => Number(text.match(/(\d+)px/)[1]);
  const layouts = queries.filter(({ rules }) => declared(rules, "#matrix", "grid-template"));
  assert.equal(layouts.length, 1);
  const wide = pixels(layouts[0].condition);
  const names = columnsOf(declared(layouts[0].rules, "#matrix", "grid-template"));
  const column = (wide - 15 - 2 * 16 - names) / 21 - 1;
  for (const text of numbers) assert.ok(column - width(text) >= 4, `${text}: ${column}`);

  // Five columns of tracks on a screen of 320 px and on the narrowest one with the usual
  // margins. The bars get what the numbers leave.
  const delays = columnsOf(declared(base, "#matrix", "grid-template"));
  const gap = Number(declared(base, ".case", "--room").match(/1ch\s*\+\s*(\d+)px/)[1]);
  assert.deepEqual([wide, names, delays, gap].map(Number.isFinite), Array(4).fill(true));
  const [narrow] = queries.filter(({ rules }) => declared(rules, "#overview", "--margin"));
  const margin = pixels(declared(narrow.rules, "#overview", "--margin"));
  for (const [screen, side] of [[320, margin], [pixels(narrow.condition) + 1, 16]]) {
    const cell = (screen - 2 * side - delays) / 5 - 1;
    for (const text of numbers.slice(0, 4)) {
      const room = text.length * 6.67 + gap;
      assert.ok(room - 3 >= width(text), text);
      assert.ok(cell - room >= 15, `${text} on ${screen} px: ${cell - room}`);
    }
    assert.ok(cell - width("15.000") >= 4);
  }
});

test("the names of five tracks and their counts fit their headings on a phone", () => {
  // Widths in Helvetica and Arial at 12 px.
  const narrow = { f: 3.3, i: 2.7, j: 2.7, l: 2.7, r: 4, t: 3.3, c: 6, s: 6, k: 6, v: 6, w: 8.7, m: 10, " ": 3.3, "-": 4, O: 9.3 };
  const width = (text) => [...text].reduce((sum, letter) => sum + (narrow[letter] ?? (/[A-Z]/.test(letter) ? 8.7 : 6.7)), 0);
  const [phone] = queries.filter(({ rules }) => declared(rules, "#overview", "--margin"));
  const margin = Number.parseFloat(declared(phone.rules, "#overview", "--margin"));
  const delays = Number.parseFloat(declared(base, "#matrix", "grid-template").split("/")[1]);
  const inside = (320 - 2 * margin - delays) / 5 - 2 * 2;
  assert.ok(width("Delay") < delays);
  const linesOf = (text) => text.split(" ").reduce((lines, word) => {
    assert.ok(width(word) <= inside, word);
    const longer = lines.length ? `${lines.at(-1)} ${word}` : word;
    return width(longer) <= inside ? [...lines.slice(0, -1), longer] : [...lines, word];
  }, []).length;
  const height = Number(base.match(/--head:\s*(\d+)px/)[1]);
  const names = ["Left corner", "Right corner", "S-bend", "Oval", "Chicane"];
  const kinds = ["lost", "slower", "reduced", "with a finding"];
  for (const name of names) for (const kind of kinds) {
    // Below the lines are 5 px and a border.
    const needed = (linesOf(name) + linesOf(`21 ${kind}`)) * 12 * 1.2 + 6;
    assert.ok(needed <= height, `${name}, ${kind}: ${needed}`);
  }
});

test("the rows of five tracks take no more height than they need", () => {
  const { rules } = queries.find(({ rules }) => declared(rules, "#matrix", "--row"));
  const row = declared(rules, "#matrix", "--row");
  const [, least, share, most] = row.match(/^clamp\((\d+)px, (\d+)vh \/ var\(--tracks\), (\d+)px\)$/).map(Number);
  const height = (screen, tracks) => Math.min(Math.max((share / 100) * screen / tracks, least), most);
  for (const screen of [640, 768, 800]) {
    const each = height(screen, 5);
    assert.ok(5 * each <= screen / 2, `${screen} px: ${each}`);
    // A number of 14 px below the middle, 4 px away from it, or the mark of one run.
    assert.ok(each / 2 >= 4 + 14 + 4, `${screen} px: ${each}`);
    // The longest bar is clearly longer than the shortest, which is 6 px.
    assert.ok(0.46 * each >= 4 * 6, `${screen} px: ${each}`);
  }
});
