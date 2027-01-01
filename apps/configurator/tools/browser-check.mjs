/**
 * Drive the built configurator in a real browser.
 *
 * W4 asks for the site to be verified "on ... supported browsers" and for
 * "connect/disconnect/reconnect and permission workflows" to be exercised. That
 * is a question about a browser, and jsdom cannot answer it: jsdom has no
 * layout, no Web Serial and no real event loop for a serial chooser. So this
 * runs the actual page in an actual browser and reports what happened.
 *
 * Three modes, and the third exists because the second does not run everywhere:
 *
 *   chrome           has Web Serial. It can be driven through the whole
 *                    workflow: connect, disconnect, reconnect.
 *   chrome-noserial  Chrome with `Navigator.prototype.serial` deleted before
 *                    the app loads. This exercises the branch a person on
 *                    Firefox or Safari lands in — "the page says so rather than
 *                    throwing" — without needing Firefox to be launchable.
 *                    It is a simulation of the capability, not of the browser:
 *                    it proves what the app does when the API is absent, and
 *                    nothing about Firefox's rendering, layout or events.
 *   firefox          the real thing, when it can be launched. On the machine
 *                    this was written on it cannot (see tools/verify-browser.sh),
 *                    and the script says so instead of reporting a pass.
 *   mavlink          Chrome, the local bridge, and an ArduPilot stand-in
 *                    behind it. This is the only mode where the bytes the page
 *                    reads were built by something other than this repository:
 *                    tools/mavlink_fake_vehicle.py encodes every frame with
 *                    pymavlink, the reference implementation, and decodes the
 *                    page's two writes with it as well. The page under test is
 *                    the third workspace — a vehicle that is not ours — and
 *                    what is checked is mostly what is *absent* from it.
 *
 * The board in the other modes is the demo board, which is a protocol peer
 * inside the page rather than a mock of the interface: it produces frames the
 * same decoder parses and answers commands the same client sends. **No physical
 * board is touched by this script** and none is claimed to be.
 *
 * **What this script cannot reach, stated rather than left to be noticed:**
 * the MSP workspace — the page for a Betaflight or INAV board — is not visited
 * by any mode here, and there is no mode that could visit it. The app reaches
 * that page only over a serial transport whose far end answers MSP, and nothing
 * in this app produces such a transport: the demo board speaks AerialKit's own
 * protocol. So the foreign page's evidence is `tests/ui.test.tsx`, which
 * renders it in jsdom against captured frames from the repository's own
 * stand-in, and it is *not* browser evidence. Before 2026-10-02 that page had
 * no write on it and the gap was small; it now has a write, so the gap is worth
 * naming. Closing it means giving the app a demo transport that answers MSP,
 * which is a feature and a hazard — a fake Betaflight in a page whose point is
 * telling boards apart — and is not something to slip in under a browser check.
 *
 * Usage:  node tools/browser-check.mjs <base-url> <chrome|chrome-noserial|firefox|mavlink>
 * Exits 0 when every check passes, 1 when a check fails, 3 when the browser —
 * or, in mavlink mode, the bridge or the vehicle behind it — could not be
 * started at all (a different fact from a failing check, and one that must not
 * be reported as either a pass or a failure of the app).
 * Requires `puppeteer-core` to be resolvable; see tools/verify-browser.sh.
 */

import { spawn } from 'node:child_process';
import { mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const MODES = ['chrome', 'chrome-noserial', 'firefox', 'mavlink'];
const [baseUrl, mode = 'chrome'] = process.argv.slice(2);
if (!baseUrl) {
  console.error(`usage: browser-check.mjs <base-url> <${MODES.join('|')}>`);
  process.exit(2);
}
if (!MODES.includes(mode)) {
  console.error(`unknown mode ${mode}; expected ${MODES.join(', ')}`);
  process.exit(2);
}
const which = mode === 'firefox' ? 'firefox' : 'chrome';
const stripSerial = mode === 'chrome-noserial';
const isMavlink = mode === 'mavlink';

/**
 * The vehicle behind the bridge, and how long until it arms.
 *
 * Arm-after is not decoration: an armed-state transition is the one thing on
 * this page that can only be observed over time, and the alternative to making
 * the vehicle do it is to assert the banner once and call it verified.
 *
 * **It was 10, and 10 stopped being enough the moment a write check was added
 * after the parameter-table read.** The check did not fail: it clicked a
 * *disabled* button — `clickButton` finds a button and clicks it without
 * testing `disabled` — and then asserted on a page nothing had happened to.
 * The write check now states its own precondition (the banner reads Disarmed)
 * instead of assuming the clock, and the margin is wide enough that it is a
 * precondition rather than a race. The cost is a longer wait at the end, and a
 * wait is not a timeout: the deadline below is this number plus twelve.
 */
const ARM_AFTER_S = 25;

/** Neither of these is from npm; both are paths in this repository. */
const BRIDGE_JS = fileURLToPath(new URL('../bridge/index.js', import.meta.url));
const VEHICLE_PY = fileURLToPath(
  new URL('../../../firmware/tools/mavlink_fake_vehicle.py', import.meta.url),
);
const BRIDGE_PORT = Number(process.env.AK_BRIDGE_PORT ?? 8791);
const BRIDGE_URL = `ws://127.0.0.1:${BRIDGE_PORT}/ak`;

let bridge = null;
const stopBridge = () => {
  if (bridge !== null && bridge.exitCode === null) bridge.kill('SIGKILL');
  bridge = null;
};
process.on('exit', stopBridge);

if (isMavlink) {
  console.log(`== bridge: node bridge/index.js --port ${BRIDGE_PORT} --stdio python3 mavlink_fake_vehicle.py --arm-after ${ARM_AFTER_S}`);
  bridge = spawn(
    process.execPath,
    [BRIDGE_JS, '--port', String(BRIDGE_PORT), '--stdio', 'python3', VEHICLE_PY,
     '--arm-after', String(ARM_AFTER_S)],
    { stdio: ['ignore', 'pipe', 'pipe'] },
  );
  // The bridge prints its source and its address on stderr and stdout
  // respectively; waiting for the address is waiting for the thing the page
  // will connect to, rather than sleeping and hoping.
  // A bridge that is *up* whose vehicle child died is the case this had no
  // answer for, and it is the case that actually happened. The bridge listens,
  // the page connects, nothing ever answers, and every check below fails — as
  // twenty-five failures of the app, which is not what they are. The vehicle's
  // own reason arrives on the bridge's stderr (the bridge relays its child's),
  // so it is collected while the bridge comes up and the run stops as not-run
  // instead.
  //
  // This was not hypothetical: with the `upstream/pymavlink-2.4.49` oracle
  // absent between 2026-09-30 and 2026-10-01, this family printed
  // `25 FAILED` and one `..` note, and the note was the only true line in it.
  // The four checks that fail on a working oracle are a separate, real finding;
  // these twenty-five were not a finding at all.
  let vehicleGone = null;
  const ready = await new Promise((resolve) => {
    const timer = setTimeout(() => resolve(false), 8000);
    const look = (chunk) => {
      const text = String(chunk);
      const died = /mavlink_fake_vehicle: .*(no |error|Traceback)/i.exec(text);
      if (died !== null) vehicleGone = died[0].trim();
      if (text.includes('listening on')) {
        clearTimeout(timer);
        resolve(true);
      }
    };
    bridge.stdout.on('data', look);
    bridge.stderr.on('data', (chunk) => {
      process.stderr.write(`  ..    bridge  ${chunk}`);
      look(chunk);
    });
    bridge.on('exit', (code) => {
      clearTimeout(timer);
      resolve(false);
      if (code !== 0) console.error(`  !!    the bridge exited with ${code}`);
    });
  });
  // The child's complaint and the bridge's "listening" line are two streams, so
  // their order is not fixed. Waiting for both to have had their say is what
  // makes this a decision rather than a race — and it is 600 ms, not a sleep
  // that has to be long enough.
  if (ready) await new Promise((resolve) => setTimeout(resolve, 600));
  if (vehicleGone !== null) {
    console.error(`  !!    the fake vehicle did not start: ${vehicleGone}`);
    console.error('  !!    this is NOT a pass and NOT a failure of the app — nothing was tested.');
    stopBridge();
    process.exit(3);
  }
  if (!ready) {
    console.error('  !!    the bridge did not come up; NOTHING WAS TESTED.');
    console.error('  !!    this is not a pass and not a failure of the app.');
    stopBridge();
    process.exit(3);
  }
}

const EXECUTABLE = {
  chrome: process.env.CHROME_PATH || '/usr/bin/google-chrome',
  firefox: process.env.FIREFOX_PATH || '/usr/bin/firefox',
};

const puppeteer = (await import('puppeteer-core')).default;

let failures = 0;
const check = (label, ok, detail = '') => {
  console.log(`  ${ok ? 'ok  ' : 'FAIL'}  ${label}${detail ? `  ${detail}` : ''}`);
  if (!ok) failures++;
};
const note = (label, detail) => console.log(`  ..    ${label}  ${detail}`);

const launch = { executablePath: EXECUTABLE[which], headless: true, args: ['--no-sandbox', '--disable-gpu'] };
if (which === 'chrome') launch.args.push('--ignore-certificate-errors');
if (which === 'firefox') launch.browser = 'firefox';

console.log(`== ${mode}: ${EXECUTABLE[which]}`);
let browser;
try {
  browser = await puppeteer.launch(launch);
} catch (error) {
  console.error(`  !!    could not launch ${which}: ${String(error).split('\n')[0]}`);
  console.error(`  !!    this is NOT a pass and NOT a failure of the app — nothing was tested.`);
  stopBridge();
  process.exit(3);
}
note('browser version', await browser.version());

const page = await browser.newPage();
await page.setViewport({ width: 1440, height: 1000 });

// Remove Web Serial before any app code runs, so `'serial' in navigator` is
// false from the very first line — the same thing a Firefox or Safari user's
// browser reports. Must be done on the prototype: `navigator.serial` is an
// accessor on `Navigator.prototype`, so deleting it from the instance is a
// no-op that would leave the property visible and the test meaningless.
if (stripSerial) {
  await page.evaluateOnNewDocument(() => {
    delete Navigator.prototype.serial;
  });
}

const consoleErrors = [];
const pageErrors = [];
const failedRequests = [];
page.on('console', (m) => { if (m.type() === 'error') consoleErrors.push(m.text()); });
page.on('pageerror', (e) => pageErrors.push(String(e.message ?? e)));
page.on('requestfailed', (r) => failedRequests.push(`${r.url()} — ${r.failure()?.errorText}`));

await page.goto(baseUrl, { waitUntil: 'networkidle0', timeout: 30000 });

// 1. It loaded, and it loaded completely.
const title = await page.title();
check('the page loaded and has a title', title.length > 0, JSON.stringify(title));
check('no failed requests', failedRequests.length === 0, failedRequests.join('; '));
check('no uncaught page errors on load', pageErrors.length === 0, pageErrors.join('; '));

// 2. What this browser actually offers — asked of the browser, not inferred.
const caps = await page.evaluate(() => ({
  serial: 'serial' in navigator,
  origin: location.origin,
  secureContext: window.isSecureContext,
  assetScripts: [...document.querySelectorAll('script[src]')].map((s) => s.getAttribute('src')),
}));
note('origin', caps.origin);
note("'serial' in navigator", String(caps.serial));
note('isSecureContext', String(caps.secureContext));
check('the page is a secure context (Web Serial requires one)', caps.secureContext === true);
check(
  'every script came from the subpath it was built for',
  caps.assetScripts.every((s) => s.startsWith(new URL(baseUrl).pathname)),
  caps.assetScripts.join(', '),
);

const clickButton = async (name) =>
  page.evaluate((n) => {
    const b = [...document.querySelectorAll('button')].find(
      (x) => x.textContent.trim().toLowerCase() === n.toLowerCase(),
    );
    if (!b) return false;
    b.click();
    return true;
  }, name);

const settle = (ms = 2000) => new Promise((r) => setTimeout(r, ms));
const bodyText = () => page.evaluate(() => document.body.innerText);

const buttons = () =>
  page.evaluate(() =>
    [...document.querySelectorAll('button')].map((b) => ({ text: b.textContent.trim(), disabled: b.disabled })),
  );

// Panels are found by their *class*, not their tag, and this is not a detail.
//
// These three lookups were `section.panel` until 2026-10-01. `Panel` stopped
// rendering a `<section>` when it moved onto Blueprint's `Card`, which draws a
// `<div>` — so the selector matched nothing and every check using it reported
// `no panel` against a page that was drawing the panel perfectly well. That was
// fifteen failures in `chrome` mode, all of them the check's fault and none of
// them the app's. A check that cannot pass is not evidence either way: for as
// long as this one could not pass, the Receiver and Sensors tabs had no browser
// evidence at all, and the run said otherwise.
//
// The class survives a change of element; the `h2` title is what keeps the
// match from landing on the wrong panel.

if (isMavlink) {
  // The bridge transport, chosen the way a person chooses it. The default
  // address is the same one, so this is not a workaround for a fixed port —
  // it is the form being driven, and the check below is that what was typed
  // is what the page kept.
  await page.select('select[aria-label="Connection"]', 'bridge');
  const urlField = await page.$('input[aria-label="Bridge address"]');
  if (urlField === null) {
    check('the bridge address field is offered when the bridge is chosen', false);
  } else {
    // Select-all then type, rather than a triple click: triple-click selects a
    // *line* in some input implementations and nothing at all in others, and
    // the failure it produces is a silently concatenated address that only
    // shows up as a refused connection much later.
    await urlField.click();
    await page.keyboard.down('Control');
    await page.keyboard.press('KeyA');
    await page.keyboard.up('Control');
    await urlField.type(BRIDGE_URL);
    const held = await page.$eval('input[aria-label="Bridge address"]', (el) => el.value);
    check('the bridge address field took what was typed into it', held === BRIDGE_URL, held);
  }

  check('a Connect button is present', await clickButton('Connect'));
  // Detection listens for 1.5 s before it will call anything MAVLink, and the
  // vehicle heartbeats at 1 Hz on a phase of its own.
  await settle(4000);
  let text = await bodyText();

  check('the page says which autopilot answered', text.includes('ArduPilot'), 'from the heartbeat');
  check('and what airframe it is', /quadrotor/i.test(text));
  check(
    'and which framing is on the wire, not the version field',
    /v2 on the wire/.test(text),
  );
  check('the armed state is read from a heartbeat', /from a heartbeat/i.test(text));
  check('and the vehicle is reported disarmed', /Disarmed/.test(text));
  // This check read `read-only` until milestone 13, and it was asserting a
  // sentence that had become false — the detection line is the first thing a
  // person reads about a board they have plugged in, so it is the worst place
  // on the page for a stale word. Both directions are checked now: the word is
  // gone, and what replaced it is there.
  check('the detection line no longer calls the vehicle read-only', !/read-only/i.test(text));
  check(
    'and says which of it is writable instead',
    /parameters readable, and one writable while disarmed/i.test(text),
  );

  // The safety property, checked against the rendered page rather than the
  // source: a MAVLink vehicle accepts arm, mode, mission and parameter writes,
  // and this page must offer none of them.
  //
  // **`write` came out of this regex in milestone 13 and that is the whole of
  // the loosening.** It is deliberate, it is the record of the decision, and it
  // is bought back below rather than dropped: `Write` is named in the
  // whitelist, and the whitelist is the check that actually holds the line,
  // because a blacklist can only fail for a control somebody thought to name.
  // The two controls the page now has that change the vehicle — a telemetry
  // rate and one parameter — are the only two that may.
  const offered = await buttons();
  const forbidden = offered.filter((b) =>
    /\b(arm|disarm|take ?off|land|mission|upload|reboot|flight ?mode|save|set)\b/i.test(b.text),
  );
  check(
    'no button on the page could arm, fly, upload or persist anything',
    forbidden.length === 0,
    forbidden.map((b) => b.text).join(' | '),
  );
  // A whitelist rather than a blacklist, and that is the point: the check
  // above can only fail for a control somebody thought to name, while this one
  // fails for *any* button that is not one of the eight this page is supposed
  // to have. A "Calibrate" or an "Advanced" added later lands here.
  const ALLOWED = [
    'Read parameters',
    'Disconnect',
    'Read the table',
    'Attitude at 4 Hz',
    'Position at 4 Hz',
    'Airspeed and heading at 4 Hz',
    'RC channels at 4 Hz',
    // One per parameter row, and the reason the regex above lost `write`.
    'Write',
  ];
  const unexpected = offered.map((b) => b.text).filter((label) => !ALLOWED.includes(label));
  check(
    'and every control on it is one of the eight it is meant to have',
    unexpected.length === 0,
    unexpected.join(' | ') || `${offered.length} buttons, all expected`,
  );
  check(
    'the page states what it cannot do',
    text.includes('sends exactly three messages'),
    'MAV_LIMITATIONS',
  );
  check(
    'and says the armed gate is this app\'s own rather than the vehicle\'s',
    /gated by this app and not by the vehicle/i.test(text),
  );

  // Live telemetry. The vehicle streams nothing until it is asked, which is
  // what a real one does — so the panel is empty until the rate button is
  // pressed, and this is the write path exercised end to end: page → bridge →
  // pymavlink's decoder → the vehicle's own answer.
  check('the live panel is empty before anything is asked for', /attitude\s*\?/i.test(text));
  check('a rate button is offered', await clickButton('Attitude at 4 Hz'));
  await settle(2500);
  text = await bodyText();
  check('the vehicle answered the rate request with an ack', /command 511/.test(text), 'COMMAND_ACK');
  check('and the ack says it was accepted', /accepted/i.test(text));
  check('the vehicle is now streaming attitude', /\d+(\.\d+)?° roll/.test(text));
  check('and position', /52\.1\d+, 4\.98\d+/.test(text));
  check('and battery', /12\.6\d V/.test(text));
  check('and GPS', /11 satellites/i.test(text));
  check('the trace says what was asked for', /asked for message 30 at 4 Hz/i.test(text));

  // The parameter table. MAVLink has one command that really does enumerate
  // them, so this is the difference between this page and the MSP one.
  check('a Read parameters button is present', await clickButton('Read parameters'));
  await settle(2500);
  text = await bodyText();
  check('the whole table came back', /RATE_RLL_P/.test(text));
  check('all forty, with the last one closing the list', /index 39 of 40/.test(text));

  // **The write, end to end, against a vehicle that answers it with silence.**
  //
  // This is the orphan the fake vehicle was kept silent for. MAVLink has no
  // reply meaning "refused": a real ArduPilot answers a read-only parameter
  // with an ordinary `PARAM_VALUE` carrying the old value, and a link that
  // dropped the frame answers nothing at all. So "sent, and the vehicle has not
  // answered yet" is a real outcome that has to be reachable and has to be
  // *drawn*, and the only way to know it is reachable is to press the button
  // and read the page. Everything before this point has been the unit tests'
  // version of the same claim.
  const armedWord = () =>
    page.evaluate(() => document.querySelector('.armed .headline span')?.textContent.trim() ?? null);

  // The precondition, asserted rather than assumed. This is what the 10-second
  // version of `ARM_AFTER_S` got wrong: the vehicle had armed before this point,
  // the button was disabled, the click went nowhere, and every check below it
  // was reading a page that had not changed. `clickButton` cannot catch that —
  // it finds a button and clicks it without looking at `disabled` — so the
  // armed state is read here, in words, before anything is typed.
  check(
    'the vehicle is still disarmed where the write check begins',
    (await armedWord()) === 'Disarmed',
    `the banner reads ${JSON.stringify(await armedWord())}`,
  );

  const rowInput = await page.$('input[aria-label="new value for RATE_RLL_P"]');
  if (rowInput === null) {
    check('a parameter row offers a field to write into', false);
  } else {
    check('a parameter row offers a field to write into', true);
    await rowInput.click();
    await rowInput.type('0.75');
    // Found *and* live. `clickButton` only answers the first half, which is the
    // whole reason the precondition above exists.
    const writeLive = await page.evaluate(() => {
      const b = [...document.querySelectorAll('button')].find(
        (x) => x.textContent.trim() === 'Write',
      );
      if (b === undefined) return 'no Write button';
      if (b.disabled) return `disabled: ${b.title}`;
      b.click();
      return null;
    });
    check('the row\'s Write button is live while the vehicle is disarmed', writeLive === null, writeLive ?? '');
    // The session's own timeout is 2 s, so this is a wait for the answer that
    // is not coming rather than a guess at how long a slow machine takes.
    await settle(3000);
    text = await bodyText();
    check(
      'the write went out and is reported unresolved, not done',
      /the vehicle has not answered yet/i.test(text),
    );
    check(
      'and it is not reported as agreed',
      !/the vehicle agreed/i.test(text),
    );
  }

  // The armed transition, which only time can produce. Polled rather than
  // slept for, so a slow machine reports a failure instead of a false pass.
  //
  // The banner's own headline, not the page's whole text. This read
  // `/\bArmed\b/.test(document.body.innerText)` until 2026-10-01, and it could
  // not match: the headline and the line under it are separate spans with a
  // flex `gap` between them and no character in the DOM, so `innerText` glued
  // them into "Armedfrom a heartbeat 2 s ago" — a word boundary that isn't
  // there, and a check that reported the transition missing while the page was
  // drawing it. `src/ui/mavlink.tsx` now carries the space as well; asking the
  // banner directly is what keeps this from depending on it.
  const deadline = Date.now() + (ARM_AFTER_S + 12) * 1000;
  let word = null;
  while (Date.now() < deadline) {
    word = await armedWord();
    if (word === 'Armed') break;
    await settle(500);
  }
  check('the vehicle armed, and the page followed it', word === 'Armed', `the banner reads ${JSON.stringify(word)}`);
  check('the change was reported rather than absorbed', /the vehicle is now ARMED/.test(await bodyText()));

  // **And the write gate closes, checked in the DOM rather than in the source.**
  //
  // This is the armed gate earning its keep: the field, the value and the row
  // are all still there and the button is dead, with the reason on its tooltip.
  // A gate that only existed in the session would pass every unit test above
  // and still leave a live control on a page attached to an armed aircraft.
  const armedRows = await page.evaluate(() =>
    [...document.querySelectorAll('button')]
      .filter((b) => b.textContent.trim() === 'Write')
      .map((b) => ({ disabled: b.disabled, title: b.title })),
  );
  check('there are parameter rows to gate', armedRows.length > 0, `${armedRows.length} rows`);
  check(
    'every write is disabled while the vehicle is armed',
    armedRows.length > 0 && armedRows.every((b) => b.disabled),
    armedRows.filter((b) => !b.disabled).length + ' still live',
  );
  check(
    'and each one says why on the control',
    armedRows.every((b) => /armed/i.test(b.title)),
    armedRows[0]?.title ?? 'no rows',
  );

  // Disconnect and reconnect, on a link that has been streaming — the case
  // where a stale frame or a stale parameter table would show up.
  check('a Disconnect button is present', await clickButton('Disconnect'));
  await settle(1000);
  text = await bodyText();
  check('it is back to the connect form', /Connect/.test(text) && !/RATE_RLL_P/.test(text));
  check('Connect is offered again', await clickButton('Connect'));
  await settle(4000);
  text = await bodyText();
  check('it reconnected to the vehicle', /ArduPilot/.test(text) && /quadrotor/i.test(text));
  // The word here was `read-only` until milestone 13; the point of the check is
  // that the *detection line* is drawn again on reconnect rather than the page
  // assuming what it found last time, so it keys on the sentence that replaced
  // it rather than on the word.
  check(
    'and re-detected it as MAVLink rather than assuming',
    /parameters readable, and one writable while disarmed/i.test(text),
  );
} else if (which === 'firefox' || stripSerial) {
  // Web Serial is absent. The property under test is that the page says so
  // rather than throwing or quietly hiding the option.
  if (caps.serial) {
    // Firefox behind a pref, say. Not the negative case, and saying so is
    // better than reporting a vacuous pass.
    note('this browser exposes navigator.serial', 'the no-Web-Serial branch is NOT exercised — no claim made');
    check('the negative case was reached', false, 'navigator.serial is present, so nothing was tested here');
  } else {
    // What the app actually does, which is better than what this check first
    // asserted: the USB serial option stays *visible* and is marked unavailable
    // and disabled, rather than being hidden — so a person on Firefox can see
    // that the option exists and why it is greyed out.
    //
    // The "This browser has no Web Serial" notice is NOT asserted here, because
    // it is unreachable from this state: it renders only when the chosen
    // transport is 'serial', and the only way to choose that is the select
    // option that is disabled precisely when the notice would apply. It is
    // covered where it is reachable — tests/ui.test.tsx:307 renders the form
    // with serial chosen.
    const option = await page.evaluate(() => {
      const o = document.querySelector('select[aria-label="Connection"] option[value="serial"]');
      return o ? { text: o.textContent.trim(), disabled: o.disabled } : null;
    });
    check('the USB serial option is still shown, not hidden', option !== null);
    check('it is marked unavailable in this browser', /not available/i.test(option?.text ?? ''), option?.text ?? '');
    check('and it cannot be chosen', option?.disabled === true);

    const text = await bodyText();
    check('the demo board is still offered when the cable cannot be', /demo/i.test(text));
    check('the bridge is still offered when the cable cannot be', /bridge/i.test(text));
    const connectEnabled = await page.evaluate(
      () => !([...document.querySelectorAll('button')].find((b) => /^connect$/i.test(b.textContent))?.disabled ?? true),
    );
    check('Connect is still usable for the transports that do work', connectEnabled === true);
  }
} else {
  check('the browser has Web Serial', caps.serial === true);

  // 3. Explicitly choose the demo; a serial-capable browser defaults to USB.
  await page.select('select[aria-label="Connection"]', 'demo');
  check('Connect is present', await clickButton('Connect'));
  await settle(2500);
  let text = await bodyText();
  check('the demo board identified itself', text.includes('aerialkit-demo'));

  // 3a. The rail. Every section is listed, including the ones that cannot be
  // opened, and a disabled one carries the reason. This is checked against the
  // rendered page because the failure it guards is a rendered one: an empty
  // page where a person cannot tell "your firmware is old" from "the app
  // forgot to draw something".
  const rail = await page.evaluate(() =>
    [...document.querySelectorAll('nav.rail button')].map((b) => ({
      text: b.textContent.trim(),
      disabled: b.disabled,
      title: b.getAttribute('title') ?? '',
    })),
  );
  check('the rail lists the sections', rail.length >= 4, `${rail.length} tabs`);
  check('the written ones can be opened', rail.filter((t) => !t.disabled).length >= 4,
    rail.filter((t) => !t.disabled).map((t) => t.text).join(' | '));
  const unbackable = rail.filter((t) => t.disabled);
  // This said `unbackable.length > 0` until milestone 12 landed, and it was
  // right for as long as some section had no opcode behind it. Mission was the
  // last one, so on *this* board there is now nothing to disable — and that is
  // the claim made here instead, because it is the true one. A check that
  // insists on a disabled tab would only be satisfiable by a lie.
  //
  // The disabled path itself therefore has no browser evidence, and that is
  // recorded rather than papered over: it is covered in jsdom
  // (`tests/ui.test.tsx`, "keeps an unbackable tab in the list, disabled,
  // saying which half is missing"), which is where an old firmware is cheap to
  // model. No board this check can reach is old enough to have one.
  check(
    'every section is openable, because this board answers every capability the rail gates on',
    unbackable.length === 0,
    `${rail.length} tabs, ${unbackable.length} disabled`,
  );
  check(
    'and any section that is disabled says which half is missing, rather than going blank',
    unbackable.every((t) => t.title.length > 40 && /[a-z ]+/.test(t.title)),
    unbackable.map((t) => `${t.text}: ${t.title}`).join(' || ') || 'none disabled',
  );

  // 3b. The Parameters tab, which is where the table lives now.
  check('the Parameters tab opens', await clickButton('Parameters'));
  await settle(500);
  text = await bodyText();
  check('a parameter was read from it', /[a-z_]+ *= *-?\d/.test(text) || /parameter/i.test(text));

  // 3c. What the page says it cannot establish, checked against the rendered
  // page rather than the source — because the failure this replaced was in the
  // rendered page. Until 2026-09-30 this app told every visitor, on every
  // connection, that the firmware had no post-change callback and no armed
  // guard on save. Both were false. A unit test can be updated to match a new
  // wrong sentence; this check reads the text a person actually sees.
  //
  // Since the capability word landed, the demo board reports APPLIES_ON_WRITE
  // and the first of those two sentences is now *wrong to show*: the board has
  // answered the question and the answer is yes. So this asserts its absence —
  // the direction that fails if the app ever goes back to saying it.
  check(
    'the page does not claim a write stops at the table, on a board that says it re-applies',
    !text.includes('the board confirms the value is in its table'),
  );
  // And the same direction for the armed guard. This check read
  // `text.includes('the board would take a parameter value while armed')` until
  // milestone 4, and it was right then: the protocol guarded `param save` and
  // not `param set`, so the app owed a sentence saying so. The board now refuses
  // a set while armed, reports GATES_ON_ARMED, and `limitationsFor` reads that
  // bit — so the sentence is not owed any more, and showing it would be the
  // falsehood this whole section exists to catch. Asserted absent, which is the
  // direction that fails if the app goes back to saying it.
  check(
    'the page does not claim setting is unguarded, on a board that guards it',
    !text.includes('the board would take a parameter value while armed'),
  );
  check(
    'and it does say the board refuses a write while the aircraft is armed',
    /armed/i.test(text) && /refus/i.test(text),
  );
  // The retracted sentence, asserted absent. A grep for the old claim is the
  // one check that cannot pass by accident.
  check(
    'and it no longer claims the firmware has no post-change callback',
    !/reaches the parameter table, not the running aircraft/.test(text),
  );
  // The connection limits sit at the foot of the Identity tab.
  await clickButton('Identity');
  await settle(400);
  // The citations are rendered, and they are `path:symbol` rather than a line
  // range: a line number is wrong after the next edit and nothing fails.
  const limitBlocks = await page.evaluate(() =>
    [...document.querySelectorAll('.limit')].map((el) => ({
      id: el.id || el.getAttribute('data-id') || '',
      cites: [...el.querySelectorAll('.cites li')].map((li) => li.textContent.trim()),
    })),
  );
  // This used to require `cites.length >= 5`, which was a number about how many
  // limitations the demo board happened to have — and milestone 4 retired two of
  // them, so the number went down for a good reason and the check would have
  // read that as a failure. The property worth pinning is per-limitation and
  // does not move when a limitation is retired: **every rendered limitation
  // carries at least one source, and every source is a symbol rather than a line
  // range**. A line range is wrong after the next edit and nothing fails.
  const citeShape = /^[A-Za-z0-9_./-]+\.(c|h):[A-Za-z_]\w*$/;
  const missing = limitBlocks.filter((b) => b.cites.length === 0);
  const malformed = limitBlocks.flatMap((b) => b.cites).filter((c) => !citeShape.test(c));
  check(
    'every limitation carries its source, as a symbol rather than a line',
    limitBlocks.length > 0 && missing.length === 0 && malformed.length === 0,
    `${limitBlocks.length} limitation(s); ` +
      (missing.length ? `no citations on ${missing.length} | ` : '') +
      (malformed.join(' | ') || 'all symbols'),
  );

  // 3c-bis. The parameter-driven tabs — six tabs that are the same table
  // narrowed by the board's own group byte.
  //
  // The property checked here is the one a unit test cannot reach: that the
  // narrowing on screen is the narrowing the board's bytes describe. So the
  // Parameters tab is read first, heading by heading, and each group tab's rows
  // are compared with the rows under the matching heading. A filter that
  // compared the wrong field, or drew the whole table, or drew nothing, fails
  // here — and so does a tab that shows rows whose heading is not on
  // Parameters at all, which is what a wrong byte would produce.
  //
  // The count sentence is checked against the rows drawn, not against a number
  // written here: "5 of the board's 92" that sits above four rows is the kind of
  // thing a person reads as a table and never counts.
  const readTableByHeading = () =>
    page.evaluate(() => {
      const out = {};
      let heading = '(no heading)';
      for (const tr of document.querySelectorAll('table.params tbody tr')) {
        if (tr.classList.contains('group')) {
          heading = tr.textContent.trim();
          if (!(heading in out)) out[heading] = [];
          continue;
        }
        const name = tr.querySelector('td.name div.name')?.textContent.trim();
        if (name) (out[heading] ??= []).push(name);
      }
      return out;
    });
  const readShownNames = () =>
    page.evaluate(() =>
      [...document.querySelectorAll('table.params td.name')].map((td) => td.textContent.trim()),
    );

  await clickButton('Parameters');
  await settle(400);
  const byHeading = await readTableByHeading();
  const everyRow = Object.values(byHeading).flat();
  check('Parameters draws the whole table under the board’s own headings',
    Object.keys(byHeading).length > 1 && everyRow.length > 20,
    `${everyRow.length} rows in ${Object.keys(byHeading).length} headings: ${Object.keys(byHeading).join(', ')}`);

  // The tab label is this app's and the heading is the board's, so the two are
  // paired here rather than assumed equal — `Airframe & Mixer` is the tab for
  // the heading `Airframe`.
  const GROUP_TABS = [
    ['Rates', 'Rates'],
    ['Angle', 'Angle'],
    ['Arming', 'Arming'],
    ['Airframe & Mixer', 'Airframe'],
    ['Power', 'Power'],
    ['Failsafe', 'Failsafe'],
  ];
  const problems = [];
  let compared = 0;
  let empty = 0;
  for (const [label, heading] of GROUP_TABS) {
    if (!(await clickButton(label))) {
      problems.push(`${label}: the rail has no such tab`);
      continue;
    }
    await settle(400);
    const drawn = await readShownNames();
    const text = await bodyText();
    const expected = byHeading[heading];
    if (expected === undefined) {
      // The board has no such group. The tab must say so in the board's terms
      // rather than drawing nothing and leaving the reason to be guessed.
      empty += 1;
      if (!text.includes('This board has no')) {
        problems.push(`${label}: no ${heading} group, and the tab does not say so`);
      }
      continue;
    }
    compared += 1;
    if (drawn.join('|') !== expected.join('|')) {
      problems.push(`${label}: drew ${drawn.length} rows, the ${heading} heading has ${expected.length}`);
      continue;
    }
    const said = text.match(/(\d+) of (\d+) parameters\. Editing works as in Parameters/);
    if (said === null) problems.push(`${label}: no count sentence`);
    else if (Number(said[1]) !== drawn.length) {
      problems.push(`${label}: says ${said[1]} and draws ${drawn.length}`);
    } else if (Number(said[2]) !== everyRow.length) {
      problems.push(`${label}: says the board has ${said[2]} and Parameters drew ${everyRow.length}`);
    }
  }
  check(
    'every group tab is the rows of its own heading, and the count it states is the count it drew',
    problems.length === 0 && compared > 0,
    problems.join(' | ') ||
      `${compared} tab(s) matched their heading exactly, ${empty} said the board has none`,
  );

  // 3c-ter. Backup and Firmware — the two tabs that are *not* a parameter
  // group, and the two whose interesting property is a thing they refuse to do.
  //
  // Both are checked against the live demo board rather than against a prop,
  // which is the only way to reach the parts that matter: the backup file is
  // built from `param get` values the board actually sent, and the restore goes
  // through the same `actions.edit` a typed character goes through. A unit test
  // can prove the pure functions; only a page can prove they are wired to each
  // other and to a real table.
  //
  // **Nothing here sends anything.** A restore stages, and the staging is
  // discarded again before the section ends, so the rest of the run sees the
  // board it expected to see.
  const readBoardValues = () =>
    page.evaluate(() => {
      const out = {};
      for (const tr of document.querySelectorAll('table.params tbody tr')) {
        const name = tr.querySelector('td.name div.name')?.textContent.trim();
        const value = tr.querySelector('td.board span.value')?.textContent.trim();
        if (name && value && value !== '—') out[name] = value;
      }
      return out;
    });
  const readStagedCount = () =>
    page.evaluate(() => document.querySelectorAll('table.params tbody tr.edited').length);

  // Back to the whole table first. The section above walked the six
  // parameter-driven tabs, which draw the same rows *filtered by group*, so the
  // last one it visited is still on screen: reading the board's values here
  // without coming back would read three rows and call it a board.
  await clickButton('Parameters');
  await settle(400);

  const boardValues = await readBoardValues();
  // The mask is skipped on purpose, and it is the one filter here that is not
  // cosmetic: a value of `***` is what a secret looks like on screen, and the
  // restore refuses one by design. Picking such a row would fail this check on
  // a property the app is right about.
  const names = Object.keys(boardValues).filter((name) => boardValues[name] !== '***');
  check(
    'the Parameters table reports a value for the rows the backup reads',
    names.length > 20,
    `${names.length} rows with a value${Object.keys(boardValues).length !== names.length ? `, ${Object.keys(boardValues).length - names.length} of them masked` : ''}`,
  );

  await clickButton('Backup');
  await settle(400);
  text = await bodyText();
  check('the Backup tab opens', text.includes('Save the board') || text.includes('Save the board’s table'));
  check(
    'it says the file is the firmware’s format, not this app’s',
    /the same format the firmware saves/.test(text),
    'the format paragraph',
  );
  check(
    'and never offers a JSON file',
    !/json/i.test(text),
    text.match(/[^.]*\bjson\b[^.]*/i)?.[0] ?? '',
  );

  // The round trip. A file holding one name this board does not have, and one
  // real row at the value it already has: the report must count them apart,
  // which is the whole difference between "restored" and "restored what it
  // could". The staged count is read from the table, not from the sentence.
  const scratch = mkdtempSync(join(tmpdir(), 'ak-backup-'));
  try {
    const first = names[0];
    const kept = `${first}=${boardValues[first]}`;
    const absent = 'zz_not_a_parameter=1';
    const path = join(scratch, 'board.txt');
    writeFileSync(path, `# written by the browser check\n${absent}\n${kept}\n`, 'utf8');

    const picker = await page.$('input[type=file]');
    check('the restore offers a file picker', picker !== null);
    if (picker !== null) {
      await picker.uploadFile(path);
      await settle(600);
      text = await bodyText();
      check(
        'a name this board does not have is reported rather than refused',
        text.includes('zz_not_a_parameter') && /does not have/.test(text),
        'the unknown-name sentence',
      );
      check(
        'a value that already matches is counted apart from a staged one',
        /0 values staged/.test(text) && /already matched the board/.test(text),
        text.match(/0 values staged[^.]*\./)?.[0] ?? '',
      );
      // The staged rows are read where they are drawn. A restore announces its
      // work in a sentence on the Backup tab and *performs* it on rows the
      // Parameters tab draws, so the two halves are checked in their own places
      // rather than trusting the sentence to describe the table.
      await clickButton('Parameters');
      await settle(400);
      check(
        'and nothing was staged, because nothing differed',
        (await readStagedCount()) === 0,
      );
    }

    // Now the other half: a value that *does* differ must reach the table as a
    // staged edit — the same row state a typed character produces.
    // One digit appended, which differs as a string whatever the row is — a
    // float, an integer or text — and which is never sent, only staged and
    // then discarded. `0.250` differs from `0.2500` for the same reason a
    // person's keystroke does: the comparison is the board's text.
    const changed = `${first}=${boardValues[first]}0`;
    const path2 = join(scratch, 'changed.txt');
    writeFileSync(path2, `${changed}\n`, 'utf8');
    await clickButton('Backup');
    await settle(400);
    const picker2 = await page.$('input[type=file]');
    if (picker2 !== null) {
      await picker2.uploadFile(path2);
      await settle(600);
      text = await bodyText();
      await clickButton('Parameters');
      await settle(400);
      const staged = await readStagedCount();
      check(
        'a value that differs is staged onto the board’s own row',
        staged >= 1 && /1 value staged/.test(text),
        `${staged} row(s) marked edited, and ${JSON.stringify(text.match(/\d+ values? staged[^.]*\./)?.[0] ?? 'no sentence')}`,
      );
      check(
        'and the page says it has not been sent',
        /Nothing has been sent/.test(text),
      );
    }
  } finally {
    rmSync(scratch, { recursive: true, force: true });
  }

  // Discard, so the rest of the run sees the table it expects. The control
  // lives on Parameters — a restore stages onto rows that tab draws — so the
  // walk back goes through it. Clicking it is itself worth checking: a restore
  // that stages and cannot be undone would leave a reload as the only way out.
  await clickButton('Parameters');
  await settle(400);
  if ((await readStagedCount()) > 0) {
    await clickButton('Discard all staged');
    await settle(400);
  }
  check('a staged restore can be discarded again', (await readStagedCount()) === 0);

  // Firmware. The property is an absence, which is the hard kind: there must be
  // no control here that writes flash, and the sentence that says why must be
  // the recorded one rather than a shrug.
  await clickButton('Firmware');
  await settle(400);
  text = await bodyText();
  check(
    'the Firmware tab says it does not flash the flight controller',
    text.includes('does not flash the flight controller'),
    'the refusal',
  );
  check('and names the console commands it points at instead', text.includes('dfu-util') && /\bdfu\b/.test(text));
  // Scoped to `main.tabbody` — the panel's own content — and not the whole
  // document, for a reason worth stating: the top bar's "Save to flash" writes
  // *parameters* and is on screen on every tab, and the rail's own "Firmware"
  // button is how this section got here. Matching either would fail this check
  // on a page that is entirely correct. What is being asserted is that nothing
  // *this panel* draws could put an image on a board.
  const flashControls = await page.evaluate(() =>
    [...document.querySelectorAll('main.tabbody button, main.tabbody input[type=file], main.tabbody a[download]')]
      .map((el) => (el.textContent ?? '').trim())
      .filter((label) => /flash|firmware|dfu|upload|update/i.test(label)),
  );
  check(
    'there is no control on it that could write an image',
    flashControls.length === 0,
    flashControls.join(' | '),
  );
  check(
    'it says the wire carries no revision rather than leaving the gap unexplained',
    /not sent over this link/.test(text) && /\bversion\b/.test(text),
  );
  check(
    'and lists the capabilities this board’s word claims',
    /PARAM_INFO/.test(text) && /OUTPUT_TEST/.test(text),
    'the capability chips',
  );

  // Back to the table. Every section below resumes on Parameters, and this one
  // is the only section in the run that leaves the rail somewhere else — a tab
  // walked to and not walked back from is how the next section's checks end up
  // asserting things about a page that is not on screen.
  await clickButton('Parameters');
  await settle(400);

  // 3d. The reset, which milestone 4 added. Two things are being checked and
  // they are different: that the control is *offered* on a board that answers
  // `param default`, and that it *works* — the table goes back to the build
  // defaults, over the wire, through the app's own client and parser.
  //
  // The second half is what makes this worth a browser rather than a unit test.
  // Everything here runs in a real page against a real peer, so a control that
  // rendered correctly and sent nothing — a handler wired to the wrong action,
  // a request the client built wrong — fails here and passes a DOM assertion.
  //
  // The demo board is the peer throughout this branch, so the write lands in
  // the page and never on hardware. Nothing here is a bench test.
  const resetButton = await page.evaluate(() => {
    const b = [...document.querySelectorAll('button')].find((x) => x.textContent.trim() === 'Reset');
    return b === null || b === undefined ? null : { disabled: b.disabled, title: b.getAttribute('title') ?? '' };
  });
  check('a Reset control is offered on a parameter row', resetButton !== null);
  // Enabled, and its tooltip is the explanation of what the button *does* rather
  // than a refusal. The two are different sentences and the first version of
  // this check conflated them by demanding an empty title: a disabled control
  // carries the reason it is disabled, and an enabled one carries what it will
  // do. What must not happen is a refusal's wording on a button that is live.
  check(
    'and it is enabled, because this board says it answers `param default`',
    resetButton !== null &&
      resetButton.disabled === false &&
      !/^this board|^needs |does not answer|cannot/i.test(resetButton.title),
    resetButton === null ? 'no Reset button' : `disabled=${resetButton.disabled} title=${resetButton.title}`,
  );
  const resetAll = await page.evaluate(() => {
    const b = [...document.querySelectorAll('button')].find((x) => /^Reset all to build defaults$/.test(x.textContent.trim()));
    return b === null || b === undefined ? null : { disabled: b.disabled };
  });
  check('the whole table can be put back in one press', resetAll !== null && resetAll.disabled === false);

  // Do it, and do it against a board that has something to put back. On a
  // freshly connected demo board every value already equals its default, so
  // clicking Reset would be a reset of nothing and the check would pass whether
  // or not the button was wired to anything. So the workflow is the real one: a
  // value is staged, sent, and read back; then the whole table is reset; then
  // the first value is read back again and must be its default.
  //
  // Every step is asserted on the *rendered* value column, which only ever holds
  // what came off the wire — so a reset that answered 0 but moved nothing fails
  // here, and so does one that moved the board and never re-read it.
  //
  // This writes to the demo board and to nothing else: the branch is entered
  // only after the page has said `aerialkit-demo` (the rail check above), and
  // the guard below re-reads it before typing anything.
  // The board's value is the `.value` span inside the "ON THE BOARD" cell, not
  // the cell's whole text: the cell also carries the `changed` badge, and
  // comparing "1.000changed" with "1.000" would be this file failing to read the
  // page rather than the page being wrong.
  const readRow = (name) =>
    page.evaluate((n) => {
      const input = document.querySelector(`input[aria-label="${n}, new value"]`);
      if (input === null) return null;
      const cell = input.closest('tr').querySelectorAll('td')[3];
      return {
        board: (cell.querySelector('.value') ?? cell).innerText.trim(),
        changed: cell.querySelector('.changed') !== null,
        staged: input.value,
      };
    }, name);

  /*
   * How big the table is, as the DOM holds it. This exists because a write and a
   * reset once left the page one chapter larger every time they were used: the
   * panel keyed each chapter by its `group` byte alone, the board's own table
   * revisits three of its groups, and two React siblings sharing a key made
   * React keep the previous render's rows alongside the new ones. Measured here
   * with the old key: 43 tbody rows, then 61, then 79, then 97 — 18 rows more
   * on every re-read. Production React strips the duplicate-key warning, so the
   * page said nothing and a reset that had worked read as a button that did
   * nothing, because the row on screen was a stale copy of the one before it.
   *
   * Nothing else in this file would have caught that: every other check reads a
   * named row, and a named row kept answering correctly from whichever copy
   * `querySelector` reached first.
   */
  const countRows = () =>
    page.evaluate(() => ({
      rows: document.querySelectorAll('tbody tr:not(.group)').length,
      chapters: document.querySelectorAll('tbody tr.group').length,
      inputs: document.querySelectorAll('tbody input').length,
    }));

  // Clicking a disabled button is a no-op that reports success, so every click
  // in this workflow waits for the control to actually be usable first. The
  // wait is also a check in its own right: a write leaves the panel busy until
  // the board has answered and the table has been re-read, and a panel that
  // never comes back is the failure this catches.
  const waitUsable = async (label) => {
    for (let i = 0; i < 40; i++) {
      const usable = await page.evaluate((l) => {
        const b = [...document.querySelectorAll('button')].find((x) => x.textContent.trim().toLowerCase() === l.toLowerCase());
        return b !== undefined && !b.disabled;
      }, label);
      if (usable) return true;
      await settle(250);
    }
    return false;
  };

  const demoStill = /aerialkit-demo/.test(await bodyText());
  const target = await page.evaluate(() => {
    const input = document.querySelector('input[aria-label$=", new value"]');
    return input === null ? null : input.getAttribute('aria-label').replace(/, new value$/, '');
  });

  if (demoStill && target !== null) {
    const before = await readRow(target);
    const tableBefore = await countRows();
    check(
      'the table drew one row per parameter, and the table is not empty',
      tableBefore.rows > 0 && tableBefore.rows === tableBefore.inputs,
      JSON.stringify(tableBefore),
    );
    await page.evaluate((n) => {
      const input = document.querySelector(`input[aria-label="${n}, new value"]`);
      const setter = Object.getOwnPropertyDescriptor(window.HTMLInputElement.prototype, 'value').set;
      setter.call(input, '1');
      input.dispatchEvent(new Event('input', { bubbles: true }));
    }, target);
    await settle(200);
    const staged = await readRow(target);
    check('a value can be staged for a named parameter', staged !== null && staged.staged === '1', target);

    await waitUsable('Send');
    check('the row can be sent', await clickButton('Send'));
    const settledAfterSend = await waitUsable('Reset all to build defaults');
    check('the panel is usable again once the board has answered', settledAfterSend);
    const sent = await readRow(target);
    // `Number(...)`, not `=== '1'`. The board renders the parameter at the
    // decimal count its metadata declared, so the cell on screen reads `1.000`.
    // Comparing against the bare `'1'` failed on a write the board had taken
    // correctly, which is its own lesson: an assertion about a number should
    // compare numbers, and a string that happens to hold one is how a passing
    // board looks like a failing one.
    check(
      'and the board took it, read back through the app',
      sent !== null && sent.staged === '' && Number(sent.board) === 1 && sent.changed === true,
      JSON.stringify(sent),
    );

    await clickButton('Reset all to build defaults');
    const settledAfterReset = await waitUsable('Reset all to build defaults');
    check('the reset was answered rather than left outstanding', settledAfterReset);
    const after = await readRow(target);
    check(
      'and the reset put the whole table back to the build defaults',
      after !== null &&
        after.board === before.board &&
        after.staged === '' &&
        after.changed === false,
      `${target}: was ${JSON.stringify(before)}, now ${JSON.stringify(after)}`,
    );

    // A write and a reset have been through the table by now. It is the same
    // size it was.
    const tableAfter = await countRows();
    check(
      'and the write and the reset left the table exactly as big as they found it',
      JSON.stringify(tableAfter) === JSON.stringify(tableBefore),
      `was ${JSON.stringify(tableBefore)}, now ${JSON.stringify(tableAfter)}`,
    );
  }

  // 3e. The Receiver tab, which milestone 5 added. Three claims, and only one
  // of them is that the panel drew something:
  //
  //  - it reads the receiver over the wire, in a real page, against a real peer;
  //  - **it polls only while the tab is open** — checked by counting the
  //    readings the panel itself reports, leaving the tab for a while, and
  //    coming back. This is the one claim a unit test cannot make honestly,
  //    because in a unit test the tab is a function call and "the tab is not on
  //    screen" is not a thing that happens;
  //  - the numbers it shows came off the wire rather than out of the app.
  //
  // The demo board is the peer here, so nothing is asked of hardware.
  const receiverOpen = await clickButton('Receiver');
  check('the Receiver tab opens rather than sitting disabled', receiverOpen === true);
  await settle(1200);

  // The panel's own note: "N readings, the last Xs ago". Read as text, because
  // the claim is about what a person can see.
  const readNote = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^receiver$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      return {
        note: panel.querySelector('.note')?.textContent.trim() ?? '',
        // Scoped to each block rather than counted across the panel: the sticks
        // are drawn as `.rc-channel` too, so a bare count returns 12 on the demo
        // board and reads as eight channels that are somehow twelve. A number
        // under a label has to mean what the label says.
        channels: panel.querySelectorAll('.rc-channels > .rc-channel').length,
        sticks: panel.querySelectorAll('.rc-sticks > .rc-channel').length,
        rows: panel.querySelectorAll('table.data-table tbody tr').length,
        labels: [...panel.querySelectorAll('.rc-channels > .rc-channel')].map((el) => el.innerText.trim()),
        text: panel.innerText,
      };
    });

  const first = await readNote();
  check(
    'the receiver panel drew a bar per channel from the wire',
    first !== null && first.channels > 0,
    first === null ? 'no panel' : `${first.channels} channel bar(s)`,
  );
  // The sticks are the firmware's decode, drawn separately from the raw counts,
  // and the panel says so rather than naming a channel as a stick.
  check('and a separate block for the four decoded sticks', first !== null && first.sticks === 4,
    first === null ? 'no panel' : `${first.sticks} stick(s)`);
  // The counters table, which is the part that could only come from the board:
  // seven values this app has nowhere else to get.
  check('and the board\'s own frame counters', first !== null && first.rows >= 7,
    first === null ? 'no panel' : `${first.rows} counter row(s)`);
  check(
    'the panel numbers the raw channels and leaves naming sticks to the board',
    first !== null &&
      first.labels.every((label) => /^channel \d+/i.test(label)) &&
      /raw counts/i.test(first.text) &&
      /as the board decoded them/i.test(first.text),
    'the caveat that keeps the bars from claiming to be sticks',
  );
  // Frames move as the board's receiver runs, and the board counts them against
  // the clock rather than against how often it is asked — so a panel that
  // incremented its own counter per poll would show a number here too. What
  // makes this a wire reading is that it comes back through `rc channels`.
  const readingsOf = (text) => {
    const m = /(\d+)\s+readings?/i.exec(text ?? '');
    return m === null ? null : Number(m[1]);
  };
  const opened = readingsOf(first?.note);
  check('the panel reports how many times it has asked', opened !== null, first?.note ?? 'no note');

  // Now leave the tab. Nothing about the receiver should be asked for while it
  // is not on screen: at ten polls a second, a minute on another tab would be
  // six hundred exchanges on a link that is also carrying the parameter table.
  await clickButton('Parameters');
  await settle(1500);
  await clickButton('Receiver');
  await settle(250);
  const second = await readNote();
  const back = readingsOf(second?.note);
  // Coming back asks once at once and then every 50 ms, so the quarter second of
  // settling adds about six. A poll that never stopped would add about thirty-five.
  check(
    'and it stopped asking while the tab was closed',
    opened !== null && back !== null && back - opened <= 8,
    `${opened} reading(s) before, ${back} after 1.5 s on another tab`,
  );
  check(
    'and it resumed when the tab came back',
    opened !== null && back !== null && back > opened,
    `before ${opened}, after ${back}`,
  );

  // The bars are drawn against the whole of an 11-bit count field, and this app
  // must not have rescaled them by the calibration — that lives on the board.
  const widths = await page.evaluate(() => {
    const panel = [...document.querySelectorAll('.panel')].find((p) =>
      /^receiver$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
    );
    return [...(panel?.querySelectorAll('.rc-track .fill') ?? [])].map((el) => el.style.width);
  });
  check(
    'the bars are widths the page computed, not a fixed picture',
    widths.length > 0 && widths.every((w) => /%$/.test(w)),
    widths.slice(0, 3).join(' '),
  );

  // 3f. The Sensors tab, which milestone 6 added. The same two claims the
  // Receiver block makes — it reads the board over the wire, and it asks for
  // nothing while nobody is looking — plus one the receiver has no equivalent
  // of: **the panel can say a sensor is missing in the board's own terms**,
  // which is the whole reason `sensor info` leaves the body off an absent
  // sensor rather than sending zeros.
  const sensorsOpen = await clickButton('Sensors');
  check('the Sensors tab opens rather than sitting disabled', sensorsOpen === true);
  // One round is five exchanges and the panel asks immediately, so this is
  // about the first round finishing rather than about the poll interval.
  await settle(1500);

  const readSensors = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^sensors$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      return {
        note: panel.querySelector('.note')?.textContent.trim() ?? '',
        sections: [...panel.querySelectorAll('section.sensor')].map((s) => ({
          head: s.querySelector('.sub-head')?.textContent.trim() ?? '',
          text: s.innerText,
        })),
        text: panel.innerText,
      };
    });

  const sensors = await readSensors();
  check(
    'the sensors panel drew a section per topic',
    sensors !== null && sensors.sections.length === 5,
    sensors === null ? 'no panel' : `${sensors.sections.length} section(s)`,
  );
  check(
    'and headed each one with the driver name the board reported',
    sensors !== null &&
      ['icm42688p', 'bmp388', 'tof10120'].every((d) => sensors.text.includes(d)),
    'the demo board names its own drivers, so this could only have come off the wire',
  );
  // **The unit-tested property, checked against the rendered page.** The
  // firmware distinguishes "this topic has no sensor" from "this sensor reads
  // zero" by omitting the body; a panel that drew both the same way would tell
  // a person their barometer is broken when there is no barometer. The
  // position line is the sharpest case: with no fix, 0, 0 is the Gulf of
  // Guinea, and a map drawn from it would be a fabrication.
  check(
    'the fix type is named in the receiver\'s numbering, not MAVLink\'s',
    sensors !== null && /3D fix/.test(sensors.text),
    'u-blox numbering, per ak_gps.h',
  );
  check(
    'and the panel does not read a position without a fix',
    sensors !== null && !/0\.000000/.test(sensors.text),
    'a zeroed position would be a real place',
  );
  const roundsOf = (text) => {
    const m = /(\d+)\s+rounds?/i.exec(text ?? '');
    return m === null ? null : Number(m[1]);
  };
  const roundsOpen = roundsOf(sensors?.note);
  check('the panel reports how many rounds it has read', roundsOpen !== null, sensors?.note ?? 'no note');

  // Leave the tab for long enough that a still-running poll is unmistakable: a
  // round a second over three and a half seconds is three or four more, where
  // the honest number is at most the one round that was already in flight.
  await clickButton('Parameters');
  await settle(3500);
  await clickButton('Sensors');
  await settle(400);
  const roundsBack = roundsOf((await readSensors())?.note);
  check(
    'and it stopped asking while the tab was closed',
    roundsOpen !== null && roundsBack !== null && roundsBack - roundsOpen <= 2,
    `${roundsOpen} round(s) before, ${roundsBack} after 3.5 s on another tab`,
  );
  check(
    'and it resumed when the tab came back',
    roundsOpen !== null && roundsBack !== null && roundsBack > roundsOpen,
    `before ${roundsOpen}, after ${roundsBack}`,
  );

  // 3g. The Blackbox tab, which milestone 7a added. This is the first view in
  // the app of something that is **not happening now**, and three of the claims
  // worth making in a browser follow from that one difference:
  //
  //  - the count on screen is the board's answer, and changes with the ring;
  //  - a read is bounded by that count and not by the number typed into the
  //    field, which is the only thing standing between a person and asking a
  //    ring for records it does not have;
  //  - the transcript survives leaving the tab, because a record is *what
  //    happened* rather than *what is happening* — the opposite of the rc bars,
  //    which are cleared by the same session.
  const blackboxOpen = await clickButton('Blackbox');
  check('the Blackbox tab opens rather than sitting disabled', blackboxOpen === true);
  await settle(600);

  // The panel's own `dl.kv`, read as a person reads it, rather than the state
  // behind it: "the board said 384" is the claim, and it is a claim about text.
  const readBlackbox = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^blackbox$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      const value = (label) => {
        const dt = [...panel.querySelectorAll('dl.kv dt')].find((d) => d.textContent.trim() === label);
        return dt?.nextElementSibling?.textContent.trim() ?? null;
      };
      return { selected: value('selected'), records: value('records'), text: panel.innerText };
    });
  // The read's own panel, which is where the summary of what came back lives —
  // a separate `Panel`, so reading the Blackbox one would find nothing and
  // report that as a missing summary.
  const readSummary = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^read$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      return panel?.innerText ?? null;
    });
  const chartDrawn = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^attitude$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      const lines = [...panel.querySelectorAll('svg polyline')];
      return {
        traces: lines.length,
        points: lines.reduce((n, el) => n + (el.getAttribute('points') ?? '').split(/\s+/).length, 0),
      };
    });

  const untouched = await readBlackbox();
  check(
    'the blackbox panel is drawn before anything is asked of it',
    untouched !== null,
    untouched === null ? 'no panel' : 'the panel is there',
  );
  // Not `0`. A board that has not been asked has not said "none", and a panel
  // that printed a zero here would be reporting a hardware fact it was never
  // given.
  check(
    'and it claims no log until the board has confirmed one',
    untouched !== null && /none/.test(untouched.selected ?? '') && untouched.records === '—',
    `${untouched?.selected} / ${untouched?.records}`,
  );

  check('a ring can be picked', await clickButton('fast'));
  await settle(800);
  const fast = await readBlackbox();
  check('the board confirmed the ring it was asked for', /fast/.test(fast?.selected ?? ''), fast?.selected ?? '');
  // 384, not a plausible round number: `AK_LOG_CAPACITY`, the ring the two RAM
  // logs share, and the size this board's own description prints beneath the
  // picker as "about 1.5 s" at 250 Hz.
  check('and gave its own record count', fast?.records === '384', `the board said ${fast?.records}`);

  // The flash ring rather than the long one. The two RAM rings are the same
  // size — one ring definition read at two decimations — so picking `long`
  // would confirm nothing here; the flash ring's 5 040 is the arithmetic of
  // four sectors at 104-byte slots and could not have come from anywhere but
  // the board.
  //
  // **5 040 since 2026-10-24**, when the slot grew from 96 bytes to 104 for the
  // supervisor's and the shadow's columns (roadmap 6.3, `AK_FLASHLOG_VERSION`
  // 5): 4 × 1260 = 5 040 where it was 4 × 1365 = 5 460. Before that, 5 460 and
  // not 6 552: the slot grew from 80 bytes to 96 when the record
  // gained the controller's columns (roadmap 4.1, `AK_FLASHLOG_VERSION` 4), and
  // 4 × 1365 = 5 460 where it was 4 × 1638 = 6 552. This number was left behind
  // by that change and had been failing every run since 2026-10-05 — the same
  // figure the firmware derives in the flash-capacity check (not in this repository), the demo board
  // answers in `DEFAULT_LOG_COUNTS`, and the blackbox suite asserts. Three
  // other places moved and this one did not, which is the whole argument for a
  // check that reads the board rather than a remembered number.
  check('another ring can be picked', await clickButton('flash'));
  await settle(800);
  const flashRing = await readBlackbox();
  check(
    'and its count is a different number, so the count came from the board',
    flashRing?.records === '5040',
    `fast said 384, flash said ${flashRing?.records}`,
  );

  check('back to the fast ring', await clickButton('fast'));
  await settle(600);
  const field = await page.$('#log-how-many');
  check('a number of records can be typed', field !== null);
  await field.click();
  await page.keyboard.type('9999');
  const ask = await page.evaluate(() => {
    const b = [...document.querySelectorAll('button')].find((x) => /^read /i.test(x.textContent.trim()));
    if (b === undefined) return null;
    b.click();
    return b.textContent.trim();
  });
  check('a Read button is offered', ask !== null, ask ?? 'no Read button');
  await settle(5000);
  const read = await readSummary();
  // The board holds 384. The caller asked for 9999.
  check(
    'the read stopped at the board’s count, not the number typed',
    /384 of 384/.test(read ?? ''),
    read?.split('\n').find((l) => /asked for/.test(l)) ?? 'no read summary',
  );
  check(
    'and it says the board answered every one of them',
    /answered every one/.test(read ?? ''),
    read?.split('\n').find((l) => /Last read/.test(l)) ?? 'no read summary',
  );

  const drawn = await chartDrawn();
  check('the chart drew one trace per axis', drawn?.traces === 3, `${drawn?.traces} trace(s)`);
  check(
    'and the traces are the records read, not a fixed picture',
    (drawn?.points ?? 0) > 384,
    `${drawn?.points} point(s) across three traces`,
  );

  // Leave the tab and come back. The rc bars are cleared by the same link and
  // the same session; these must not be, because a record is what happened.
  await clickButton('Parameters');
  await settle(1500);
  await clickButton('Blackbox');
  await settle(400);
  const kept = await readBlackbox();
  const stillDrawn = await chartDrawn();
  check('the transcript is still there after leaving the tab and coming back',
    kept?.records === '384' && stillDrawn?.traces === 3,
    `${kept?.records} record(s), ${stillDrawn?.traces} trace(s)`);

  // 3h. The stream, which milestone 7b added, and which is the one control on
  // this page the board has to *claim*. Three claims are worth making in a
  // browser, and they are the three a person reading a transcript needs:
  //
  //  - the button is offered because the board's capability word says so, and
  //    its absence is a sentence rather than a missing control;
  //  - the frames arrive without being asked for one at a time, so the summary
  //    says the range was *pushed* rather than answered;
  //  - the panel says which of the two kinds of evidence produced what is on
  //    screen, because a gap in a read and a gap in a stream are different
  //    facts and the whole point of the mode is to keep them apart.
  const streamButton = () =>
    page.evaluate(() => {
      const b = [...document.querySelectorAll('button')].find((x) =>
        /^stream\b/i.test(x.textContent.trim()),
      );
      if (b === undefined) return null;
      return { text: b.textContent.trim(), disabled: b.disabled, title: b.getAttribute('title') ?? '' };
    });
  const readPanel = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^read$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      return panel?.innerText ?? null;
    });

  const offered = await streamButton();
  check('a Stream button is offered beside the read', offered !== null, offered?.text ?? 'no Stream button');
  check(
    'and it is enabled, because this board claims the opcode',
    offered?.disabled === false && offered.title === '',
    `${offered?.disabled ? 'disabled' : 'enabled'}, title ${offered?.title === '' ? 'empty' : offered?.title}`,
  );
  const readText = await readPanel();
  check(
    'and the panel says which of the two it is looking at, rather than one being a secret',
    /asks record by record/.test(readText ?? '') && /Stream/.test(readText ?? ''),
    readText?.split('\n').find((l) => /Read/.test(l)) ?? 'no explanation',
  );

  // Twenty, not the ring's 384: the point is that the frames arrive at the
  // board's rate rather than one round trip at a time, and twenty is enough to
  // say so without holding the check open for the whole ring.
  // Re-queried rather than reusing `field` from the read above: the view was
  // unmounted and remounted by the leave-and-return check, so the old handle is
  // a node the document no longer has — and its number field came back empty.
  const streamField = await page.$('#log-how-many');
  check('the number field came back with the tab', streamField !== null);
  await streamField.click({ clickCount: 3 });
  await page.keyboard.type('20');
  const pushed = await page.evaluate(() => {
    const b = [...document.querySelectorAll('button')].find((x) =>
      /^stream\b/i.test(x.textContent.trim()),
    );
    if (b === undefined) return null;
    b.click();
    return b.textContent.trim();
  });
  check('a range can be asked for as a stream', pushed !== null, pushed ?? 'no Stream button');
  await settle(3000);
  const streamed = await readSummary();
  check(
    'the board pushed the range rather than answering it a record at a time',
    /20 of 20 pushed by the board/.test(streamed ?? ''),
    streamed?.split('\n').find((l) => /pushed by the board/.test(l)) ?? 'no stream summary',
  );
  check(
    'and the summary calls it a stream, so the two kinds of evidence stay apart',
    /Last stream/.test(streamed ?? '') && /pushed every one/.test(streamed ?? ''),
    streamed?.split('\n').find((l) => /Last stream/.test(l)) ?? 'no last-stream line',
  );

  // 3i. Motors & Servos, which milestone 8 added, and the only tab in this app
  // whose controls can make an aircraft move. Four claims, and the last two are
  // why this runs in a browser rather than only in jsdom:
  //
  //  - the panel is drawn, and claims nothing, before the board has been asked;
  //  - asking returns *the board's* list — four motors then two servos, which is
  //    the order that makes an index mean something;
  //  - the hold button is live because the board's last status says disarmed,
  //    and the gate is a reading rather than a property of the page;
  //  - **a real pointer press sends the hold and a real release stops it.** The
  //    `pointerdown`/`pointerup` pair and the window-level release are exactly
  //    the part a jsdom test can only approximate: `fireEvent.pointerDown` is a
  //    synthetic event this app's own listener never has to share with a real
  //    one;
  //  - **a press held past one window is still driving**, which is the only
  //    check here that needs a real clock. The board ends a hold it has not
  //    heard about again inside its 500 ms window, so a control that sent one
  //    frame would be off after half a second with the hand still down. The
  //    reading is *not* the last reply — that says "holding" whatever the clock
  //    does — it is the button, held under a real pointer and sampled eight
  //    times across two seconds: the app clears the hold at the deadline the
  //    board stated, so a lapsed one reverts to "Hold to run". Sampling rather
  //    than reading once is what makes this fail on a renewal that is merely
  //    *slow*: a 1.67 s renewal against a 500 ms window still sends frames, and
  //    a single reading taken at the wrong moment would call it healthy.
  const readOutputs = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^motors and servos$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      const rows = [...panel.querySelectorAll('tbody tr')].map((tr) =>
        [...tr.querySelectorAll('td')].map((td) => td.textContent.trim()),
      );
      const button = [...panel.querySelectorAll('button')].find((b) =>
        /hold to run|release to stop/i.test(b.textContent.trim()),
      );
      return {
        note: panel.querySelector('.note')?.textContent.trim() ?? null,
        rows,
        text: panel.innerText,
        test:
          button === undefined
            ? null
            : { text: button.textContent.trim(), disabled: button.disabled },
      };
    });
  const holdButton = async () => {
    for (const handle of await page.$$('.panel button')) {
      const label = await handle.evaluate((el) => el.textContent.trim());
      if (/^hold to run$/i.test(label)) return handle;
    }
    return null;
  };

  check('the Motors & Servos tab opens rather than sitting disabled', await clickButton('Motors & Servos'));
  await settle(400);

  const unasked = await readOutputs();
  check(
    'the outputs panel is drawn before anything is asked of it',
    unasked !== null,
    unasked === null ? 'no panel' : 'the panel is there',
  );
  check(
    'and it claims no outputs until the board has answered, and offers nothing to press',
    unasked !== null &&
      /has not been asked/.test(unasked.note ?? '') &&
      unasked.rows.length === 0 &&
      unasked.test === null,
    `${unasked?.note} / ${unasked?.rows.length} row(s)`,
  );
  // Not "no outputs": a board that has not been asked has not said it has none,
  // and the count is a hardware fact this page was never given.
  check(
    'and it does not call that zero outputs',
    !/\b0 outputs?\b/.test(unasked?.note ?? ''),
    unasked?.note ?? '',
  );

  check('the board can be asked for its outputs', await clickButton('Read the outputs'));
  await settle(900);
  const asked = await readOutputs();
  check(
    'and answers with its own count',
    asked?.note === '6 outputs',
    asked?.note ?? 'no note',
  );
  // The split and the order, both asserted: a panel that drew servos first
  // would name a different pad for every number it sent back.
  check(
    'four motors and then two servos, in that order',
    asked?.rows.length === 6 &&
      asked.rows.slice(0, 4).every((r) => /^motor \d+$/.test(r[0] ?? '')) &&
      asked.rows.slice(4).every((r) => /^servo \d+$/.test(r[0] ?? '')),
    (asked?.rows ?? []).map((r) => r[0]).join(', '),
  );
  // A motor has no linkage. A cell reading `0 µs` would be a reading — a servo
  // trimmed to centre — and this board drives no servo with one.
  check(
    'a motor is drawn with no linkage rather than with zeros',
    (asked?.rows ?? []).slice(0, 4).every((r) => r[1] === '—' && r[2] === '—' && r[3] === '—'),
    (asked?.rows ?? [])[0]?.join(' | ') ?? 'no row',
  );
  check(
    'and a servo with the board’s own travel',
    (asked?.rows ?? [])[4]?.[3] === '500 µs',
    (asked?.rows ?? [])[4]?.join(' | ') ?? 'no row',
  );
  check(
    'the board caps the level, and says so before anything is pressed',
    /caps this at 15%/.test(asked?.text ?? ''),
    asked?.text.split('\n').find((l) => /caps this at/.test(l)) ?? 'no cap sentence',
  );

  // The gate, as a reading: the demo board boots disarmed, so the control is
  // live. A page that disabled this on principle would be refusing to do
  // something the board has said it will allow.
  check(
    'the hold button is offered and enabled, because the board says disarmed',
    asked?.test !== null && asked.test.disabled === false,
    `${asked?.test?.text} / ${asked?.test?.disabled ? 'disabled' : 'enabled'}`,
  );

  // The press, with a real pointer. `mouse.down` produces the `pointerdown`
  // Chrome would produce for a mouse, which is the only way to exercise the
  // path that ends in a hold being *sent* rather than merely rendered.
  const handle = await holdButton();
  // Scrolled into view before the box is measured, because `page.mouse` works
  // in viewport coordinates and `boundingBox` reports them honestly: a button
  // below the fold has a y past `window.innerHeight`, and a press at those
  // coordinates lands on nothing at all. That is not a hypothetical — it is
  // what happened when the Motor speed panel was inserted above this one
  // (roadmap 3.5), and the three checks below went from passing to failing
  // without the button, the panel or the hold having changed at all. The
  // measurement was the fragile part, so the measurement is what is fixed.
  if (handle !== null) await handle.evaluate((el) => el.scrollIntoView({ block: 'center' }));
  const box = handle === null ? null : await handle.boundingBox();
  check('the hold button has somewhere to press', box !== null);
  if (box !== null) {
    await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
    await page.mouse.down();
    await settle(600);
    const held = await readOutputs();
    check(
      'pressing it sends a hold, and the panel says which pad and how hard',
      /driving motor 1 at 5%/.test(held?.text ?? '') && held?.test?.text === 'Running — release to stop',
      held?.text.split('\n').find((l) => /driving/.test(l)) ?? 'no driving sentence',
    );

    // Past the board's window, with the button still down. This is the reading
    // that fails if the renewal is removed, and it fails on the *app's own*
    // deadline rather than on the board's: the session holds `untilMs` — the
    // moment the board said it would stop — and clears the hold when it passes.
    // Nothing in the demo board enforces that, so with the renewal gone the
    // hold lapses in the session and the button reverts to "Hold to run" while
    // a real finger is still on it. A panel drawn from the last reply alone
    // would happily keep claiming "running", which is what makes this worth
    // reading rather than asserting on the sentence.
    const seen = [];
    for (let i = 0; i < 8; i += 1) {
      await settle(250);
      seen.push((await readOutputs())?.test?.text ?? 'no button');
    }
    check(
      'a press held past the board’s own window is still driving, because it was renewed',
      seen.every((text) => text === 'Running — release to stop'),
      `after 2 s of holding against a 500 ms window: ${seen.join(' | ')}`,
    );

    await page.mouse.up();
    await settle(600);
    const released = await readOutputs();
    check(
      'and releasing it stops, rather than leaving the pad spinning',
      /\bstopped\b/.test(released?.text ?? ''),
      released?.text.split('\n').find((l) => /stopped/.test(l)) ?? 'no stop sentence',
    );
    check(
      'and the button is back to what it says when nothing is running',
      released?.test?.text === 'Hold to run',
      released?.test?.text ?? 'no button',
    );
  }

  // 3i-bis. Motor speed, which roadmap 3.5 added, and the readings a browser
  // makes and jsdom cannot: this panel is drawn from a *live board's* answers,
  // on a 200 ms poll, under a page that is also drawing the outputs above it.
  //
  // The claim that matters is the one the panel exists for. The demo board is
  // the only board in the tree that answers `motor telemetry`, and it reports
  // both an eRPM and the RPM it derived from its own pole count — so a browser
  // can check that the second number on screen is *the board's division* and
  // not one this page did. That is the whole distinction between the two
  // columns, and an app that quietly divided would look identical in a
  // screenshot.
  const readMotors = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^motor speed$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      return {
        note: panel.querySelector('.note')?.textContent.trim() ?? null,
        text: panel.innerText,
        rows: [...panel.querySelectorAll('tbody tr')].map((tr) =>
          [...tr.querySelectorAll('td')].map((td) => td.textContent.trim()),
        ),
      };
    });

  const motors = await readMotors();
  check(
    'the motor speed panel is drawn beneath the outputs',
    motors !== null,
    motors === null ? 'no panel' : 'the panel is there',
  );
  // The demo board's four ESCs, one row each. A panel that drew a fixed four
  // would pass this too — which is why the numbers below are read as well.
  check(
    'and it draws one row per motor the board reported',
    motors?.rows.length === 4,
    `${motors?.rows.length} row(s)`,
  );
  // `1,234` and `1,234 rpm`, so the thousands separators come off before the
  // arithmetic. Read from one evaluate, so both columns are from the same
  // reply: these numbers move every 200 ms.
  const numbers = (motors?.rows ?? []).map((row) => ({
    erpm: Number((row[1] ?? '').replace(/[^0-9]/g, '')),
    rpm: Number((row[2] ?? '').replace(/[^0-9]/g, '')),
  }));
  check(
    'and the RPM column is the board’s own division, not this page’s',
    numbers.length === 4 && numbers.every((n) => n.erpm > 0 && n.rpm === Math.round((n.erpm * 2) / 14)),
    numbers.map((n) => `${n.erpm}→${n.rpm}`).join(' '),
  );
  check(
    'and it says these are measured speeds rather than the levels written above',
    /Measured by the ESCs/.test(motors?.text ?? ''),
    (motors?.text ?? '').split('\n').find((l) => /Measured by/.test(l)) ?? 'no sentence',
  );
  check(
    'and it names the pole count the board reported, rather than assuming one',
    /RPM uses 14 poles/.test(motors?.text ?? ''),
    (motors?.text ?? '').split('\n').find((l) => /poles/.test(l)) ?? 'no pole sentence',
  );

  // 3j. Preflight, which milestone 10 added, and the last tab in this branch
  // that is a *read*. Five claims, and the first and the last are the ones a
  // browser makes and jsdom cannot:
  //
  //  - the panel is drawn and claims nothing before a person has asked. A
  //    checklist that read itself on tab open would be the app deciding when to
  //    interrogate the aircraft, which is exactly what this page does not do;
  //  - a read returns the board's own list — twenty-four lines, `console`
  //    first and `arm` last, in `preflight_build`'s order, which is a claim
  //    about the wire rather than about the demo board's array;
  //  - **the three verdicts are counted and never added up.** A page that
  //    printed "24 checks passed" would be writing a sentence about a board
  //    that reported passes and readings, and the check is that no such total
  //    is on screen;
  //  - the sentences are the board's, character for character, rather than
  //    something this app composed out of the fields beside them;
  //  - and it does not poll. The note stays "not read" through a wait and a
  //    round trip to another tab, because the twenty-four frames go out when a
  //    person clicks and at no other time.
  const readPreflight = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^preflight$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      const items = [...panel.querySelectorAll('.preflight-lines li')];
      const counts = [...panel.querySelectorAll('.preflight-count')].map((c) => c.textContent.trim());
      return {
        note: panel.querySelector('.note')?.textContent.trim() ?? null,
        counts,
        lines: items.map((li) => ({
          name: li.getAttribute('title') ?? '',
          verdict: li.className,
          sentence: li.querySelector('.sentence')?.textContent ?? '',
        })),
        text: panel.innerText,
      };
    });
  const preflightButton = () =>
    page.evaluate(() => {
      const b = [...document.querySelectorAll('button')].find((x) =>
        /^read it again$/i.test(x.textContent.trim()),
      );
      return b === undefined ? null : { text: b.textContent.trim(), disabled: b.disabled };
    });

  const preflightOpen = await clickButton('Preflight');
  check('the Preflight tab opens rather than sitting disabled', preflightOpen === true);
  await settle(600);

  const unaskedPreflight = await readPreflight();
  check('the preflight panel is drawn before anything is asked of it', unaskedPreflight !== null);
  check(
    'and it says it has not been read rather than showing an empty checklist',
    unaskedPreflight?.note === 'not read' && /Nothing read yet/.test(unaskedPreflight?.text ?? ''),
    `${unaskedPreflight?.note}: ${unaskedPreflight?.lines.length ?? '?'} line(s) drawn`,
  );
  check(
    'and it claims nothing at all about the aircraft before the board has spoken',
    unaskedPreflight?.counts.length === 0 &&
      (unaskedPreflight?.lines.length ?? -1) === 0 &&
      !/\bok\b/.test(unaskedPreflight?.text ?? '') &&
      !/FAIL/.test(unaskedPreflight?.text ?? ''),
  );
  check(
    'and it offers the read without offering anything that could move the aircraft',
    (await preflightButton())?.disabled === false,
    (await preflightButton())?.text ?? 'no read button',
  );

  // The arming word, which roadmap 5.5 appended to every status body. It is on
  // this tab rather than on Live because this is the tab a person reads before
  // a flight, and it is a *status reading* rather than a walk: the checklist
  // above is what the panel below it costs, and this one costs nothing beyond
  // what the board already sent.
  //
  // What is checked is the sentence's provenance, not just its presence. The
  // demo board boots disarmed with nothing in the way, so the answer is
  // "nothing is in the way" *and* "the switch is off" — the second half being
  // the one that stops the first from being read as a readiness claim, since
  // the request-level gates were never asked. This app cannot compute either
  // sentence: it has no receiver, no attitude estimate and no mixer.
  const readArming = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^arming$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      return {
        note: panel.querySelector('.note')?.textContent.trim() ?? null,
        text: panel.innerText,
      };
    });
  const arming = await readArming();
  check('the Preflight tab carries the arming word STATUS appends', arming !== null);
  check(
    'and it says where the reading came from rather than presenting it as its own',
    /from the last status the board sent/.test(arming?.text ?? ''),
    `${arming?.note}: ${(arming?.text ?? '').slice(0, 60)}…`,
  );
  check(
    'and a board with nothing in the way says so, with the switch that was never asked',
    /Nothing is in the way/.test(arming?.text ?? '') &&
      /arm switch is off/.test(arming?.text ?? '') &&
      /not checked yet/.test(arming?.text ?? ''),
    arming?.note ?? 'no note',
  );
  check(
    'and it never turns an absent word into a readiness reading',
    // The demo board sends the word, so the *predates* sentence must not be
    // here. The other direction is covered by `features: null` in the vitest
    // suite, where the panel is rendered against a peer with no capability word.
    !/does not send the arming word/.test(arming?.text ?? ''),
    arming?.note ?? 'no note',
  );

  // A wait with the tab open, before anything is clicked. If the panel polled —
  // the way the Receiver and Sensors panels do — this is where a checklist
  // would appear without being asked for.
  await settle(2500);
  const stillUnread = await readPreflight();
  check(
    'and it is not a poll, so a wait with the tab open produces no checklist',
    stillUnread?.note === 'not read' && stillUnread?.lines.length === 0,
    `${stillUnread?.note}: ${stillUnread?.lines.length ?? '?'} line(s) after 2.5 s`,
  );

  check('the checklist can be read', await clickButton('Read it again'));
  await settle(2000);
  const checklist = await readPreflight();
  check(
    'the board’s checklist came back as one line per check, in its own order',
    checklist !== null && checklist.lines.length === 24,
    checklist === null ? 'no panel' : `${checklist.lines.length} line(s)`,
  );
  // The two ends, because they are the two the firmware puts there on purpose:
  // the console check it opens with and the arming line it sums everything
  // into. A list that came back shuffled would still be twenty-four lines.
  check(
    'and it starts with the console and ends with the arm line',
    checklist?.lines[0]?.name === 'console' && checklist?.lines[checklist.lines.length - 1]?.name === 'arm',
    `${checklist?.lines[0]?.name} … ${checklist?.lines[checklist?.lines.length - 1]?.name}`,
  );
  // The sentence, not the name. `detail` is the console's line verbatim, and
  // this one was composed by the board rather than by the page: nothing in this
  // app writes the words "the board's own port".
  check(
    'and the sentences are the board’s, not words this page composed',
    checklist?.lines[0]?.sentence === "console attached to the board's own port" &&
      /refused - no receiver has spoken/.test(checklist?.lines[23]?.sentence ?? ''),
    checklist?.lines[0]?.sentence ?? 'no first sentence',
  );

  // The counts row, read as text: three separate numbers with the firmware's
  // own names on them, and no total anywhere. The demo board has no FAIL line
  // and that is honest — it is a simulator on a bench with no receiver.
  check(
    'the three verdicts are counted separately',
    checklist !== null &&
      checklist.counts.length === 3 &&
      /FAIL/.test(checklist.counts[0] ?? '') &&
      /\bok\b/.test(checklist.counts[1] ?? '') &&
      /reading/.test(checklist.counts[2] ?? ''),
    (checklist?.counts ?? []).join(' | '),
  );
  check(
    'and this board reports no failure, which is what a bench board reports',
    // The count reads `FAIL  0 FAIL` — the firmware's marker column, then the
    // number, then the verdict's name. Both words are `FAIL` and that is the
    // board's own vocabulary rather than the page's.
    /FAIL\s+0\s+FAIL/.test(checklist?.counts[0] ?? ''),
    checklist?.counts[0] ?? 'no counts',
  );
  check(
    'and the three are never added up into one number',
    !/\b24 checks?\b/i.test(checklist?.text ?? '') && !/\b24 passed\b/i.test(checklist?.text ?? ''),
    // The three counts again, which is what is on screen where a total would
    // be. A page that had summed them would print a fourth number here.
    (checklist?.counts ?? []).join(' | ') || 'no counts row',
  );
  check(
    'and the panel says what it is rather than what it looks like',
    /A reading, not a test/.test(checklist?.text ?? ''),
    (checklist?.text ?? '').includes('A reading, not a test')
      ? 'it says so'
      : 'no sentence saying what this is',
  );

  // Leave the tab and come back. The checklist is what the board said rather
  // than what is happening now, so it survives — and, unlike the Receiver's
  // bars, nothing re-reads it on the way back in.
  await clickButton('Parameters');
  await settle(1500);
  await clickButton('Preflight');
  await settle(400);
  const keptPreflight = await readPreflight();
  check(
    'the checklist is still there after leaving the tab and coming back',
    keptPreflight?.lines.length === 24 && /^no failures, read /.test(keptPreflight?.note ?? ''),
    `${keptPreflight?.lines.length ?? '?'} line(s), note ${keptPreflight?.note}`,
  );

  // 3k. Mission, which milestone 12 added, and the tab where the *demo board*
  // is the interesting part. Five claims:
  //
  //  - the panel is drawn and claims nothing before a person asks, and it does
  //    not poll — the twenty-four-frame metadata walk, the Receiver's bars and
  //    the Sensors' sections all read themselves; this one must not, because a
  //    mission status nobody asked for is the app interrogating an aircraft;
  //  - **the two facts are two facts.** `requested` and `active` are drawn as
  //    separate labelled claims and neither is computed from the other, which is
  //    the whole reason the wire carries them in two bytes;
  //  - **Start is two presses and the first one sends nothing.** Asserted by
  //    reading the board again after the first press: the missions-started
  //    counter is still zero, because the press only changed what the button
  //    says;
  //  - **the demo board refuses the start, and says why in the firmware's own
  //    terms.** It carries no `wp_count` row, so `START` is answered
  //    `NO_WAYPOINTS` — and the panel prints that verdict rather than inventing
  //    a mission or going quiet;
  //  - the waypoints are named as parameters, so a person who wants to write one
  //    is sent to the tab that owns them instead of concluding there is no
  //    editor anywhere.
  const readMission = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^mission$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      const facts = [...panel.querySelectorAll('.mission-fact')].map((f) => ({
        label: f.querySelector('.fact-label')?.textContent.trim() ?? '',
        on: f.classList.contains('on'),
        text: f.querySelector('.fact-text')?.textContent.trim() ?? '',
      }));
      const rows = {};
      const grid = panel.querySelector('.mission-grid');
      if (grid !== null) {
        const keys = [...grid.querySelectorAll('dt')].map((d) => d.textContent.trim());
        const values = [...grid.querySelectorAll('dd')].map((d) => d.textContent.trim());
        keys.forEach((k, i) => (rows[k] = values[i]));
      }
      return {
        note: panel.querySelector('.note')?.textContent.trim() ?? null,
        facts,
        rows,
        plot: panel.querySelector('svg.mission-plot') !== null,
        tiles: panel.querySelectorAll('svg.mission-plot image').length,
        text: panel.innerText,
      };
    });
  const missionButtons = () =>
    page.evaluate(() =>
      [...document.querySelectorAll('.panel button')].map((b) => ({
        text: b.textContent.trim(),
        disabled: b.disabled,
      })),
    );

  const missionOpen = await clickButton('Mission');
  check('the Mission tab opens rather than sitting disabled', missionOpen === true);
  await settle(600);

  const unaskedMission = await readMission();
  check('the mission panel is drawn before anything is asked of it', unaskedMission !== null);
  check(
    'and it says it has not been read rather than drawing an idle aircraft',
    unaskedMission?.note === 'not read' && /Nothing read yet/.test(unaskedMission?.text ?? ''),
    `${unaskedMission?.note}, ${unaskedMission?.facts.length ?? '?'} fact(s) drawn`,
  );
  check(
    'and it claims nothing at all about the aircraft before the board has spoken',
    unaskedMission?.facts.length === 0 && Object.keys(unaskedMission?.rows ?? {}).length === 0,
    `facts ${unaskedMission?.facts.length ?? '?'}, rows ${Object.keys(unaskedMission?.rows ?? {}).length}`,
  );
  // Not "the verbs are disabled" but "the verbs are not drawn at all": a
  // disabled Start is a Start that is one bug away from being pressable, and
  // the state before a first read is the one where pressing it means least. The
  // only control the panel has before the board has spoken is the read.
  const beforeRead = await missionButtons();
  check(
    'and it offers nothing that could move the aircraft until it has been read',
    beforeRead.length === 1 && beforeRead[0].text === 'Read it again' && !beforeRead[0].disabled,
    beforeRead.map((b) => `${b.text}${b.disabled ? ' (disabled)' : ''}`).join(' | ') || 'no buttons',
  );

  // A wait with the tab open. The Receiver and Sensors panels re-read on their
  // own clock; this one must not, and 2.5 s is longer than this app's fastest
  // one.
  await settle(2500);
  const stillUnreadMission = await readMission();
  check(
    'and it is not a poll, so a wait with the tab open reads nothing',
    stillUnreadMission?.note === 'not read' && stillUnreadMission?.facts.length === 0,
    `${stillUnreadMission?.note}: ${stillUnreadMission?.facts.length ?? '?'} fact(s) after 2.5 s`,
  );

  check('the mission can be read', await clickButton('Read it again'));
  await settle(1500);
  const missionState = await readMission();
  check(
    'the board’s own numbers came back, in the firmware’s words',
    missionState?.rows['waypoints'] === 'none — there is nothing to fly' &&
      missionState.rows['switch channel'] === 'none configured' &&
      missionState.rows['missions started'] === '0',
    `${missionState?.rows['waypoints']} / ${missionState?.rows['switch channel']} / started ${missionState?.rows['missions started']}`,
  );
  // The two facts, read off the DOM rather than off one sentence: two elements,
  // each with its own label and its own text. A panel that had derived one from
  // the other would have one element here.
  check(
    'requested and flying are drawn as two facts, and neither is derived',
    missionState?.facts.length === 2 &&
      missionState.facts[0].label === 'requested' &&
      missionState.facts[1].label === 'flying' &&
      missionState.facts[0].text !== missionState.facts[1].text,
    (missionState?.facts ?? []).map((f) => `${f.label}: ${f.on ? 'on' : 'off'} — ${f.text}`).join(' | '),
  );
  check(
    'and this board is neither, which is what a bench board with no waypoints is',
    missionState?.facts.every((f) => !f.on) === true && missionState?.facts[0].text === 'no mission is asked for',
    (missionState?.facts ?? []).map((f) => f.text).join(' | '),
  );
  check(
    'and the note says what the reading is, not just when it was taken',
    /^idle, read \d+s ago$/.test(missionState?.note ?? ''),
    missionState?.note ?? 'no note',
  );
  // No map tiles, checked as an absence in the drawing rather than as a promise
  // in the caption: an `<image>` inside the plot means a raster fetched from
  // somewhere, which is the one thing this page does not do.
  check(
    'and the mission is drawn without asking a server for a map',
    missionState?.plot === true && missionState?.tiles === 0,
    missionState?.plot === true ? `${missionState?.tiles} tile(s)` : 'no plot drawn',
  );

  // Start, in two presses, and the first press is checked by reading the board
  // rather than by reading the button: the counter the firmware keeps is the
  // only thing that can say whether anything was sent.
  await clickButton('Start');
  await settle(400);
  const afterFirstPress = await missionButtons();
  check(
    'starting is two presses, so the first one only asks',
    afterFirstPress.some((b) => /^Confirm: start the mission$/.test(b.text)) &&
      afterFirstPress.some((b) => b.text === 'Cancel') &&
      !afterFirstPress.some((b) => b.text === 'Start'),
    afterFirstPress.map((b) => b.text).join(' | '),
  );
  await clickButton('Read it again');
  await settle(1500);
  const afterAsking = await readMission();
  check(
    'and the first press sent nothing: the board has still started no missions',
    afterAsking?.rows['missions started'] === '0',
    `started ${afterAsking?.rows['missions started']}`,
  );

  // The second press, which does send. The board refuses it — this table has no
  // waypoints — and the refusal is the panel's job to report.
  await clickButton('Start');
  await settle(300);
  await clickButton('Confirm: start the mission');
  await settle(1500);
  const refusedMission = await readMission();
  check(
    'and confirming sends the verb, which this board refuses for want of waypoints',
    /refused: there is nothing to fly/.test(refusedMission?.text ?? ''),
    refusedMission?.text.split('\n').find((l) => /refused:/.test(l)) ?? 'no verdict on screen',
  );
  check(
    'and a refused start leaves the request off, rather than showing a mission running',
    refusedMission?.facts.every((f) => !f.on) === true &&
      refusedMission?.rows['missions started'] === '0' &&
      refusedMission?.rows['flying waypoint'] === 'none in progress',
    (refusedMission?.facts ?? []).map((f) => `${f.label} ${f.on ? 'on' : 'off'}`).join(' | '),
  );
  check(
    'and the panel says where the waypoints are actually written',
    /on the Parameters tab/.test(refusedMission?.text ?? '') && /wp0_lat/.test(refusedMission?.text ?? ''),
    /on the Parameters tab/.test(refusedMission?.text ?? '') ? 'it names the tab' : 'no such sentence',
  );

  // Stop is one press and behind nothing — it is the button a person reaches
  // for when they are unsure. Its effect here is that the *status* goes back to
  // OK, so the refusal sentence above is gone without a confirmation ever
  // appearing.
  await clickButton('Stop');
  await settle(1500);
  const stoppedMission = await readMission();
  check(
    'stopping is one press, and it clears the refusal rather than the request',
    !/refused:/.test(stoppedMission?.text ?? '') && stoppedMission?.rows['missions started'] === '0',
    stoppedMission?.text.split('\n').find((l) => /refused:/.test(l)) ?? 'no refusal left on screen',
  );
  // One press, and nothing appeared in between: no `Confirm:` button is on
  // screen now, and the refusal above was cleared by the single click rather
  // than by a second one. This is the asymmetry the panel is built on — a stop
  // that needed confirming would be a stop that arrives a second late.
  const afterStop = await missionButtons();
  check(
    'and it was never behind a confirmation',
    afterStop.some((b) => b.text === 'Stop') && !afterStop.some((b) => /^Confirm/.test(b.text)),
    afterStop.map((b) => b.text).join(' | '),
  );

  // Home, both ways. The demo board reports a 3D fix, so setting it is not
  // refused; clearing a home that is already clear is not refused either,
  // because there was nothing to forget.
  await clickButton('Set home');
  await settle(1500);
  check('setting home is accepted by a board that knows where it is', !/refused:/.test((await readMission())?.text ?? ''));
  await clickButton('Clear home');
  await settle(1500);
  check('and clearing a home that is already clear is not an error', !/refused:/.test((await readMission())?.text ?? ''));

  // Back to the table, so the disconnect check below reads the page it expects.
  await clickButton('Parameters');
  await settle(300);

  // 3l. Calibration, which milestone 11 added. It is the last tab and the one
  // where a wrong press changes a bias the aircraft flies on, so the checks are
  // about what the page *withholds* as much as what it shows:
  //
  //  - it opens **and asks the board on opening** — unlike every other tab,
  //    because the session runs on the board and a tab opened over a running
  //    one must fill in rather than sit blank;
  //  - **the verb drawn is the session's, not the request's.** That is this
  //    opcode's one subtlety: every reply is the same thirty-seven bytes, so a
  //    `status` poll during a gyro calibration reports `gyro` — and a board
  //    that has never calibrated reports *no session*, rather than a session of
  //    the verb that happened to ask. Read right after the start, because the
  //    start's own reply is the one that carries `sampling — gyro`;
  //  - **the six faces are the board's bitmask.** One command banks one face,
  //    and the count on screen is read from the board rather than from a
  //    counter this page keeps — so it survives the tab being left and
  //    re-entered, which is the next check;
  //  - **a finished session is drawn in the console's own word**, `done`, with
  //    the numbers the board measured under the names the verb gives them;
  //  - and the one calibration whose number a person has to supply says so, in
  //    a sentence that would be false on any of the other three.
  const readCalibration = () =>
    page.evaluate(() => {
      const panel = [...document.querySelectorAll('.panel')].find((p) =>
        /^calibration$/i.test(p.querySelector('h2')?.textContent.trim() ?? ''),
      );
      if (panel === undefined) return null;
      // The session readout is the *first* `dl.kv` in the panel. The results and
      // the six-face table are two more further down, and a check that read the
      // wrong one would be reading a different claim.
      const rows = {};
      const first = panel.querySelector('dl.kv');
      if (first !== null) {
        const keys = [...first.querySelectorAll('dt')].map((d) => d.textContent.trim());
        const values = [...first.querySelectorAll('dd')].map((d) => d.textContent.trim());
        keys.forEach((k, i) => (rows[k] = values[i]));
      }
      const bar = panel.querySelector('.meter[role="progressbar"]');
      const faces = /(\d+) of (\d+) faces measured/.exec(panel.innerText);
      return {
        rows,
        samples: bar === null ? null : Number(bar.getAttribute('aria-valuenow')),
        target: bar === null ? null : Number(bar.getAttribute('aria-valuemax')),
        faces: faces === null ? null : { done: Number(faces[1]), of: Number(faces[2]) },
        buttons: [...panel.querySelectorAll('button')].map((b) => ({
          text: b.textContent.trim(),
          disabled: b.disabled,
        })),
        text: panel.innerText,
      };
    });
  // The face button carries the face's position in its label, so it is found by
  // pattern rather than by the exact text `clickButton` matches on.
  const clickButtonMatching = (pattern) =>
    page.evaluate((source) => {
      const re = new RegExp(source);
      const b = [...document.querySelectorAll('.panel button')].find((x) =>
        re.test(x.textContent.trim()),
      );
      if (b === undefined || b.disabled) return false;
      b.click();
      return true;
    }, pattern);

  const calibrationOpen = await clickButton('Calibration');
  check('the Calibration tab opens rather than sitting disabled', calibrationOpen === true);
  await settle(600);

  const openedCal = await readCalibration();
  check('the calibration panel is drawn on opening', openedCal !== null);
  // **This is the one tab that asks on opening rather than on a press**, and the
  // difference is deliberate. The session runs on the *board*, so a tab opened
  // over a calibration already in progress has to fill in — a panel that waited
  // for a press would sit blank over a session that is sampling. The evidence
  // that it asked is that the board's answer is drawn with no button touched.
  check(
    'and it asks the board on opening, so a session already running fills in rather than sitting blank',
    openedCal?.rows['Session'] === 'no session — this board has not calibrated anything',
    openedCal?.rows['Session'] ?? 'no session row',
  );
  check(
    'and the reading it draws is the board’s, not a session of the verb that happened to ask',
    openedCal?.rows['State'] === 'done' && !/sampling/.test(openedCal?.text ?? ''),
    `${openedCal?.rows['State'] ?? '?'} / ${openedCal?.rows['Session'] ?? '?'}`,
  );

  check('the session can be read again on demand', await clickButton('Read the session'));
  await settle(1200);
  const readCal = await readCalibration();

  const gyroOffered = (readCal?.buttons ?? []).find((b) => b.text === 'Calibrate the gyroscope');
  check(
    'the gyroscope calibration is offered and enabled on a disarmed board',
    gyroOffered !== undefined && !gyroOffered.disabled,
    gyroOffered === undefined ? 'not drawn' : `disabled ${gyroOffered.disabled}`,
  );
  check('the gyroscope calibration can be started', await clickButton('Calibrate the gyroscope'));
  // Read straight back, before the follow's first poll: the *start's own reply*
  // is what is on screen, and it is the one that says `sampling`. Half a second
  // later the session would be over and this would be asserting the finish.
  await settle(120);
  const running = await readCalibration();
  check(
    'and the verb drawn is the session’s, not the one the page last asked about',
    running?.rows['Session'] === 'sampling — gyro',
    running?.rows['Session'] ?? 'no session row',
  );
  check(
    'and the progress bar is drawn against the board’s own target, at the board’s own count',
    running?.target === 500 && running.samples !== null && running.samples < 100,
    `${running?.samples ?? 'none'} of ${running?.target ?? 'none'}`,
  );

  await settle(900);
  const gyroDone = await readCalibration();
  check(
    'a finished calibration is drawn in the console’s own word, not an invented one',
    gyroDone?.rows['State'] === 'done' && gyroDone?.rows['Session'] === 'idle — the last session was gyro',
    `${gyroDone?.rows['State']} / ${gyroDone?.rows['Session']}`,
  );
  check(
    'and the numbers under it are the board’s, named by the verb that measured them',
    /bias roll \(mdps\)/.test(gyroDone?.text ?? '') && /1180/.test(gyroDone?.text ?? ''),
    (gyroDone?.text ?? '').split('\n').find((l) => /bias roll/.test(l)) ?? 'no results drawn',
  );

  check('the accelerometer flow offers its first face', await clickButtonMatching('^Measure face 1 — '));
  await settle(1200);
  const afterFace = await readCalibration();
  check(
    'and one command banks one face, counted by the board rather than by this page',
    afterFace?.faces?.done === 1 && afterFace.faces.of === 6,
    `${afterFace?.faces?.done ?? '?'} of ${afterFace?.faces?.of ?? '?'} faces`,
  );
  check(
    'and the button names the face still to come rather than the one just measured',
    (afterFace?.buttons ?? []).some((b) => /^Measure face 2 — /.test(b.text)),
    (afterFace?.buttons ?? []).map((b) => b.text).find((t) => /^Measure face/.test(t)) ?? 'no face button',
  );

  check(
    'the one calibration whose number a person supplies says where the number comes from',
    /Needs a multimeter/.test(afterFace?.text ?? '') &&
      /vbat_ratio/.test(afterFace?.text ?? ''),
    /Needs a multimeter/.test(afterFace?.text ?? '') ? 'it says so' : 'no such sentence',
  );
  check(
    'and the panel says the calibration does not outlive the battery until it is saved',
    /lost at power-off until you save/.test(afterFace?.text ?? '') &&
      /Parameters tab/.test(afterFace?.text ?? ''),
    /lost at power-off until you save/.test(afterFace?.text ?? '') ? 'it says so' : 'no such sentence',
  );

  // The face count is the *board's*, so leaving the tab and coming back finds it
  // where it was — the same reason the checklist survives, and the property the
  // panel's own sentence leans on when it says the flow can be resumed.
  await clickButton('Parameters');
  await settle(1200);
  await clickButton('Calibration');
  await settle(1200);
  const keptCal = await readCalibration();
  check(
    'the faces already banked survive leaving the tab and coming back',
    keptCal?.faces?.done === 1 && keptCal?.rows['Session'] === 'idle — the last session was accel',
    `${keptCal?.faces?.done ?? '?'} face(s), ${keptCal?.rows['Session'] ?? 'no session row'}`,
  );

  await clickButton('Parameters');
  await settle(300);

  // 4. Disconnect.
  check('a Disconnect button is present', await clickButton('Disconnect'));
  await settle(800);
  text = await bodyText();
  check('it is back to the connect form', /connect/i.test(text) && !text.includes('aerialkit-demo'));

  // 5. Reconnect. The workflow W4 names, and the one where state leaks show up.
  check('Connect is offered again', await clickButton('Connect'));
  await settle(2500);
  text = await bodyText();
  check('it reconnected and re-read the board', text.includes('aerialkit-demo'));
}

// 6. Nothing complained in the console during any of it.
check('no console errors across the whole workflow', consoleErrors.length === 0, consoleErrors.join(' | '));
note('console errors', consoleErrors.length === 0 ? 'none' : consoleErrors.join(' | '));

await browser.close();
console.log(failures === 0 ? `== ${mode}: all checks passed` : `== ${mode}: ${failures} FAILED`);
process.exit(failures === 0 ? 0 : 1);
