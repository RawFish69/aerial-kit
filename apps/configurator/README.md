# Web configurator

[Branding and logo assets](docs/BRANDING.md) · [Build and deployment](docs/BUILD-AND-DEPLOY.md)

A web page for looking at an AerialKit flight controller and changing its
parameters. It runs in a browser, talks the firmware's own config protocol, and
can be served as static files from anywhere.

A standalone component of the public Aerial Kit repository. See [Boundaries](#boundaries).

```sh
npm install
npm run dev              # http://localhost:5173
npm test                 # unit/integration suite; live SITL cases need AERIALKIT_SITL
npm run build            # static site in dist/
npm run verify:deploy    # build, serve over HTTPS at a subpath, check every asset
npm run verify:browser   # drive the built page in real Chrome (needs puppeteer-core)
```

For install/build/test/deployment in full, and the capability matrix — what the
app can do against which firmware over which transport, and how each cell was
verified — see [docs/BUILD-AND-DEPLOY.md](docs/BUILD-AND-DEPLOY.md).

## What it is for

Configuring a flight controller has one genuinely hard part, and it is not the
UI: **"the board said ok" is not the same sentence as "the aircraft changed."**
This app is built so that those never get merged.

Four facts are kept apart everywhere, in the code and on the screen:

| fact | who establishes it |
| --- | --- |
| **requested** | the person, by typing. Nothing has happened yet. |
| **echoed** | the wire. The board put the value in its parameter table. |
| **applied** | the board, in principle — but not on the wire. `null` today, and see below. |
| **persisted** | `param save`, and only that. |

A write that succeeds is reported as *echoed*. Whether the running firmware
then rebuilt what depends on it is a third fact, and the reply does not carry
it, so the app reports it as **not established** rather than picking an answer.
The sentence saying why sits under the row rather than in a manual.

## The armed gate

No write is sent while the board reports armed. That much is simple. The part
that matters is what happens when the app *does not know*:

- The armed state comes from status and telemetry frames. Nothing else.
- It goes stale after 2 s. A stale state becomes `unknown`, not `disarmed`.
- `unknown` closes the gate exactly like `armed` does, and the screen says so
  in a hatched banner rather than a quiet grey — a grey that reads as "probably
  fine" is the most dangerous thing this page could draw.
- The refusal is on the button's own `title`, so it is found by hovering as
  well as by reading.

The gate is enforced on the near side of the wire. Nothing is sent and then
rejected; the bytes never leave.

## Limitations it states about itself

Every open connection lists what it cannot establish, with the source file that
establishes the claim. The list is not hidden behind a disclosure and does not
only appear when something goes wrong.

- **A write's reply does not say whether the aircraft rebuilt for it.** The
  firmware *does* re-apply: `AK_PROTO_CMD_PARAM_SET` fires
  `ak_proto_io_t.on_change`, and `main.c` wires that to `parameters_changed()`,
  the same call the console's `set` makes. What the reply carries is a status
  byte and the table's own message, and nothing that reports the application
  fact — so a client cannot tell one firmware revision from another, and this
  app would rather say "not established" than read an answer out of a byte that
  does not hold one. See `src/session/limitations.ts`.
- **Setting a parameter is not gated on the aircraft's state; saving one is.**
  `save_parameters()` in `main.c` passes `ak_flight_config_writable(&flight)`
  into `ak_params_save`, and that returns true only while the aircraft is
  disarmed — the argument exists so no route can save without having asked.
  `AK_PROTO_CMD_PARAM_SET` has no such check, so a board that is armed would
  take a value over the config link. The gate you see on screen is this app's,
  and a different client would not have it.

**Both of those are now readings rather than memories.** The board's `hello`
carries a capability word — a `u32` of `AK_PROTO_FEATURE_*` bits appended after
the four fields the reply used to end at — and each limitation appears only when
the bit that would answer it is *clear*. The word is a property of the compiled
firmware, so a board that answers no optional command says so, and a board whose
`hello` ends before the field says something different: **`null` is not zero.**
`null` means "this firmware cannot say", and the app has separate wording for it,
because "this board has no capabilities" and "this board predates the question"
are different claims about an aircraft. `has()` therefore returns `false` for
`null`, and `reasonFor()` is the one place that knows the difference.

The word is also why the rail can be honest. A tab whose opcode the board does
not answer is still listed — disabled, with the sentence naming the opcode — so a
person sees "your firmware is older than this app" instead of a bare page. See
[the rail](#the-rail) below.

Both limitations were stated wrongly until 2026-09-30, and the earlier text is
worth recording rather than deleting: this list said the protocol had *no*
`on_change` field to fire and that neither `SET` nor `SAVE` checked flight
state. The first was false when it was written and stayed on screen for weeks,
because a paragraph about a symbol cannot be checked and nothing was checking
it. Every entry now carries a `citations` array of `path:symbol` pairs, and
`tools/check-citations.py` — part of `npm run verify:drift` — fails the build
when one stops resolving. Line numbers were replaced with symbol names for the
same reason: `ak_proto.c:211-247` stopped pointing at anything the day the file
changed, and no one noticed.
- **A board that cannot describe its parameters gets no ranges, and says so.**
  When the board's word lacks `PARAM_INFO` — or the word itself is absent — no
  parameter is shown with a range, a decimal count, a default or a help
  sentence. The names, indexes and values are still the board's own, read over
  `param get`; it is the *description* that is missing, and each row says
  `no description` rather than borrowing one. This app holds no fallback table,
  deliberately, and the entry names the two opcodes it asked for. See
  [the layout](#layout) for what that fallback cost.
- **A board with nowhere to save says so**, and the app stops claiming anything
  about persistence.
- **A console link cannot stream, and a refusal is a different fact from a
  promise.** The firmware answers a console subscribe with 0 by design: only the
  network link sets `can_stream` (`main.c`), because frames arriving among a
  person's keystrokes is a console nobody can use. The simulator does the same.
  Separately, `tools/akproto_sim.c` has no call to
  `ak_proto_telemetry_frame()`, so it could not push a frame even if it had
  agreed to. The app reports the 0 as the refusal it is; when a link *does*
  agree to a rate and then sends nothing, it records the agreement, waits,
  notices no frame came, and says that — rather than showing an empty graph.

## The rail

`src/ui/tabs.tsx` holds one array, `TABS`: the ordered list of sections, which
families each belongs to, and — for the ones that cannot be opened — the
sentence saying why. It replaced three `if` branches in `App.tsx` that had no
registry at all, which meant a panel appeared whether or not anything could back
it and a bare page gave no way to tell "your firmware is older than this app"
from "the app forgot to render something".

**A tab that cannot be backed is still in the rail, disabled, carrying the
reason.** There are two ways that happens, and they are different facts:

- **The board cannot.** Its capability word is missing the bit, or the word
  itself is absent. The sentence names the opcode, not the bit number: "this
  board's firmware does not answer `rc channels`" is something a person can go
  and search the firmware for. `reasonFor()` produces it, and it is the one
  place that distinguishes *predates the field* from *does not answer*.
- **This app cannot yet.** The opcode is specified in
  `firmware/docs/16-protocol.md` and the view was never written. The sentence
  says which half is missing, and appends the board's own answer when there is
  one, so a person with old firmware is not told to wait for a release that
  would not help them.

A disabled tab's `render` returns `null` and its `unavailable` function returns
the sentence; an enabled tab has a real `render` and no `unavailable`. That
pairing is the invariant, and it is why an enabled tab never opens onto nothing.

`docs/BUILD-AND-DEPLOY.md` carries the rail as a table, and
`tools/check-tabs.py` fails the build when the table and `TABS` disagree — the
labels, their order, and whether each opens. It deliberately does **not** compare
the reason text: those sentences live beside the code that decides them, and a
second copy in a table is a second thing to go stale.

## Firmware families

The same cable can carry an AerialKit board, a Betaflight board or a vehicle.
This app asks which before it does anything else, and the order it asks in is
not cosmetic — a flight controller's serial port carries the console *and* the
protocol, so a window that greeted every board with somebody else's protocol
would be typing at its own console.

| family | identity | live telemetry | parameters | writes | verified against |
| --- | --- | --- | --- | --- | --- |
| **AerialKit** | yes | yes, streamed | yes, the whole table | yes, gated | the firmware's own simulator, over the bridge |
| **Betaflight / INAV** | yes | yes, polled | **by name only** | **yes, gated by the board's own armed state** | captured frames from this repo's Betaflight stand-in; *no physical board* |
| **ArduPilot / PX4** | yes | yes, streamed | yes, the whole table | **yes, gated by this app's own rule** | `firmware/tools/mavlink_fake_vehicle.py`, which encodes and decodes every frame with pymavlink; *no physical vehicle, and not ArduPilot SITL* |

**A link is called MAVLink only when a frame on it passed its checksum.** A
MAVLink checksum needs a constant per message id that is not on the wire, so
three bytes that look like a header prove nothing; a stray `0xfd` in console
noise stays *unrecognised*. A stream that checksums but carries no heartbeat is
reported as exactly that, rather than rounded to a vehicle.

**A vehicle newer than this app's table is read, not refused — the record of
that decision, because the app used to do the opposite.** MAVLink lets a
dialect grow: a definition may append fields after `<extensions/>`, those go on
the wire after every ordinary field, and **they are excluded from the message's
`crc_extra`**. That exclusion is the whole reason a ground station and a
vehicle built years apart can still talk — a frame whose checksum validates has
proved the two sides agree about the *base* message — so a payload longer than
this app's own definition is ordinary traffic and not a fault. Until
2026-10-06 `decode()` threw on one, which meant a real PX4's `SYS_STATUS` —
battery voltage, current, remaining percentage and sensor health — was dropped
on arrival, once per frame, for the life of the link.

What the app does now, and what it deliberately will not do:

- **It reads the prefix.** The fields it has a definition for are decoded from
  the first `layout.length` bytes; the bytes past that are skipped, not parsed
  and not guessed at. `bytesBeyondTable()` is the count.
- **It says so once per message id**, at `info`, in the session's own log:
  *"SYS_STATUS carries 12 bytes past this app's definition of it… this app will
  not show what is in the rest."* Once and not per frame, because a 50 Hz
  stream would otherwise be fifty lines a second.
- **It does not display those bytes**, and no panel offers to. Doing so would
  mean inventing a field name for a number the vehicle never described.
- **The checksum is still checked first**, and refusing a bad one is what makes
  reading an over-long payload safe rather than merely lenient. That is the
  test that fails if the tolerance is ever widened into indifference.

The table is therefore a **floor and not a ceiling** — stated in
`MAVLINK_MESSAGES`' own docstring, because that is the assumption a future
edit is most likely to break. Six of the fifteen messages this app carries have
grown since the pinned dialect; the app already models five of them in full and
is behind on `SYS_STATUS` alone. Both facts are measured from PX4 1.17.0's own
`common.xml` by `tools/check-dialect.py` rather than checked by name.

**MAVLink was read-only, and is not any more — this is the record of that
decision.** It was the same *type-level* guarantee MSP had: `MavBoard` had no
method that could arm, disarm, change a flight mode, upload a mission or write a
parameter, and `tests/mavlink-session.test.ts` asserted the *complete* list of
methods on it. That list changed on purpose, and the diff to it — one method
appearing, `writeParameter` — is the record. What replaces the guarantee is the
same three properties the MSP board has, with one of them different, because the
two protocols answer differently and a record that pretended otherwise would be
the next reader's trap:

- **The gate is an app rule, and this app used to claim it was the vehicle's.**
  `writeBlockedBy` refuses an *armed* vehicle, a *stale* heartbeat and an
  *unknown* state — stale is not disarmed, and a heartbeat from four seconds ago
  is not evidence about now. But **neither ArduPilot 4.7.1 nor PX4 1.17.0 gates
  `PARAM_SET` on armed state**: `GCS_Param.cpp:265` (`handle_param_set`) and
  `mavlink_parameters.cpp:98` both take the write whatever the vehicle is doing.
  The page, the code and `MAV_LIMITATIONS[0]` now say the gate is *this app's
  own* and that the vehicle is not protecting itself. The previous sentence said
  the opposite and was simply false.
- **A write is reported as written only when the number agrees.** MAVLink has no
  correlation: a `PARAM_SET` is answered by an ordinary `PARAM_VALUE`,
  indistinguishable from one the vehicle was already streaming. So the arrival of
  a reply proves nothing, and agreement is decided by comparing the value against
  `Math.fround(write.value)` — `0.1` typed and `0.1` read back are not the same
  double, and a vehicle holds a `float32`. **The case that makes this
  load-bearing is a read-only parameter**: ArduPilot does not refuse it, it
  answers with an ordinary `PARAM_VALUE` carrying the **old value**
  (`acceptsParamSet = false` in `tests/mavlink-link.ts`, and the test that fails
  if the read-back is removed). Four outcomes, as everywhere else in this app:
  *pending*, *agreed*, *disagreed*, *refused*.
- **There is no separate save, and this is where MAVLink differs from MSP.**
  ArduPilot persists on set — `handle_param_set` runs `set_float` then
  `vp->save(force_save)`, so the write is in the vehicle's storage before the
  echo comes back — while MSP needs its own `MSP_EEPROM_WRITE`. The only
  storage command a MAVLink vehicle accepts is `MAV_CMD_PREFLIGHT_STORAGE` with
  `param1 == 2`, and that is `AP_Param::erase_all()`: a **wipe**, not a save.
  This app never sends it, and the page says there is nothing to press. Inventing
  a save button here to keep the two families symmetrical would have been a
  control that wipes an aircraft's configuration.

`MavBoard` therefore sends exactly three messages: a parameter-list request, a
telemetry-rate request, and a parameter write. The app's own
`MAV_LIMITATIONS[0]` says so, and the count in the limitations table is derived
from the message table rather than typed.

The stand-in vehicle in `firmware/tools/mavlink_fake_vehicle.py` **still answers
`PARAM_SET` with silence**, and that is now the point rather than a leftover: a
silent peer is the only one that produces *unresolved*, because MAVLink has no
reply meaning "refused". `tools/browser-check.mjs` checks that sentence end to
end against it. A stand-in that accepts writes, if one is ever wanted, belongs
behind a flag beside this one.

**MSP was read-only, and is not any more — this is the record of that decision.**
It was a *type-level* guarantee: `MspBoard` had no `write` to call, so a class
that cannot write could not write one, and a test asserted the list of methods
that must not exist. That guarantee is gone on purpose, and what replaces it is
narrower and checkable rather than weaker and vaguer. A write on a foreign board
now has three properties, each with a test that fails if it is removed:

- **The gate is the board's own armed state**, read from its status frame and
  never from anything typed on the page. `writeBlockedBy` refuses an *armed*
  board, a *stale* status frame and an *unknown* state — a status frame from four
  seconds ago is not evidence that the aircraft is on the ground now, and stale
  is not disarmed. The refusal happens before the frame is spent, and the test
  counts frames rather than trusting the sentence.
- **A write is reported as applied only when the board agrees**, by its own
  read-back. The four-fact discipline is not relaxed for somebody else's
  firmware. On Betaflight the reply to a set *is* the read-back, because
  `MSP2_CLI_SETTING` is the same command number for read and write and the reply
  carries the value the board now holds. **On INAV it is not**: `MSP2_COMMON_SET_SETTING`
  answers an *empty* acknowledgement (`$X>` with no payload) that says nothing at
  all about the value, so a client that trusted the ACK would report success for
  a board that ignored it. That case has its own test, and it is the reason the
  two families are two code paths rather than one.
- **Persisting is a separate, explicit action.** A write changes the running
  configuration and is gone when the battery comes out; `MSP_EEPROM_WRITE` (250 in
  both firmwares) is what makes it survive, and both firmwares refuse it while
  armed in their own code. The page keeps it a separate button, disabled until
  something has actually been written.

**A refusal is a refusal and not a clamp.** Out of range, real Betaflight returns
`MSP_RESULT_ERROR` — `cliSetSettingByName` refuses rather than clamping — so the
page reports *not applied* and keeps showing what the board actually holds. The
test that used to live here asserted a clamped value coming back, which was the
stand-in's invention rather than either firmware's behaviour.

One thing about the MSP parameters column is worth stating plainly, and it did
not change: **there is no "list the settings" request in MSP.** `MSP2_CLI_SETTING`
takes a *name* and answers the text `name = value`; a ground station that shows a
table ships its own list of names per release. So on a foreign board this app has
a box to type a name in, not a table — and on INAV a write cannot even be built
until a description has been read, because the description is the only place the
value's *width* is stated.

This is a difference between this app and the Tk window in
`firmware/tools/akconfig.py`, and both sentences are deliberate: the Tk window
still reads and never writes, for the reason recorded in
[`firmware/docs/27-configurator.md`](../../firmware/docs/27-configurator.md)
under "This window and the web one, where they differ".

Detection costs one deadline when it misses: a board that speaks MSP answers our
hello with silence, so the AerialKit probe has to time out before MSP is tried
(~600 ms by default). That is the price of asking in the safe order.

## Radio modules

A radio module (an ExpressLRS transmitter, such as the Aerial Kit ELRS USB TX Rev A3) is a
**separate device** from the flight controller, so it has its own page: the **Device** selector in
the top bar switches between *Flight controller* and *Radio module*, and the radio page has its own
connection. It speaks to the module the way a radio's ExpressLRS script does, over CRSF
(`src/protocol/crsf.ts`, checked against `protocols/vectors/crsf.json`):

| | what it does |
| --- | --- |
| identify | device ping, then the module's name, firmware version and setting count |
| settings | reads the whole menu field by field (chunked entries reassembled): selections, folders, info, commands |
| changes | **off until "Allow changes" is on**; a write is range-checked and the field read back |
| commands | Bind and the like run through their steps (click, poll, confirm when the module asks) |
| link | live link statistics (LQ, RSSI, SNR, rate) while a receiver is connected, and how long since the last |
| Bench | bounded TX drive, 16-channel RX capture, telemetry injection, CRC/resync/rate counters and JSON evidence |

Connections: **native USB serial at logical 400000 baud for TX and 420000 for RX**; CDC may ignore the
requested rate. **Demo radio** and **Demo RX radio** exercise the same frames without hardware
(`src/transport/demo-radio.ts`). Web Serial does not expose pre-open DTR/RTS control; the CRSF decoder
discards ROM text and resynchronizes on `0xC8`.

The Bench page requires **Allow changes** and a separate arm confirmation for motion. Stop, timeout and
disconnect paths send or request a safe disarm. A drive can pass its USB-write requirement, but RF remains
`NOT TESTED` until receiver RC frames and LINK_STATISTICS are observed.

Verified against the demo radios, memory/loopback transports and shared vectors; hardware verification is
still separate.

## Flashing firmware

**Flash firmware** chooses what a board runs and writes it over Web Serial with Espressif's
`esptool-js` (pinned, Apache-2.0, loaded only when flashing). The one board today is the Aerial Kit ELRS USB
TX Rev A3 (ESP32-S3). See [the flashing guide](../../docs/web-configurator.md#flash-the-rev-a3-radio).

**TX + RX, one image** (the default) writes `aerialkit-rev-a3-elrs-dual-role.bin` once at `0x0`
(`src/firmware/dual-role.ts`). The page carries a copy of the released manifest
(`src/firmware/rev-a3-release.json`; a test keeps it identical to the file in `firmware/`), not the image.
Before anything is written:

- the file's size and SHA-256 match the manifest (the release's, or one you give for your own build);
- its bootloader, TX and RX parts are ESP32-S3 images and hash as the manifest says;
- the board reports itself as an ESP32-S3 with 8 MB of flash;
- the erase warning is acknowledged.

The **RF-off diagnostic** and the advanced **single-role TX or RX** development images use the build's own
files (`.pio/build/<env>/`: bootloader.bin, partitions.bin, boot_app0.bin, firmware.bin), placed by their own
partition table (`src/firmware/flash.ts`).

Every write is read back as an MD5 by `esptool-js`. Tested with a simulated device and a mocked
`esptool-js`; *not yet run against a board from this page*.
STM32 and AT32 flight controllers (DFU) and ESP32 flight-controller targets are not flashed from this page.

## Transports

| | what it is | needs |
| --- | --- | --- |
| **Demo board** | a simulated AerialKit inside the page | nothing |
| **USB serial** | a board on a cable, via Web Serial | Chrome/Edge/Opera |
| **Local bridge** | the firmware simulator, or a port something else holds | `npm run bridge:setup` |

The demo board is a protocol peer, not a mock of the UI: it produces frames the
same decoder parses and answers commands the same client sends. Two rules stop
it passing for hardware, and both are enforced by tests — it answers to
`aerialkit-demo` rather than the captured `aerialkit-f405`, and it boots
*disarmed* where the firmware's simulator boots armed, so the gate can be seen
working.

Connecting is always a click. The app never opens a device because a page
loaded.

### The bridge

The trimmed public firmware does not ship the C host simulator. Supply an externally built simulator for this optional workflow; USB and the in-browser demo need none.

A browser cannot open a TCP socket or spawn a process. The bridge is a helper
that does both and relays bytes:

```sh
npm run bridge:setup                       # once; installs ws
npm run bridge:sim -- /path/to/aerialkit-sim  # an externally built simulator
npm run bridge -- --serial /dev/ttyACM0    # a port something else holds
npm run bridge -- --tcp 192.168.1.50:5760  # a board on the network
```

It does **not** parse the protocol and must never learn to. The moment it
interprets frames there are two implementations of the protocol and one is
always behind.

Two things it enforces rather than documents:

- **Loopback only.** It binds `127.0.0.1`. On a network, an unauthenticated byte
  pipe into a flight controller is a remote control for the aircraft on your
  desk. Binding elsewhere requires `--expose` and prints what that means.
- **It checks `Origin`.** WebSocket connections are not subject to the
  same-origin policy, so without this check any page a person visits could open
  `ws://127.0.0.1:8787` and start writing. Only pages served from this machine
  get through; a caller with no `Origin` at all is not a browser.

One client at a time, and that is not a limitation to work around: the protocol
correlates a reply to its request by the command byte alone, so two clients
writing at once would each receive the other's answers.

## Layout

```
src/protocol/    frames, CRC, message parsing, the request client, MSP, MAVLink, detection,
                 features.ts — the capability word and `has()`/`reasonFor()`
src/transport/   serial, bridge, demo board, and the Transport seam
src/session/     the four-fact model, the armed gate, the limitation list, and the two
                 foreign boards — MSP and MAVLink, each able to write one setting
src/ui/          the workspace: App.tsx, tabs.tsx — the rail registry — and the panels
src/firmware/    demo-table.json, the demo board's starting table — a fixture, never a source
tools/           capture-fixtures.py, capture-mavlink-fixtures.py, ak_table.py,
                 check-citations.py, check-table-drift.py, check-tabs.py,
                 check-dialect.py,
                 verify-drift.sh, verify-deploy.sh, verify-browser.sh, browser-check.mjs
bridge/          the local helper — its own package, its own dependencies
docs/            BUILD-AND-DEPLOY.md — install, build, deploy, the rail as a table
tests/           protocol, session and UI tests across the protocols, the sessions and the interface,
                 and 10 more against a live ArduPlane SITL that are skipped unless
                 AERIALKIT_SITL names one
```

`src/firmware/demo-table.json` is a **fixture**, not a source. It is the table
the demo board is handed at boot, which it then serves back over `param info`
and `param help` — so even the demo's ranges come off the wire.

A real board's description is read the same way. **The range, help text, decimal
count and group of every parameter are carried by the protocol**, in
`AK_PROTO_CMD_PARAM_INFO` (0x0A) and `AK_PROTO_CMD_PARAM_HELP` (0x0B), added
2026-09-30 under the `AK_PROTO_FEATURE_PARAM_INFO` capability bit
(`firmware/docs/16-protocol.md`). An entry is a name, a type, a group, a
decimal count and a flags byte, then either two bounds spelled as text or a
maximum text length, then the default — nine fields with no room in them for a
unit, which is why there is no unit column. `AerialKitSession.refresh()` walks
the table by index after the value walk and keys every description to its index,
never to its name.

Until that date this app instead held a build-time snapshot of the firmware's
source in `src/firmware/parameter-table.json` and showed it beside whatever
board answered. It had gone 32 rows stale against a 33-row flight table —
`arm_accel_lpf_hz` was missing and every row after it was displaced by one — and
nothing failed for a release, because every consumer joined the file to the
board's reply by name and a name the file lacked produced a row with *no* range,
which reads exactly like a parameter that has none. Keeping a second authority
is what made that possible; there is no fallback table now. A row the board does
not describe says `no description`, and the connection says why.

## Boundaries

- **Not part of the NAS console.** This is a standalone app with its own
  dependencies, its own tests and its own static build. It reads nothing from
  the NAS, writes nothing to it, and shares no code with the console. It is
  published alongside the flight-controller firmware in the public Aerial Kit repository.
- **Nothing is deployed.** No public host, no port, no secret in the bundle.
  `dist/` is built locally and served from a file or a dev server.
- **No secrets, and nothing to leak.** There is no credential anywhere in this
  app: Web Serial's chooser is the permission boundary, and the bridge is
  loopback-only.
- **Subpath deploys** are a build-time decision, not a hardcoded `/`:
  `AK_BASE=/aerialkit/configurator/ npm run build`. Verified: that command emits
  `src="/aerialkit/configurator/assets/index-*.js"`, and the default build emits
  `src="/assets/index-*.js"`. The environment variable is the only mechanism —
  there is no `build:subpath` script, because there used to be one that ignored
  `AK_BASE` and produced a build that 404s on its own assets under the subpath
  its name implied. See
  [docs/BUILD-AND-DEPLOY.md](docs/BUILD-AND-DEPLOY.md#deploying-under-a-subpath).

## Licensing

GPL-3.0-or-later, matching the firmware. Both protocol implementations here are
written from the wire documentation and from captured frames, not copied from
any firmware's C. The MSP decoders are pinned by tests against frames captured
from this repository's own Betaflight stand-in (`tools/capture-msp-fixtures.py`),
which is itself written from Betaflight's source; the test that reads those
fixtures back does its own framing longhand, so a mistake in either reader shows
up as a checksum that does not match rather than as a test that passes for the
wrong reason.

The MAVLink implementation is written the same way, from the wire documentation,
and is pinned the same way and more strongly. Every message definition in it —
field order, field type, array length, and the `crc_extra` constant that is not
on the wire — is compared against **pymavlink**, the reference implementation
that Mission Planner, QGroundControl and MAVProxy are built on, by
`firmware/tools/mavlink_check.py`. The frames it builds are compared byte for
byte against pymavlink's, apart from v2's trailing-zero truncation, which is
pymavlink's own behaviour.

**What that reference is not.** ArduPilot SITL is the usual reference for a
MAVLink client, and this is the one place in the repository where the gap is a
permission rather than an absence: **an ArduPlane SITL binary has been built on
this machine** (`./waf configure --board sitl` and the build both succeeded), so
"it is not installed here" would be false. What has not happened is a **run**.
`tests/sitl.test.ts` holds the ten semantic tests written to use it, and they
are skipped by name unless `AERIALKIT_SITL` names a vehicle — so they report as
*skipped*, never as *passing*. **Nothing in this repository is verified against
real ArduPilot firmware.** The stand-in used instead is
`firmware/tools/mavlink_fake_vehicle.py`, which encodes every frame
it sends with pymavlink and decodes every byte it receives with pymavlink — so
the client is still being checked against the reference implementation's bytes,
but against a simulated vehicle rather than against ArduPilot's own firmware.
Every claim about "an ArduPilot vehicle" in this repository means that stand-in.

## Reviewing configuration changes

The header separates edits staged in this page from board values not yet saved
in flash. **Review edits** opens the staged rows from any section. Search and
**Group** use the descriptions read from the board; filtering never changes the
scope of **Send all staged** or **Discard all staged**. Discarding staged edits
changes only this page.

Send or discard staged edits before **Save to flash**. Saving persists only
values already on the board. The usual armed-state and freshness gate still
applies. The demo is labelled throughout and resets on disconnect.

USB is selected initially when the browser supports it; **Explore demo** is an
explicit alternative. **Why unavailable?** below the section list makes every
disabled section's reason available to keyboard and touch users.
