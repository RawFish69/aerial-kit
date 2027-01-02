# Aerial Kit web configurator

[App source](../apps/configurator) · [Full build/deployment guide](../apps/configurator/docs/BUILD-AND-DEPLOY.md) · [Firmware](flight-controller-firmware.md)

A standalone React/TypeScript app for board identity, attitude, live diagnostics and parameter configuration. It detects supported firmware and exposes capabilities reported by the connected board. The built app is static files; the optional local bridge is a separate helper.

## Open the configurator

[Launch Aerial Kit Configurator](https://rawfish69.github.io/aerial-kit/) · [Download source](https://github.com/RawFish69/aerial-kit/archive/refs/heads/main.zip)

No installation is needed for the hosted app. Choose **Demo board**, then **Explore demo** to try it without hardware. Readings are simulated and edits reset on disconnect.

For a physical board:

1. Build and flash the correct [firmware profile](flight-controller-firmware.md). The public profiles are `FEATHER_F405`, `AERIALKIT_F405`, `AERIALKIT_GHF435` and the ESP32 devkits (`ESP32DEV`, `ESP32C3DEV`, `ESP32S3DEV`); a passing build does not establish that external sensors, wiring, or flight behaviour work on your hardware.
2. Open the app in a desktop browser that supports Web Serial, such as Chrome or Edge, and plug in a USB data cable.
3. Close other applications using the serial port. Select **USB serial**, click **Connect via USB**, and choose the board in the browser's permission dialog.
4. Confirm the board identity. Inspect attitude and sensor readings before editing parameters.

### 3D CAD Attitude view

The **Attitude** tab renders a Three.js 3D viewport alongside a primary-flight-display horizon and a 10 s trace chart. When `assets/meshes/` bundles are built (copied into `models/<bundle>/` by Vite), it loads the CAD `.msh` geometry for the active airframe — **AK Q5 Mk1** (`dc5`) for Quad X, **AK W2 Mk1** (`twin_1104`) for twin-wing, and **AK W1 Mk1** (`single_2205`) for single-wing — with motor-order prop spin and **Spin props** preview, falling back to procedural models if mesh assets are unavailable.

The page requests a device only after you click Connect. It does not flash firmware automatically. A board in ROM DFU mode must first be flashed and booted into the firmware's USB console. Safari and Firefox users can explore the demo or use a supported browser for USB.

## Flash the AerialKit 2.4GHz LoRa Transceiver

The AerialKit 2.4GHz LoRa Transceiver runs dual-role ExpressLRS today and is built to support AerialKit protocols too. One Rev A3 image file, `aerialkit-rev-a3-elrs-dual-role.bin`, holds both the transmitter and the receiver. The page does not include or download it — build it with `firmware/elrs-usb-tx-rev-a3/scripts/build.sh` (output in that folder's `dist/`), or use a copy you were given.

1. Note your binding phrase. Flashing erases it.
2. Fit a 2.4 GHz antenna or a 50 Ω load. On a new board, flash the **Board diagnostic** first, antenna
   disconnected.
3. In Chrome, Edge or Opera on a desktop, select **Flash firmware** and choose the `.bin` file. The
   page checks its size and SHA-256 against the released manifest (release `9b48f01f`, ExpressLRS 4.1.0).
   For your own build, also give its `.json` manifest under **Advanced**.
4. Read the warning, tick the box, press **Flash the TX and RX image** and choose the board. Keep it plugged
   in and the page open.

The write starts at `0x0` and replaces the partition table, binding, saved settings, Wi-Fi details, updates
installed over Wi-Fi and the file system. Only the last 56 KiB (crash dumps) is left alone.

**Choosing TX or RX:** move SW2, then unplug the board and plug it in again. The switch is only read at
power-up; no reflash is needed. TX shows a blue light and blinks once at start, RX a green one and blinks
twice. The board marks the switch only "TX/RX", not which position is which, so go by the light.

**If flashing stops partway:** the board may not start, but the ESP32-S3's built-in bootloader cannot be
overwritten. Unplug it, hold **BOOT** (SW1) while plugging it in, let go, and flash the same file again. If it
stops again, try another data cable or USB port and close other serial programs.

## Radio module Bench

Select **Radio module**, connect the native USB-CDC endpoint, and use the **Bench** panel below
the radio configuration pages. TX can stream bounded 150 Hz RC with a disarmed or explicitly confirmed
arm sequence. RX can capture 16 channels, monitor link statistics and inject representative telemetry.
The panel shows sent/captured rates, CRC, resync and framing counters and downloads the same values as
JSON evidence.

The page does not infer an RF link from commands it sent. LINK_STATISTICS and receiver RC frames must be
observed. Stop, timeout, navigation and disconnect paths send or request a safe disarm. Web Serial does
not expose pre-open DTR/RTS control, so a reset during open is possible; the decoder discards boot text
and resynchronizes on `0xC8`.

**Local bridge:** GitHub Pages serves HTTPS. Browsers can block an insecure `ws://` bridge from that page. Run the app locally with the loopback helper, or configure a trusted secure `wss://` endpoint using the [bridge guide](../apps/configurator/docs/BUILD-AND-DEPLOY.md). GitHub Pages hosts static assets and cannot run the bridge or firmware builds.

## Design

The default **Modern** theme (dark by default, with a **Light** variant alongside **Classic** and **OG**) takes one system from two references: Apple's
[Human Interface Guidelines](https://developer.apple.com/design/human-interface-guidelines)
for look and hierarchy, and Material Design 3 for behaviour (window size
classes as described for [Android](https://developer.android.com/develop/ui/compose/layouts/adaptive/use-window-size-classes),
colour roles as named in [material-web](https://github.com/material-components/material-web/blob/main/docs/theming/color.md)).
No Apple or Google fonts, icons, logos or code are used, and the page loads
nothing from another server.

| Topic | Choice |
|---|---|
| Layout | Compact (under 600 px): one column, tabs as a four-column grid. Medium (600–839 px): icon-and-label rail. Expanded (840 px and up): sidebar. Forms are one centred column. |
| Navigation | Flight controller, Radio module and Flash firmware are a segmented switcher in the top bar. It locks during a write and while a radio is connected. On a phone the top row holds the board and its armed state, then Save to flash, Disconnect and a More menu (re-read, theme, links). |
| Type | System font. 24 px page title, 17 px group title, 15 px body, 13 px secondary; nothing essential smaller. |
| Colour | Named roles (surface, ink, accent, danger, warning, success), each fill with its own content colour. Dark Modern is the default, with Light, Classic and OG options. |
| Spacing | 4 px grid; 8 px radius on controls, 12 px on groups; 44 px targets on touch screens. |
| Buttons | Filled for the one main action, tonal for the rest, text for quiet ones; red and amber fills keep their meaning. |
| Forms | Visible labels; parameters and settings are grouped rows with separators. |
| Progress | Determinate bars for reading the table and writing firmware. |
| Alerts | Inline, next to what caused them, with an icon and a title; colour is never the only signal. |

Tokens and control skins are in `src/styles/modern.css`; layout shared by all
themes is in `src/styles/base.css`; **Classic** and **OG** are in
`src/styles/classic.css`. Icons are Blueprint's (Apache-2.0).

### Looking at states without hardware

`npm run dev`, then open `/dev/sim.html`. It runs the app with simulated
devices: `?flash=ok|connect|chip|size|fail|reset|slow` for flashing,
`?device=msp|inav|mavlink` behind **Local bridge**, and `?table=new` for
parameters this app has never seen. It is not part of the production build.

## Run locally

Install Node.js 20+ and npm, then from the repository root:

```sh
cd apps/configurator
npm ci
npm run dev
```

Open the URL printed by Vite. Choose **USB serial** in a browser with Web Serial support, **Demo board** to explore without hardware, or **Local bridge** to connect through the helper. USB permission is granted through the browser's device chooser. See the [transport capability matrix](../apps/configurator/docs/BUILD-AND-DEPLOY.md) for supported browsers and firmware.

## USB recovery on Linux

If the board is silent, confirm that the selected port belongs to the board, close other serial clients and retry after a few seconds. ModemManager may probe a newly attached serial port and consume replies while the configurator is connecting. Check that your user has permission to open the serial device.

If ModemManager repeatedly claims the AerialKit USB console, a rule scoped to its USB ID can exclude it from modem probing:

```sh
sudo tee /etc/udev/rules.d/99-aerialkit.rules >/dev/null <<'EOF'
# AerialKit USB console (0483:5740) is not a modem.
ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", ENV{ID_MM_DEVICE_IGNORE}="1"
EOF
sudo udevadm control --reload-rules
```

Reconnect the board after reloading the rule, then use the browser's USB device chooser again. This changes host device handling; it does not flash the board or grant browser permission automatically. The firmware's USB console uses `0483:5740`; check the actual device ID before applying this rule to a different board.

## Configuration workflow

1. Connect and check the board identity, armed state and limitations.
2. Open Parameters; search by name/help or filter by the board's own group.
3. Edit values. These are staged in the app and have not reached the board.
4. Use **Review edits** and send staged values, or **Discard all staged**.
5. **Save to flash** persists the board's values. It is disabled while edits are still staged, so sending and saving remain distinct.

Writes are gated by armed state and freshness. An echoed value does not prove that the running controller applied it; the UI states what the protocol can establish. Backup/restore excludes secret values, and restoring stages changes for review.

## Build and check

```sh
npm test
npm run build
AK_BASE=/aerial-kit/ npm run build
npm run verify:deploy
```

`dist/` is the static site. `AK_BASE` sets an optional hosting subpath and also covers logo/favicon URLs. Live SITL tests require the simulator specified by `AERIALKIT_SITL`; without it those cases are skipped. The drift checks compare source citations, demo metadata and MAVLink dialect generation against `../../firmware/`. The public tree does not include the large C host simulator; Local bridge and live SITL workflows require an externally built simulator or a real serial bridge.

## GitHub Pages deployment

[The Pages workflow](../.github/workflows/configurator-pages.yml) tests and builds the app on relevant pushes to `main`; pull requests build without deploying. It publishes `apps/configurator/dist` with `AK_BASE=/aerial-kit/`, including the logo and favicon beneath that path.

In repository **Settings → Pages**, use **GitHub Actions** as the source. Run **Configurator and GitHub Pages** manually when enabling it for the first time. The deployment job needs `pages: write`, `id-token: write`, and the `github-pages` environment. A successful deployment exposes the app at the launch link above. See [GitHub's custom workflow guide](https://docs.github.com/en/pages/getting-started-with-github-pages/using-custom-workflows-with-github-pages) for repository settings.

## Connect Python to firmware

The [read-only Python example](../examples/firmware/) reads board identity and attitude over USB or a firmware TCP endpoint, then converts the firmware's NED/FRD attitude into the Python stack's ENU/FLU quaternion convention. It uses the same protocol client as the firmware tools. It is a telemetry example, not a flight-control loop.

## Brand and licence

The app uses the Aerial Kit icon, a rocket-style drone with four rotors. The [brand guide](branding.md) has the SVG files and how to use them. The configurator is GPL-3.0-or-later; see [its licence](../apps/configurator/LICENSE) and component notices.
