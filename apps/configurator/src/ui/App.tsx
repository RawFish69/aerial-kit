import { AnchorButton, Button, HTMLSelect, InputGroup, Menu, MenuDivider, MenuItem, Navbar, Popover, ProgressBar, Tag, type Intent } from '@blueprintjs/core';
import { Notice } from './panels';
import { useCallback, useEffect, useMemo, useState } from 'react';
import type { Loader } from '../firmware/flash';
import { detectFirmware, type Detection } from '../protocol/detect';
import { CalibrateVerb, MissionVerb, type LogSource } from '../protocol/constants';
import type { OutputTestRequest } from '../protocol/messages';
import { AerialKitSession } from '../session/aerialkit';
import { MspBoard } from '../session/foreign';
import { MavBoard } from '../session/mavlink';
import type { Session } from '../session/types';
import { BridgeTransport, DEFAULT_BRIDGE_URL } from '../transport/bridge';
import { FlashApp } from './FlashApp';
import { RadioApp } from './RadioApp';
import { DemoTransport } from '../transport/demo';
import { WebSerialTransport } from '../transport/webserial';
import { TransportError, type Transport, type TransportKind } from '../transport/types';
import { ArmedBanner, IdentityBadge, Limitations, Panel, type ParameterActions } from './panels';
import { ForeignWorkspace } from './foreign';
import { MavWorkspace } from './mavlink';
import { TabRail } from './TabRail';
import { useAging, useMavAging, useSession } from './useSession';
import { useMediaQuery } from './useMediaQuery';
import { applyTheme, isModernTheme, loadTheme, THEMES, type Theme } from './theme';
import { DEMO_AIRFRAME_PRESETS } from './views/Attitude';
import { Desktop, Notepad, Taskbar, TitleBar, useWindowDrag, type WindowState } from './xp';

/**
 * The workspace.
 *
 * One board, one session, one page. The connection controls sit in the top bar
 * in every state, the way a bench tool's port picker does: a person always
 * connects and disconnects from the same place.
 *
 * Connecting is always a click. For Web Serial that is a hard requirement of
 * the browser, and for the others it is the right shape anyway: this app never
 * opens a device because a page loaded.
 */

const REPO = 'https://github.com/RawFish69/aerial-kit';
const CONTACT = 'dev@nori.fish';
const LINKS = {
  guide: `${REPO}/blob/main/docs/web-configurator.md`,
  firmware: `${REPO}/tree/main/firmware`,
  source: REPO,
  issues: `${REPO}/issues`,
  contact: CONTACT,
};

const KINDS: ReadonlyArray<{ kind: TransportKind; label: string }> = [
  { kind: 'serial', label: 'USB serial' },
  { kind: 'demo', label: 'Demo board' },
  { kind: 'bridge', label: 'Local bridge' },
];

/** Stand-ins for hardware, passed only by the dev-only page in `dev/sim.tsx`. */
export interface Simulation {
  readonly flashLoader?: () => Promise<Loader>;
  readonly demo?: () => Transport;
  readonly bridge?: () => Transport;
}

type Device = 'fc' | 'radio' | 'flash';

const DEVICES: ReadonlyArray<{ id: Device; label: string; short?: string }> = [
  { id: 'fc', label: 'Flight controller', short: 'Controller' },
  { id: 'radio', label: 'Radio module' },
  { id: 'flash', label: 'Flash firmware' },
];

export function App({ simulation }: { readonly simulation?: Simulation } = {}) {
  /** Which device this page is for: the flight controller, or a radio module (its own page and port). */
  const [device, setDevice] = useState<Device>('fc');
  const [radioConnected, setRadioConnected] = useState(false);
  const [kind, setKind] = useState<TransportKind>(() => WebSerialTransport.supported() ? 'serial' : 'demo');
  const [reviewEdits, setReviewEdits] = useState(0);
  const [flashing, setFlashing] = useState(false);
  const [bridgeUrl, setBridgeUrl] = useState(DEFAULT_BRIDGE_URL);
  const [session, setSession] = useState<Session | null>(null);
  /** A board that is not ours. Mutually exclusive with `session`. */
  const [foreign, setForeign] = useState<MspBoard | null>(null);
  /** A vehicle that is not ours. Mutually exclusive with both. */
  const [mav, setMav] = useState<MavBoard | null>(null);
  const [detection, setDetection] = useState<Detection | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [streamHz, setStreamHz] = useState(10);
  const [nowMs, setNowMs] = useState(() => Date.now());
  const [theme, setTheme] = useState<Theme>(loadTheme);
  useEffect(() => applyTheme(theme), [theme]);
  /** Classic only: the window's state. Minimised keeps the board connected. */
  const [win, setWin] = useState<WindowState>('maximized');
  const [balloon, setBalloon] = useState<{ title: string; text: string } | null>(null);
  const [aboutOpen, setAboutOpen] = useState(false);
  const compactBar = useMediaQuery('(max-width: 1279.98px)');
  const narrow = useMediaQuery('(max-width: 599.98px)');
  /** Modern (dark or light) on a phone: the less used controls fold into one menu. */
  const modern = isModernTheme(theme);
  const phone = narrow && modern;
  // A restored window can be moved by its title bar; maximised, it cannot.
  const move = useWindowDrag(win === 'restored');
  const openAbout = useCallback(() => setAboutOpen(true), []);
  const closeAbout = useCallback(() => setAboutOpen(false), []);

  const snapshot = useSession(session);
  useAging(session);
  // A vehicle's armed state expires the same way ours does, so it is aged by the
  // same clock rather than left frozen on the last heartbeat.
  useMavAging(mav);

  // A clock for the "open for" field. Once a second is plenty for something a
  // person reads, and it keeps the page from re-rendering at frame rate.
  useEffect(() => {
    const timer = setInterval(() => setNowMs(Date.now()), 1000);
    return () => clearInterval(timer);
  }, []);

  const serialAvailable = useMemo(() => WebSerialTransport.supported(), []);

  const disconnect = useCallback(async () => {
    const current = session;
    const other = foreign;
    const vehicle = mav;
    setSession(null);
    setForeign(null);
    setMav(null);
    setDetection(null);
    setReviewEdits(0);
    if (current !== null) await current.close();
    if (other !== null) await other.close();
    if (vehicle !== null) await vehicle.close();
  }, [foreign, mav, session]);

  const connect = useCallback(async (choosePort = false, via: TransportKind = kind) => {
    setError(null);
    if (session !== null || foreign !== null || mav !== null) await disconnect();

    let transport: Transport;
    try {
      transport =
        via === 'serial'
          ? new WebSerialTransport(choosePort)
          : via === 'bridge'
            ? simulation?.bridge?.() ?? new BridgeTransport({ url: bridgeUrl })
            : simulation?.demo?.() ?? new DemoTransport();
    } catch (problem) {
      setError(describe(problem));
      return;
    }

    setBusy(true);
    try {
      // The demo board is ours by construction, so it is not interrogated. On a
      // real port the question is worth its cost: the same cable can carry an
      // AerialKit board, a Betaflight board or a vehicle, and which one it is
      // decides both what this app may send and what it may promise.
      if (via === 'demo') {
        const next = new AerialKitSession(transport);
        setSession(next);
        await next.open();
        await next.refresh();
        return;
      }

      await transport.open();
      const found = await detectFirmware(transport);
      setDetection(found);

      if (found.family === 'aerialkit') {
        const next = new AerialKitSession(transport, { linkAlreadyOpen: true });
        setSession(next);
        await next.open();
        await next.refresh();
        return;
      }

      if (found.family === 'msp') {
        const board = new MspBoard(transport, { linkAlreadyOpen: true });
        setForeign(board);
        await board.open();
        return;
      }

      if (found.family === 'mavlink') {
        // The bytes detection already heard are handed over rather than
        // discarded: a vehicle heartbeats on a period of its own, and waiting
        // for the next one would be a second of a dead-looking page for no
        // reason. They go through the same decoder, not a summary of it.
        const board = new MavBoard(transport, {
          linkAlreadyOpen: true,
          replay: found.mavlink?.heard ?? [],
        });
        setMav(board);
        await board.open();
        board.age();
        return;
      }

      // Nothing recognised. The link is closed rather than left open, and the
      // sentence says what was heard and what was not — a person whose cable is
      // fine but whose firmware is unknown is owed that difference.
      await transport.close();
      const lost = transport instanceof WebSerialTransport ? transport.earlyLoss : null;
      if (lost !== null) {
        setError(lost);
        return;
      }
      setError(
        `${found.detail}. Nothing was sent that could change the board.` +
          (found.family === 'silent' && via === 'serial'
            ? ' Check that the port you picked is the board (“AerialKit F405”, or ttyACM on Linux). ' +
              'On Linux, ModemManager can hold a new USB serial port for a few seconds after it appears — ' +
              'wait and connect again.'
            : ''),
      );
    } catch (problem) {
      setError(describe(problem));
    } finally {
      setBusy(false);
    }
  }, [bridgeUrl, disconnect, foreign, kind, mav, session, simulation]);

  const actions: ParameterActions = useMemo(
    () => ({
      edit: (index, value) => session?.edit(index, value),
      revert: (index) => session?.revert(index),
      reread: (index) => void session?.reread(index),
      write: (index) => void session?.write(index),
      writeAll: () => void session?.writeAll(),
      reset: (index) => void session?.resetParameters(index),
    }),
    [session],
  );

  // Stable identities, because the Receiver panel starts and stops its own
  // polling from an effect keyed on `onWatchRc`: a fresh function each render
  // would have the panel stop and restart the poll it just started.
  const onWatchRc = useCallback((on: boolean) => session?.watchRc(on), [session]);
  const onReadRc = useCallback(() => void session?.refreshRc(), [session]);
  const onWatchSensors = useCallback((on: boolean) => session?.watchSensors(on), [session]);
  const onReadSensors = useCallback(() => void session?.refreshSensors(), [session]);
  const onWatchMotors = useCallback((on: boolean) => session?.watchMotors(on), [session]);
  const onReadMotors = useCallback(() => void session?.refreshMotors(), [session]);
  const onWatchAttitude = useCallback((on: boolean) => session?.watchAttitude(on), [session]);
  const onSelectDemoAirframe = useCallback(
    (airframe: number) => {
      if (session === null) return;
      const current = session.snapshot;
      if (current.identity?.isDemo !== true) return;
      if (!DEMO_AIRFRAME_PRESETS.some((preset) => preset.airframe === airframe)) return;
      const row = current.parameters.find((candidate) => candidate.name === 'airframe');
      if (row === undefined) return;
      const next = String(airframe);
      if (row.boardValue === next && row.edited === null) return;
      void (async () => {
        session.edit(row.index, next);
        await session.write(row.index);
        const after = session.snapshot;
        const updated = after.parameters.find((candidate) => candidate.index === row.index);
        if (updated?.boardValue === next && after.preflight.atMs !== null) {
          await session.readPreflight();
        }
      })();
    },
    [session],
  );
  // The checklist is read, not watched: it is a record the board builds when
  // asked rather than a number that moves, so there is no timer here and this
  // is a plain one-shot like the outputs' listing.
  const onReadPreflight = useCallback(() => void session?.readPreflight(), [session]);
  // The mission's two. The read is a one-shot for the same reason the checklist
  // is; the verbs are the exception in this file — they are the only controls
  // in the app that ask an aircraft to *do* something, and their promise is
  // swallowed because the panel reads the answer out of the snapshot, where the
  // session has already put it. A refusal is an answer there rather than a
  // rejection, so there is nothing a `catch` here would be catching.
  // The calibration wizard's four. The watch is the one that is a timer, and it
  // is owned by the session rather than by the panel — a session runs for half a
  // second and a person watching a still screen would conclude nothing happened,
  // so this page follows it and the session stops the follow when the board says
  // the session is over. The two one-shots swallow their promise for the reason
  // the mission's do: a refusal is a *reading* here, already in the snapshot,
  // and there is nothing a `catch` would be catching.
  const onCalibrate = useCallback(
    (verb: CalibrateVerb, face = 0, mv = 0) => void session?.calibrate(verb, face, mv),
    [session],
  );
  const onAbortCalibration = useCallback(
    () => void session?.calibrate(CalibrateVerb.ABORT),
    [session],
  );
  const onReadCalibration = useCallback(
    () => void session?.calibrate(CalibrateVerb.STATUS),
    [session],
  );
  const onWatchCalibration = useCallback(
    (on: boolean) => session?.watchCalibration(on),
    [session],
  );
  const onReadMission = useCallback(() => void session?.mission(MissionVerb.STATUS), [session]);
  const onMission = useCallback(
    (verb: MissionVerb) => void session?.mission(verb).catch(() => undefined),
    [session],
  );
  // The outputs' three, and none is a watch: see `WorkspaceProps`. The two
  // driving ones swallow their promise — the panel reads the answer out of the
  // snapshot rather than from a return value, so a rejection that the session
  // has already recorded as `testError` has nowhere useful to go. The stop is
  // the exception in the other direction: it must *not* be swallowed silently,
  // but the session's own `testError` is what the panel shows, so its rejection
  // is caught there rather than here.
  const onRefreshOutputs = useCallback(() => void session?.refreshOutputs(), [session]);
  const onOutputTest = useCallback(
    (request: OutputTestRequest) => void session?.outputTest(request).catch(() => undefined),
    [session],
  );
  const onStopOutputs = useCallback(
    () => void session?.stopOutputs().catch(() => undefined),
    [session],
  );
  // The blackbox's five, and they are all one-shot: no timer, because a log is
  // not changing and asking again would return the same bytes. The stream is
  // the one that goes on arriving, and it ends on the board's own `DONE`
  // rather than on another click from here.
  const onSelectLog = useCallback((source: LogSource) => void session?.selectLog(source), [session]);
  const onRefreshLogCount = useCallback(() => void session?.refreshLogCount(), [session]);
  const onReadLog = useCallback((count: number) => void session?.readLog(count), [session]);
  const onStreamLog = useCallback((count: number) => void session?.streamLog(count), [session]);
  const onStopLog = useCallback(() => session?.stopLog(), [session]);

  const phase = snapshot?.phase ?? 'closed';
  const connected = mav !== null || foreign !== null || (session !== null && snapshot !== null);
  const open = connected || session !== null;
  const unsaved = snapshot?.unsaved ?? null;
  const staged = snapshot?.parameters.filter((row) => row.edited !== null).length ?? 0;
  const saveReason = staged > 0
    ? 'Send or discard the staged edits first. Saving writes only the values already on the board.'
    : snapshot?.permission.allowed ? null : snapshot?.permission.reason ?? 'Connect a board first.';

  const product = snapshot?.identity?.product ?? null;
  // Classic's tray balloon, once per board, the way new hardware announced itself.
  useEffect(() => {
    if (product === null) return;
    setBalloon({ title: 'Found New Hardware', text: `${product} is connected and ready to use.` });
    const timer = setTimeout(() => setBalloon(null), 7000);
    return () => clearTimeout(timer);
  }, [product]);

  const openDemo = () => {
    setKind('demo');
    void connect(false, 'demo');
  };
  const windowTitle = `Aerial Kit Configurator${product !== null ? ` - ${product}` : ''}`;
  // Classic and OG share the window, the menus and the taskbar.
  const classic = !modern;
  const links = LINKS;

  // Theme and links. Placed by width in the document, not with CSS order, so
  // the keyboard meets them where the eye does.
  const utilities = modern && !phone && (
    <div className="top-utilities">
      <HTMLSelect
        className="theme-picker"
        minimal
        aria-label="Theme"
        value={theme}
        onChange={(event) => setTheme(event.currentTarget.value as Theme)}
      >
        {THEMES.map((entry) => <option key={entry.id} value={entry.id}>{entry.label}</option>)}
      </HTMLSelect>
      <nav className="resource-links" aria-label="Project resources">
        <a href={LINKS.guide} target="_blank" rel="noreferrer">Docs</a>
        <a href={LINKS.source} target="_blank" rel="noreferrer">GitHub</a>
      </nav>
    </div>
  );

  // Never holds the armed state, Disconnect or Save to flash: those stay on the page.
  const more = phone && (
    <Popover
      placement="bottom-end"
      content={
        <Menu>
          {session !== null && (
            <MenuItem icon="refresh" text="Re-read table" onClick={() => void session.refresh()} disabled={busy || phase === 'failed'} />
          )}
          {session !== null && <MenuDivider />}
          <MenuDivider title="Theme" />
          {THEMES.map((entry) => (
            <MenuItem key={entry.id} icon={entry.id === theme ? 'tick' : 'blank'} text={entry.label}
              onClick={() => setTheme(entry.id)} />
          ))}
          <MenuDivider />
          <MenuItem icon="book" text="Docs" href={LINKS.guide} target="_blank" rel="noreferrer" />
          <MenuItem icon="git-repo" text="GitHub" href={LINKS.source} target="_blank" rel="noreferrer" />
        </Menu>
      }
    >
      <Button className="more-button" minimal icon="more" aria-label="More" />
    </Popover>
  );

  return (
    <>
    {classic && <Desktop win={win} onOpen={() => setWin('maximized')} onAbout={openAbout} />}
    <div
      className={`app ${connected ? 'is-connected' : 'is-idle'}${classic ? ` xp-window xp-${win}` : ''}`}
      style={classic ? move.style : undefined}
    >
      {classic && (
        <TitleBar
          title={windowTitle}
          win={win}
          setWin={setWin}
          onClose={() => {
            void disconnect();
            setWin('closed');
          }}
          theme={theme}
          setTheme={setTheme}
          links={links}
          onAbout={openAbout}
          dragHandlers={move.handlers}
          file={
            <Menu>
              {!open && <MenuItem icon="link" text="Connect" onClick={() => void connect()} disabled={busy} />}
              {!open && (
                <MenuItem icon="lab-test" text="Open demo board" onClick={openDemo} disabled={busy} />
              )}
              {session !== null && (
                <MenuItem icon="refresh" text="Re-read table" onClick={() => void session.refresh()} disabled={busy || phase === 'failed'} />
              )}
              {session !== null && (
                <MenuItem icon="floppy-disk" text="Save to flash" onClick={() => void session.save()} disabled={busy || saveReason !== null} />
              )}
              {open && <MenuDivider />}
              {open && <MenuItem icon="offline" text="Disconnect" onClick={() => void disconnect()} />}
            </Menu>
          }
        />
      )}
      <Navbar className="topbar">
        <Navbar.Group className="brand">
          <BrandMark />
          <Navbar.Heading>Aerial Kit <span className="brand-product">Configurator</span></Navbar.Heading>
        </Navbar.Group>

        {!open && more}

        {compactBar && utilities}

        {!open && (
          <div className="device-nav" role="group" aria-label="Device">
            {DEVICES.map((entry) => (
              <Button
                key={entry.id}
                minimal
                active={device === entry.id}
                aria-current={device === entry.id ? 'page' : undefined}
                aria-label={phone && entry.short !== undefined ? entry.label : undefined}
                // A write in progress stays on screen, and a connected radio is
                // left by its own Disconnect rather than by a stray tap here.
                disabled={(busy || flashing || radioConnected) && device !== entry.id}
                title={radioConnected && device !== entry.id ? 'Disconnect the radio first' : undefined}
                onClick={() => setDevice(entry.id)}
              >
                {phone ? entry.short ?? entry.label : entry.label}
              </Button>
            ))}
            <AnchorButton
              minimal
              role="link"
              href={`${import.meta.env.BASE_URL}sim/`}
              aria-label={phone ? 'Simulator' : undefined}
              title="Open the AerialKit Web Flight Simulator"
            >
              {phone ? 'Sim' : 'Simulator'}
            </AnchorButton>
          </div>
        )}
        {!open && device === 'fc' && (
          <ConnectBar
            kind={kind}
            setKind={setKind}
            bridgeUrl={bridgeUrl}
            setBridgeUrl={setBridgeUrl}
            serialAvailable={serialAvailable}
            busy={busy}
            onConnect={(choose) => void connect(choose)}
          />
        )}

        {session !== null && snapshot !== null && mav === null && foreign === null && (
          <>
            <div className="status">
              {/* Always on screen, on every tab: which board this is decides
                  what every other number on the page means. */}
              {snapshot.identity !== null && <IdentityBadge identity={snapshot.identity} />}
              <ArmedBanner live={snapshot.live} permission={snapshot.permission} />
            </div>
            <div className="actions">
              {staged > 0 && (
                <Button minimal intent="warning" icon="edit" onClick={() => setReviewEdits((value) => value + 1)}>
                  Review edits ({staged})
                </Button>
              )}
              {!phone && (
                <Button minimal icon="refresh" onClick={() => void session.refresh()} disabled={busy || phase === 'failed'}>
                  Re-read table
                </Button>
              )}
              <Button
                icon="floppy-disk"
                intent={unsaved !== null && unsaved > 0 ? 'primary' : 'none'}
                onClick={() => void session.save()}
                disabled={busy || saveReason !== null}
                title={saveReason ?? 'Write the running parameters to flash'}
              >
                Save to flash{unsaved !== null && unsaved > 0 ? ` (${unsaved})` : ''}
              </Button>
              <Button icon="offline" onClick={() => void disconnect()}>Disconnect</Button>
              {more}
            </div>
          </>
        )}

        {mav !== null && (
          <>
            <div className="status">
              <Tag minimal intent={phaseIntent(mav.snapshot.phase)}>{mav.snapshot.phase}</Tag>
              {detection !== null && <span className="small muted">{detection.detail}</span>}
            </div>
            <div className="actions">
              <Button onClick={() => void mav.readParameters()} disabled={busy || mav.snapshot.phase !== 'ready'}>
                Read parameters
              </Button>
              <Button icon="offline" onClick={() => void disconnect()}>Disconnect</Button>
              {more}
            </div>
          </>
        )}

        {foreign !== null && (
          <>
            <div className="status">
              <Tag minimal intent={phaseIntent(foreign.snapshot.phase)}>{foreign.snapshot.phase}</Tag>
              {detection !== null && <span className="small muted">{detection.detail}</span>}
            </div>
            <div className="actions">
              <Button onClick={() => void foreign.poll()}>Re-read</Button>
              <Button icon="offline" onClick={() => void disconnect()}>Disconnect</Button>
              {more}
            </div>
          </>
        )}
        {!compactBar && utilities}
      </Navbar>

      {phase === 'reading' && snapshot !== null && snapshot.readProgress !== null && snapshot.readProgress.total > 0 && (
        <div className="reading-progress" role="progressbar" aria-label="Reading the board" aria-valuemin={0}
          aria-valuemax={snapshot.readProgress.total} aria-valuenow={snapshot.readProgress.done}>
          <ProgressBar stripes={false} value={snapshot.readProgress.done / snapshot.readProgress.total} />
        </div>
      )}

      {error !== null && connected && <Notice intent="danger" className="page-notice">{error}</Notice>}

      {mav !== null ? (
        <main className="page">
          <MavWorkspace board={mav} />
        </main>
      ) : foreign !== null ? (
        <main className="page">
          <ForeignWorkspace board={foreign} />
        </main>
      ) : device === 'radio' && !open ? (
        <RadioApp serialAvailable={serialAvailable} onConnectedChange={setRadioConnected} />
      ) : device === 'flash' && !open ? (
        <FlashApp serialAvailable={serialAvailable} onBusyChange={setFlashing} makeLoader={simulation?.flashLoader} />
      ) : session === null || snapshot === null ? (
        <StartPage
          serialAvailable={serialAvailable}
          busy={busy}
          error={error}
          onDemo={openDemo}
        />
      ) : (
        <TabRail
          snapshot={snapshot}
          actions={actions}
          busy={busy}
          streamHz={streamHz}
          setStreamHz={setStreamHz}
          onStream={(hz) => void session.stream(hz)}
          nowMs={nowMs}
          reviewEdits={reviewEdits}
          onReviewEditsConsumed={() => setReviewEdits(0)}
          onRefresh={() => void session.refresh()}
          onSave={() => void session.save()}
          onWatchRc={onWatchRc}
          onReadRc={onReadRc}
          onWatchSensors={onWatchSensors}
          onReadSensors={onReadSensors}
          onWatchMotors={onWatchMotors}
          onReadMotors={onReadMotors}
          onWatchAttitude={onWatchAttitude}
          onSelectDemoAirframe={onSelectDemoAirframe}
          onReadPreflight={onReadPreflight}
          onCalibrate={onCalibrate}
          onAbortCalibration={onAbortCalibration}
          onReadCalibration={onReadCalibration}
          onWatchCalibration={onWatchCalibration}
          onReadMission={onReadMission}
          onMission={onMission}
          onRefreshOutputs={onRefreshOutputs}
          onOutputTest={onOutputTest}
          onStopOutputs={onStopOutputs}
          onSelectLog={onSelectLog}
          onRefreshLogCount={onRefreshLogCount}
          onReadLog={onReadLog}
          onStreamLog={onStreamLog}
          onStopLog={onStopLog}
          footer={
            <Panel title="Connection limits">
              <Limitations items={snapshot.limitations} permission={snapshot.permission} />
            </Panel>
          }
        />
      )}

      {session !== null && snapshot !== null && (
        <footer className="statusbar" aria-label="Connection status">
          <span>{snapshot.transport.label}</span>
          <span className={`phase phase-${phase}`}>
            {phase === 'reading' && snapshot.readProgress !== null
              ? `reading ${snapshot.readProgress.done}/${snapshot.readProgress.total}`
              : phase}
          </span>
          {snapshot.identity !== null && <span>protocol v{snapshot.identity.protocolVersion}</span>}
          {snapshot.identity !== null && <span>{snapshot.identity.parameterCount} parameters</span>}
          <span className={staged > 0 ? 'pending' : undefined}>
            {staged === 0 ? 'no staged edits' : `${staged} staged edit${staged === 1 ? '' : 's'}`}
          </span>
          <span className={unsaved !== null && unsaved > 0 ? 'pending' : undefined}>
            {unsaved === null ? 'flash state unknown' : unsaved > 0 ? `${unsaved} not saved to flash` : 'flash in sync'}
          </span>
          {snapshot.failure !== null && <span className="failure">{snapshot.failure}</span>}
        </footer>
      )}
    </div>
    {classic && (
      <Taskbar
        win={win}
        setWin={setWin}
        title={windowTitle}
        connected={connected}
        linkLabel={snapshot?.transport.label ?? ''}
        theme={theme}
        setTheme={setTheme}
        onDemo={() => {
          setWin('maximized');
          openDemo();
        }}
        onDisconnect={() => void disconnect()}
        links={links}
        balloon={balloon}
        onBalloonClose={() => setBalloon(null)}
        onAbout={openAbout}
      />
    )}
    {classic && aboutOpen && <Notepad onClose={closeAbout} />}
    </>
  );
}

function phaseIntent(phase: string): Intent {
  return phase === 'ready' ? 'success' : phase === 'failed' ? 'danger' : 'warning';
}

function BrandMark() {
  return (
    <img
      className="brand-mark"
      src={`${import.meta.env.BASE_URL}brand/aerial-kit-icon.svg`}
      width={28}
      height={28}
      alt=""
      aria-hidden="true"
    />
  );
}

function ConnectBar({
  kind,
  setKind,
  bridgeUrl,
  setBridgeUrl,
  serialAvailable,
  busy,
  onConnect,
}: {
  kind: TransportKind;
  setKind: (kind: TransportKind) => void;
  bridgeUrl: string;
  setBridgeUrl: (url: string) => void;
  serialAvailable: boolean;
  busy: boolean;
  onConnect: (choosePort: boolean) => void;
}) {
  const unavailable = kind === 'serial' && !serialAvailable;
  return (
    <div className="connectbar">
      <HTMLSelect
        aria-label="Connection"
        value={kind}
        onChange={(event) => setKind(event.currentTarget.value as TransportKind)}
        disabled={busy}
      >
        {KINDS.map((entry) => (
          <option key={entry.kind} value={entry.kind} disabled={entry.kind === 'serial' && !serialAvailable}>
            {entry.label}
            {entry.kind === 'serial' && !serialAvailable ? ' (not available in this browser)' : ''}
          </option>
        ))}
      </HTMLSelect>
      {kind === 'bridge' && (
        <InputGroup
          aria-label="Bridge address"
          className="bridge-url"
          value={bridgeUrl}
          spellCheck={false}
          onChange={(event) => setBridgeUrl(event.target.value)}
        />
      )}
      {kind === 'serial' && serialAvailable && (
        <Button minimal onClick={() => onConnect(true)} disabled={busy} title="Pick a different serial port">
          Choose port
        </Button>
      )}
      <Button intent="primary" icon="link" onClick={() => onConnect(false)} disabled={busy || unavailable} loading={busy}>
        Connect
      </Button>
    </div>
  );
}

/** What a person sees before anything is connected: what to do, and where the rest lives. */
function StartPage({
  serialAvailable,
  busy,
  error,
  onDemo,
}: {
  serialAvailable: boolean;
  busy: boolean;
  error: string | null;
  onDemo: () => void;
}) {
  return (
    <main className="start">
      <div className="start-body">
        <div className="window-caption" aria-hidden="true">Getting started</div>
        <header className="section-heading"><h1>Get started</h1></header>
        {error !== null && <Notice intent="danger">{error}</Notice>}
        {!serialAvailable && (
          <Notice intent="warning">
            This browser has no Web Serial, so it cannot open a USB port. Use Chrome, Edge or Opera on a desktop,
            or open the demo board to look around.
          </Notice>
        )}

        <section>
          <h2>Connect a flight controller</h2>
          <ol className="start-steps">
            <li>Flash the Aerial Kit firmware to your board. STM32, AT32 and ESP32 boards are supported, with more coming soon.</li>
            <li>Plug the board in over USB. <strong className="caution-text">Props off.</strong></li>
            <li>Pick <strong>USB serial</strong> above and press <strong>Connect</strong>, then choose the board's port.</li>
          </ol>
          <p className="muted">
            Nothing is written until you send it, and nothing is kept after power-off until you save to flash.
            Writes are refused while the board reports armed.
          </p>
          <Button onClick={onDemo} disabled={busy} icon="lab-test">Open demo</Button>
          <span className="muted small start-demo-note">A simulated board in this page. No hardware needed.</span>
        </section>

        <section>
          <h2>Resources</h2>
          <ul className="start-links">
            <li><a href={LINKS.guide} target="_blank" rel="noreferrer">Configurator guide</a><span>connecting, Linux USB permissions, the local bridge</span></li>
            <li><a href={LINKS.firmware} target="_blank" rel="noreferrer">Firmware</a><span>source, build and flash instructions</span></li>
            <li><a href={LINKS.issues} target="_blank" rel="noreferrer">Report a problem</a><span>GitHub issues</span></li>
          </ul>
        </section>

        <section>
          <h2>Contact</h2>
          <p>
            Developer email: <a href={`mailto:${CONTACT}`}>{CONTACT}</a>
          </p>
        </section>
      </div>
    </main>
  );
}

function describe(problem: unknown): string {
  if (problem instanceof TransportError) return problem.message;
  if (problem instanceof Error) return problem.message;
  return String(problem);
}
