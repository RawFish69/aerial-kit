import { Button } from '@blueprintjs/core';
import type { ReactNode } from 'react';
import { Feature, reasonFor } from '../protocol/features';
import type { CalibrateVerb, LogSource, MissionVerb } from '../protocol/constants';
import type { OutputTestRequest } from '../protocol/messages';
import type { SessionSnapshot } from '../session/types';
import { AttitudeView } from './views/Attitude';
import { BlackboxView } from './views/Blackbox';
import { CalibrationView } from './views/Calibration';
import { MotorSpeedPanel, OutputTestPanel, OutputsView, Sticks } from './views/Controls';
import { BackupView } from './views/Backup';
import { FirmwareView } from './views/Firmware';
import { BLURBS, GroupView } from './views/Group';
import { MissionView } from './views/Mission';
import { ModesView } from './views/Modes';
import { ParametersView } from './views/Parameters';
import { PreflightView } from './views/Preflight';
import {
  ArmingPanel,
  DiagnosticsPanel,
  IdentityPanel,
  LivePanel,
  Panel,
  ReceiverPanel,
  SensorsPanel,
  type ParameterActions,
} from './panels';

/**
 * The rail.
 *
 * Before this file the workspace was three `if` branches in `App.tsx` and no
 * registry at all: every panel existed whether or not anything could back it,
 * and a person looking at a bare page had no way to tell "your firmware is
 * older than this app" from "the app forgot to render something".
 *
 * **The rule this file exists for: a tab that cannot be backed is still in the
 * rail, disabled, carrying the reason.** The reason names the opcode, not the
 * bit — a person reading "does not answer `rc channels`" knows what to search
 * for in the firmware; a person reading "missing bit 4" does not.
 *
 * There are two ways a tab can be unusable and they are different facts, so
 * they get different sentences:
 *
 *  - **The board cannot.** Its capability word says so, or it predates the
 *    word. That is a reading, and `reasonFor` is the one place that knows the
 *    difference between an absent word and an absent bit.
 *  - **This app cannot yet.** The opcode is specified in
 *    `firmware/docs/16-protocol.md` and this view was never written. A tab
 *    enabled by a board capability whose view does not exist would be worse
 *    than a disabled one: it would open onto nothing and read as a firmware
 *    fault.
 *
 * Both are reported through the same field so the rail has one way to say "not
 * now". A tab is listed only when at least one of the two is the honest
 * answer, and the sentence says which.
 */

export type Family = 'aerialkit' | 'msp' | 'mavlink';

/** Everything a tab's view may read. Passed whole rather than in pieces, so a
 *  new tab does not need a new prop threaded through `App`. */
export interface WorkspaceProps {
  readonly snapshot: SessionSnapshot;
  readonly actions: ParameterActions;
  readonly busy: boolean;
  readonly streamHz: number;
  readonly setStreamHz: (hz: number) => void;
  /** Asks the board for the stream. Separate from `setStreamHz`, which only
   *  moves the picker — a view that ran the request from the setter would
   *  subscribe on every keystroke of a number field. */
  readonly onStream: (hz: number) => void;
  readonly nowMs: number;
  /** A user request to open and review staged parameter edits. */
  readonly reviewEdits?: number;
  readonly onReviewEditsConsumed?: () => void;
  readonly onRefresh: () => void;
  readonly onSave: () => void;
  /**
   * Whether the Receiver tab should be polling `rc channels`.
   *
   * On the props rather than inside the panel because the panel is not allowed
   * to own a session, and because the caller is the only thing that knows when
   * the tab is on screen. Memoised by `App`: a new function identity each
   * render would have the panel stop and restart its own polling.
   */
  readonly onWatchRc: (on: boolean) => void;
  /** One `rc channels` exchange now, for the panel's own button. */
  readonly onReadRc: () => void;
  /**
   * Whether the Sensors tab should be polling `sensor info`. Same contract as
   * `onWatchRc`: on the props, because the panel may not own a session and only
   * the caller knows whether the tab is on screen.
   */
  readonly onWatchSensors: (on: boolean) => void;
  /** One full round over every sensor topic now. */
  readonly onReadSensors: () => void;
  /**
   * Whether the Motors tab should be polling `motor telemetry`. Same contract
   * as `onWatchRc`, with one addition: on nearly every board this is a watch
   * that will not start, because the capability bit is clear and the session's
   * `watchMotors` refuses. The panel says so where the numbers would be.
   */
  readonly onWatchMotors: (on: boolean) => void;
  /** One `motor telemetry` exchange now. */
  readonly onReadMotors: () => void;
  /**
   * The outputs' three acts, and **none of them is a `watch`**.
   *
   * The descriptor list is the shape of the aircraft rather than a reading that
   * goes stale — how many pads, which are servos, which are reversed does not
   * change while a person watches it — so there is no interval here, the same
   * way the blackbox has none. What the two one-shot calls below do is *drive*,
   * and neither is a subscription: a hold is ended by the board's own timeout
   * or by the stop that follows a released button, not by a timer this page
   * owns.
   */
  readonly onRefreshOutputs: () => void;
  readonly onOutputTest: (request: OutputTestRequest) => void;
  readonly onStopOutputs: () => void;
  /** Whether a view is drawing the attitude live (speeds up the status poll).
   *  Memoised by `App`, for the same reason as `onWatchRc`. */
  readonly onWatchAttitude: (on: boolean) => void;
  /** Switches the built-in Demo board's `airframe` parameter via the real
   *  protocol. Only honoured when `snapshot.identity?.isDemo === true`. */
  readonly onSelectDemoAirframe?: (airframe: number) => void;
  /**
   * Read the board's preflight checklist. A one-shot read, not a watch — see
   * `PreflightView` for why a checklist is asked for rather than polled.
   */
  readonly onReadPreflight: () => void;
  /**
   * The mission's two acts, and **the read is a one-shot while the verbs are
   * not** — but neither is a `watch`. A mission changes when a person asks it
   * to or when the flight loop acts, and this app offers no subscription to the
   * second, so there is no interval here for the same reason the checklist has
   * none: polling would draw a page of counters moving under a person's eyes
   * while the facts that matter — requested, flying — only move when something
   * acts.
   */
  readonly onReadMission: () => void;
  readonly onMission: (verb: MissionVerb) => void;
  /**
   * The calibration wizard's four acts.
   *
   * **The watch is the interesting one and it is not like the others.** The
   * Receiver's and the Sensors' watches are polls this page runs because the
   * thing it draws changes; a calibration watch is a session the *board* is
   * running, and this page follows it because a 500-sample measurement is over
   * in half a second and a person watching a still screen would reasonably
   * conclude nothing happened. It stops on its own when the board says the
   * session ended — the panel is not allowed to own a session, so the interval
   * lives in `AerialKitSession` and is ended there.
   *
   * `onCalibrate` carries the verb and, for the two that take one, a face and a
   * millivolt reading. It is one prop rather than four because the board has one
   * opcode: `calibrate gyro`, `calibrate accel 3` and `calibrate vbat 12600` are
   * the same command with different arguments, and four props would suggest four
   * routes where there is one.
   */
  readonly onCalibrate: (verb: CalibrateVerb, face?: number, mv?: number) => void;
  readonly onAbortCalibration: () => void;
  readonly onReadCalibration: () => void;
  readonly onWatchCalibration: (on: boolean) => void;
  /**
   * The blackbox's five acts, and note that none of them is a `watch`.
   *
   * Every other view here starts and stops a poll from an effect, because the
   * thing it draws is changing. A log is a recording that has already stopped
   * changing, so there is nothing to subscribe to: the tab asks once, on a
   * click, and the session keeps what came back. Adding a `watchLog` would put
   * an interval on a page whose whole point is that it does not poll.
   *
   * **`onStreamLog` is not a `watch` either, though it is the one that pushes.**
   * A watch is an interval the view owns and stops when it unmounts; a stream
   * is a range asked for once and ended by the board's own `DONE` frame. What
   * the two share is only the direction of the bytes.
   */
  readonly onSelectLog: (source: LogSource) => void;
  readonly onRefreshLogCount: () => void;
  readonly onReadLog: (count: number) => void;
  readonly onStreamLog: (count: number) => void;
  readonly onStopLog: () => void;
}

/** The board's `airframe` parameter, once the table has been read. */
export function airframeOf(snapshot: SessionSnapshot): number | null {
  const row = snapshot.parameters.find((candidate) => candidate.name === 'airframe');
  const value = row?.boardValue == null ? NaN : Number(row.boardValue);
  return Number.isInteger(value) ? value : null;
}

export interface Tab {
  readonly id: string;
  readonly label: string;
  /** Null when the tab can be opened; otherwise *why it cannot*, as a
   *  sentence. Never a bare absence. */
  readonly unavailable?: (snapshot: SessionSnapshot) => string | null;
  readonly families: readonly Family[];
  /**
   * Set on the parameter-driven tabs: which `ak_param_group_t` this tab is.
   *
   * Here so that the rail and the prose cannot come apart. `BLURBS` is keyed by
   * these numbers, and a test walks this array rather than a second list of the
   * same six — a group tab whose paragraph went missing, or a paragraph for a
   * group with no tab, is a test failure rather than a quiet nothing on screen.
   */
  readonly group?: number;
  readonly render: (props: WorkspaceProps) => ReactNode;
}

/**
 * A tab this app has not written the view for.
 *
 * The opcode is named on purpose, because the useful thing for a reader who
 * wants the tab is to know that the wire side is specified and the missing
 * half is here. The board's own answer is appended when it has one, so a
 * person with old firmware is not told to wait for an app release that would
 * not help them.
 */
function notBuilt(opcode: string, feature?: Feature) {
  return (snapshot: SessionSnapshot): string => {
    const base = `this app has no view for \`${opcode}\` yet - see firmware/docs/16-protocol.md for the protocol`;
    if (feature === undefined) return base;
    const board = reasonFor(snapshot.identity?.features ?? null, feature, opcode);
    // `reasonFor` returns null when the board *does* answer it. Then the app is
    // the only half missing, and saying so is the whole difference between
    // this tab and a broken one.
    return board === null ? base : `${base}. ${board}`;
  };
}

export const TABS: readonly Tab[] = [
  {
    id: 'attitude',
    label: 'Attitude',
    families: ['aerialkit'],
    // Opens for any board: STATUS is in every protocol version, so there is no
    // capability to wait for. Without an IMU the board reports level, and the
    // Sensors tab is where that is explained.
    render: ({ snapshot, busy, onWatchAttitude, onSelectDemoAirframe }) => {
      const canSwitchDemo =
        snapshot.identity?.isDemo === true &&
        onSelectDemoAirframe !== undefined &&
        snapshot.parameters.some((candidate) => candidate.name === 'airframe');
      return (
        <AttitudeView
          live={snapshot.live}
          airframe={airframeOf(snapshot)}
          onWatch={onWatchAttitude}
          onSelectDemoAirframe={canSwitchDemo ? onSelectDemoAirframe : undefined}
          demoSwitchDisabled={busy || !snapshot.permission.allowed}
          demoSwitchReason={snapshot.permission.allowed ? undefined : snapshot.permission.reason}
        />
      );
    },
  },
  {
    id: 'live',
    label: 'Live',
    families: ['aerialkit'],
    render: ({ snapshot, busy, streamHz, setStreamHz, onStream }) => (
      <div className="stack" style={{ marginTop: 0 }}>
        <LivePanel live={snapshot.live} telemetry={snapshot.telemetry} />
        <Panel title="Stream" note={snapshot.transport.label}>
          <div className="row">
            <label htmlFor="hz">rate</label>
            <select
              id="hz"
              style={{ width: 'auto' }}
              value={streamHz}
              onChange={(event) => setStreamHz(Number(event.target.value))}
            >
              {[0, 1, 5, 10, 20, 50].map((hz) => (
                <option key={hz} value={hz}>
                  {hz === 0 ? 'off' : `${hz} Hz`}
                </option>
              ))}
            </select>
            <Button onClick={() => onStream(streamHz)} disabled={busy || snapshot.phase === 'failed'}>
              Apply
            </Button>
          </div>
          <p className="small muted" style={{ marginTop: 10 }}>
            {snapshot.telemetry.agreedHz === null
              ? 'Off. Pick a rate and apply to start telemetry.'
              : snapshot.telemetry.agreedHz === 0
                ? 'The board declined to stream on this link (the console link cannot).'
                : `Streaming at ${snapshot.telemetry.agreedHz} Hz · ${snapshot.telemetry.received} frames received.`}
          </p>
        </Panel>
      </div>
    ),
  },
  {
    id: 'parameters',
    label: 'Parameters',
    families: ['aerialkit'],
    render: ({ snapshot, actions, busy, reviewEdits, onReviewEditsConsumed }) => <ParametersView snapshot={snapshot} actions={actions} busy={busy} reviewEdits={reviewEdits} onReviewEditsConsumed={onReviewEditsConsumed} />,
  },

  // ---- the parameter-driven tabs ----------------------------------------
  //
  // One group of the board's own table, drawn as a tab. The same rows
  // `Parameters` draws, narrowed by the group byte the board sent — not a
  // second table and not a curated list.
  //
  // **In `ak_param_group_t`'s own order, not in order of interest.** The rail
  // is the same rail on every board, so a person who learns that Arming is the
  // fourth tab keeps that after swapping boards, and a board whose group has no
  // rows keeps its tab in place saying so rather than having the rail reshuffle
  // around it.
  //
  // **Written out rather than generated from a list**, so that
  // `tools/check-tabs.py` — which reads this array for its `id` and `label` —
  // sees the whole rail. A spread would put six tabs in the app and six fewer
  // in the table that is supposed to be the same list.
  //
  // None of them has an `unavailable`, and that is deliberate: the group byte
  // arrives in `param info`, and a board that cannot describe its table gets
  // that sentence *on each of these tabs* rather than a disabled rail. The
  // missing half is the board's metadata, which is a fact about the table and
  // not about any one group of it.
  {
    id: 'rates',
    group: 1,
    label: 'Rates',
    families: ['aerialkit'],
    render: ({ snapshot, actions, busy }) => (
      <GroupView snapshot={snapshot} actions={actions} busy={busy} group={1} blurb={BLURBS[1] ?? null} />
    ),
  },
  {
    id: 'angle',
    group: 2,
    label: 'Angle',
    families: ['aerialkit'],
    render: ({ snapshot, actions, busy }) => (
      <GroupView snapshot={snapshot} actions={actions} busy={busy} group={2} blurb={BLURBS[2] ?? null} />
    ),
  },
  {
    id: 'arming',
    group: 3,
    label: 'Arming',
    families: ['aerialkit'],
    render: ({ snapshot, actions, busy }) => (
      <GroupView snapshot={snapshot} actions={actions} busy={busy} group={3} blurb={BLURBS[3] ?? null} />
    ),
  },
  {
    id: 'mixer',
    group: 5,
    label: 'Airframe & Mixer',
    families: ['aerialkit'],
    render: ({ snapshot, actions, busy }) => (
      <GroupView snapshot={snapshot} actions={actions} busy={busy} group={5} blurb={BLURBS[5] ?? null} />
    ),
  },
  {
    id: 'power',
    group: 7,
    label: 'Power',
    families: ['aerialkit'],
    render: ({ snapshot, actions, busy }) => (
      <GroupView snapshot={snapshot} actions={actions} busy={busy} group={7} blurb={BLURBS[7] ?? null} />
    ),
  },
  {
    id: 'failsafe',
    group: 8,
    label: 'Failsafe',
    families: ['aerialkit'],
    render: ({ snapshot, actions, busy }) => (
      <GroupView snapshot={snapshot} actions={actions} busy={busy} group={8} blurb={BLURBS[8] ?? null} />
    ),
  },

  {
    id: 'identity',
    label: 'Identity',
    families: ['aerialkit'],
    render: ({ snapshot, nowMs }) => (
      <IdentityPanel
        identity={snapshot.identity}
        transport={snapshot.transport}
        phase={snapshot.phase}
        openedAtMs={snapshot.openedAtMs}
        nowMs={nowMs}
      />
    ),
  },
  {
    id: 'diagnostics',
    label: 'Diagnostics',
    families: ['aerialkit'],
    render: ({ snapshot }) => (
      <DiagnosticsPanel snapshot={snapshot} events={snapshot.events} />
    ),
  },

  // ---- written later, in the order they are planned ----------------------
  //
  // Each names its opcode. Nothing appears here that this app has a view for:
  // a disabled tab is a statement about a missing half, and a `render` that
  // returned null would make that statement false.
  {
    id: 'receiver',
    label: 'Receiver',
    families: ['aerialkit'],
    // No `unavailable` field, deliberately: this tab opens for any board. The
    // board is still asked, because a firmware that predates the capability
    // word answers `rc channels` with `0x7F` and the panel says so in the
    // board's own terms rather than this rail guessing on its behalf — the same
    // rule the parameter table's metadata walk follows. (`tools/check-tabs.py`
    // reads an `unavailable` field as "this tab does not open", so absent is
    // the only way to say this one does.)
    render: ({ snapshot, busy, nowMs, onWatchRc, onReadRc }) => (
      <div className="stack" style={{ marginTop: 0 }}>
      <Sticks rc={snapshot.rc} />
      <ReceiverPanel
        rc={snapshot.rc}
        nowMs={nowMs}
        busy={busy}
        onWatch={onWatchRc}
        onRead={onReadRc}
      />
      </div>
    ),
  },
  {
    id: 'modes',
    label: 'Modes',
    families: ['aerialkit'],
    // Opens for any board: the rows are the board's own `*_channel` parameters.
    render: ({ snapshot, actions, busy, onWatchRc, onSave }) => (
      <ModesView snapshot={snapshot} actions={actions} busy={busy} onWatch={onWatchRc} onSave={onSave} />
    ),
  },
  {
    id: 'sensors',
    label: 'Sensors',
    families: ['aerialkit'],
    // Opens for any board, like the Receiver, and for the same reason: the
    // board is asked and the panel reports its answer in the board's own terms.
    // A firmware that predates the capability word answers `sensor info` with
    // `0x7F`, and the panel says *that* — which is the useful sentence, and one
    // this rail could not produce without guessing on the board's behalf.
    //
    // `App` does not poll a board whose word does not claim the bit (see
    // `watchSensors`), so an old board costs nothing here beyond the first
    // answer that says so.
    render: ({ snapshot, busy, nowMs, onWatchSensors, onReadSensors }) => (
      <SensorsPanel
        sensors={snapshot.sensors}
        nowMs={nowMs}
        busy={busy}
        onWatch={onWatchSensors}
        onRead={onReadSensors}
      />
    ),
  },
  {
    id: 'motors',
    label: 'Motors & Servos',
    families: ['aerialkit'],
    // Opens for any board, like the Receiver and the Sensors. The live levels
    // come from STATUS, which every protocol version answers, so there is
    // always something true to draw; the descriptor list and the test are
    // gated *inside* the panel, each with its own sentence naming whichever of
    // the two opcodes this board does not answer.
    //
    // **Not an `unavailable` field, and that is the interesting choice.** This
    // is the one tab whose missing half is dangerous rather than merely empty —
    // a person who opened it and found nothing might go looking for another way
    // to spin a motor. Leaving it open, with the refusal written where the
    // button would be, is the safer of the two: it names the firmware's gate
    // and says this app has not sent the opcode.
    // No `nowMs`: this panel no longer draws a countdown. It printed one
    // against the page's once-a-second clock and the browser check caught it
    // claiming "another 1313 ms" about the firmware's 500 ms window — a number
    // the board never said. It states the window it was given instead.
    render: ({
      snapshot,
      busy,
      nowMs,
      onWatchAttitude,
      onRefreshOutputs,
      onOutputTest,
      onStopOutputs,
      onWatchMotors,
      onReadMotors,
    }) => (
      <div className="stack" style={{ marginTop: 0 }}>
        <OutputsView live={snapshot.live} airframe={airframeOf(snapshot)} onWatch={onWatchAttitude} />
        {/* What the ESCs answered, under what the flight core is writing. The
            reason is computed here rather than inside the panel so that the
            panel, the session's own refusal and the capability list all read
            the same word. */}
        <MotorSpeedPanel
          motors={snapshot.motors}
          nowMs={nowMs}
          busy={busy}
          reason={reasonFor(
            snapshot.identity?.features ?? null,
            Feature.MOTOR_TELEMETRY,
            'motor telemetry',
          )}
          onWatch={onWatchMotors}
          onRead={onReadMotors}
        />
        <OutputTestPanel
          outputs={snapshot.outputs}
          busy={busy}
          reason={
            reasonFor(snapshot.identity?.features ?? null, Feature.OUTPUT_INFO, 'output info') ??
            reasonFor(snapshot.identity?.features ?? null, Feature.OUTPUT_TEST, 'output test')
          }
          // Unknown is not disarmed. `live.armed` is 'unknown' whenever the
          // last status is older than the staleness bound, and a board that
          // armed since would look exactly like one that had not — so the
          // button stays shut on both.
          disarmed={snapshot.live.armed === 'disarmed'}
          onRefresh={onRefreshOutputs}
          onTest={onOutputTest}
          onStop={onStopOutputs}
        />
      </div>
    ),
  },
  {
    id: 'blackbox',
    label: 'Blackbox',
    families: ['aerialkit'],
    // Opens for any board, like the Receiver and Sensors: `log info`, `log get`
    // and `log source` are version-1 opcodes with no capability bit, so there is
    // nothing to wait for. A device with no log reader answers, and the answer is
    // the interesting part — `log source` returns a refusal the panel shows in
    // the board's own terms, which is more useful than a rail that guessed.
    render: ({
      snapshot,
      busy,
      nowMs,
      onSelectLog,
      onRefreshLogCount,
      onReadLog,
      onStreamLog,
      onStopLog,
    }) => (
      <BlackboxView
        log={snapshot.log}
        busy={busy}
        nowMs={nowMs}
        // The stream is the one thing on this tab the board has to *claim*: it
        // is a `0x11` opcode behind a capability bit, unlike `log get`. A board
        // that does not answer it is not broken — the read still works one
        // record at a time — so this is a disabled button carrying the reason
        // rather than a tab that cannot open.
        streamReason={reasonFor(
          snapshot.identity?.features ?? null,
          Feature.LOG_STREAM,
          'log stream',
        )}
        onSelect={onSelectLog}
        onRefreshCount={onRefreshLogCount}
        onRead={onReadLog}
        onStream={onStreamLog}
        onStop={onStopLog}
      />
    ),
  },
  {
    id: 'backup',
    label: 'Backup',
    families: ['aerialkit'],
    // Opens for any board, like the Receiver and Sensors. A board whose table
    // has not been read has nothing to write, and the tab says that rather than
    // standing disabled — the same reading the group tabs give.
    //
    // **This is the only backup surface in the app.** `Parameters` used to
    // carry its own export/import in a JSON shape this app invented, and it is
    // gone: two buttons producing two files, one of which only this page can
    // open, is how a person ends up holding a backup that outlives nothing. The
    // firmware's `name=value` format is what the console writes to flash and
    // what `ak_params_deserialize` reads, and it is what is here now.
    render: ({ snapshot, actions, busy }) => (
      <BackupView snapshot={snapshot} actions={actions} busy={busy} />
    ),
  },
  {
    id: 'preflight',
    label: 'Preflight',
    families: ['aerialkit'],
    // Opens for any board, like the Receiver and the Sensors, and for the same
    // reason: the board is asked and the panel reports its answer in the
    // board's own terms. A firmware that predates the capability bit answers
    // `0x7F`, and the panel says *that* — which is the useful sentence, and one
    // this rail could not produce without guessing on the board's behalf.
    //
    // **Opened rather than greyed out, and this is the one tab where the choice
    // is about what a person would do next.** A disabled Preflight tab with
    // "your firmware does not answer this" on it tells somebody their aircraft
    // is unchecked and gives them nowhere to go; the open tab says the same
    // sentence, then points at the console, which has the command on every
    // build. Same reasoning as the Motors tab below.
    render: ({ snapshot, busy, nowMs, onReadPreflight }) => (
      <div className="stack" style={{ marginTop: 0 }}>
        {/* The summary first, the checklist underneath. The arming word is
            STATUS's own sentence and needs no read; the checklist is a walk.
            A person with a blocked aircraft wants the list of blockers before
            the evidence for each one. */}
        <ArmingPanel live={snapshot.live} />
        <PreflightView
          preflight={snapshot.preflight}
          nowMs={nowMs}
          busy={busy}
          reason={reasonFor(snapshot.identity?.features ?? null, Feature.PREFLIGHT, 'preflight')}
          onRead={onReadPreflight}
        />
      </div>
    ),
  },
  {
    id: 'calibration',
    label: 'Calibration',
    families: ['aerialkit'],
    // Opens for any board, like the Receiver and the Sensors, and for a reason
    // that matters more here: a person with a board that cannot calibrate still
    // needs to know *how* it calibrates, and `docs/06-console.md` gives every
    // build the console commands. A disabled tab would leave them with a
    // sentence about an opcode and nowhere to go.
    //
    // **This is the one tab from which a number can end up wrong in a way that
    // costs an aircraft**, so the board's own refusals — `ARMED`, `IMPLAUSIBLE`,
    // `NO_SAMPLES` — are drawn as readings rather than as errors, and the write
    // gate is shown rather than enforced here. The panel states the numbers went
    // into the parameter table and that `save` is a separate act, because a
    // calibration that a person believes is permanent and is not is the way this
    // goes wrong twice.
    render: ({ snapshot, busy, nowMs, onCalibrate, onAbortCalibration, onReadCalibration, onWatchCalibration }) => (
      <CalibrationView
        calibration={snapshot.calibration}
        nowMs={nowMs}
        busy={busy}
        reason={reasonFor(snapshot.identity?.features ?? null, Feature.CALIBRATE, 'calibrate')}
        // Unknown is not disarmed. Same reading as the Motors tab: a board that
        // armed since the last status frame would look exactly like one that had
        // not, so the buttons stay shut on both.
        disarmed={snapshot.live.armed === 'disarmed'}
        isDemo={snapshot.identity?.isDemo ?? false}
        onCalibrate={onCalibrate}
        onAbort={onAbortCalibration}
        onRead={onReadCalibration}
        onWatch={onWatchCalibration}
      />
    ),
  },
  {
    id: 'mission',
    label: 'Mission',
    families: ['aerialkit'],
    // Opens for any board, and for a sharper reason than the neighbouring tabs:
    // this is the one panel from which something can be *asked to move*. A
    // disabled tab would leave a person with a button they cannot see and a
    // sentence about an opcode they cannot act on. Opened, the panel says what
    // the board is doing — including "not read yet" and "requested but not
    // flying", which are answers — and names the console's own `mission`
    // command for a build that predates the bit.
    render: ({ snapshot, busy, nowMs, onReadMission, onMission }) => (
      <MissionView
        mission={snapshot.mission}
        parameters={snapshot.parameters}
        status={snapshot.live.status}
        nowMs={nowMs}
        busy={busy}
        reason={reasonFor(snapshot.identity?.features ?? null, Feature.MISSION, 'mission')}
        onRead={onReadMission}
        onMission={onMission}
      />
    ),
  },
  {
    id: 'firmware',
    label: 'Firmware',
    families: ['aerialkit'],
    // Opens for any board, and it is the one tab where that matters most: a
    // board that answered nothing is precisely the board whose owner wants to
    // know what it is running. The refusal is rendered as a paragraph rather
    // than a disabled control, because a greyed-out "Flash" button is an
    // invitation to look for the setting that ungrey it.
    render: ({ snapshot, nowMs }) => (
      <FirmwareView snapshot={snapshot} transport={snapshot.transport} nowMs={nowMs} />
    ),
  },
];

/** The tabs for one family. `msp` and `mavlink` have no rail of their own
 *  yet; their workspaces are drawn whole. */
export function tabsFor(family: Family): readonly Tab[] {
  return TABS.filter((tab) => tab.families.includes(family));
}

/** Whether a tab can be opened, and the reason it cannot. */
export function tabState(tab: Tab, snapshot: SessionSnapshot): { readonly open: boolean; readonly why: string | null } {
  const why = tab.unavailable?.(snapshot) ?? null;
  return { open: why === null, why };
}
