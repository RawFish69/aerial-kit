import { act, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { describe, expect, it, vi } from 'vitest';
import { App } from '../src/ui/App';
import { ArmedBanner, Limitations, ParametersPanel } from '../src/ui/panels';
import type {
  BoardMeta,
  Limitation,
  LiveView,
  ParameterRow,
  Permission,
  SessionSnapshot,
} from '../src/session/types';
import { ALL_LIMITATIONS } from '../src/session/limitations';
import { DiagnosticsPanel } from '../src/ui/panels';
import { TabRail } from '../src/ui/TabRail';
import { MspBoard } from '../src/session/foreign';
import { ForeignWorkspace } from '../src/ui/foreign';
import { MavWorkspace } from '../src/ui/mavlink';
import { MavBoard } from '../src/session/mavlink';
import { demoParameters } from '../src/transport/demo';
import { OutputsView, RENEW_MS, OutputTestPanel } from '../src/ui/views/Controls';
import { MASK, exportText, fileNameFor, parseText, stageRestore } from '../src/ui/views/Backup';
import { BLURBS } from '../src/ui/views/Group';
import { TABS } from '../src/ui/tabs';
import { MissionView } from '../src/ui/views/Mission';
import { PreflightView } from '../src/ui/views/Preflight';
import { CalibrationView } from '../src/ui/views/Calibration';
import {
  CalibrateStatus,
  CalibrateVerb,
  MissionStatus,
  MissionVerb,
  PreflightVerdict,
} from '../src/protocol/constants';
import type { CalibrationState, MissionState as MissionReply, Status } from '../src/protocol/messages';
import type { CalibrationView as CalibrationViewState, MissionView as MissionViewState, PreflightView as PreflightViewState } from '../src/session/types';
import type { OutputList } from '../src/protocol/messages';
import {
  OUTPUT_TEST_MAX_MS,
  OUTPUT_TEST_MAX_PCT,
  OutputInfoStatus,
  OutputKind,
  OutputTestOp,
  OutputTestStatus,
} from '../src/protocol/constants';
import type { OutputView } from '../src/session/types';
import { FixtureTransport } from './msp-link';
import { MavFixtureTransport, MavFixtureVehicle } from './mavlink-link';

/**
 * The interface's contract with the person using it.
 *
 * These are not tests that the components render. They are tests that the
 * interface cannot say a reassuring thing it does not know — which is the only
 * failure mode of this app that matters, because every other one is visible on
 * the next screen and this one is not.
 */

const ALLOWED: Permission = { allowed: true, reason: 'the board reports disarmed, read 40 ms ago' };
const ARMED: Permission = {
  allowed: false,
  reason: 'the board says it is armed. This app does not write to an armed aircraft; disarm it and the write will be enabled.',
};
const STALE: Permission = {
  allowed: false,
  reason:
    'the armed state is 3200 ms old and this app stops trusting it at 2000 ms — the aircraft may have armed since.',
};

function live(over: Partial<LiveView> = {}): LiveView {
  return { status: null, telemetry: null, armed: 'disarmed', lastSeenMs: 40, stale: false, ...over };
}

/** A row whose description looks like one a board served over `param info`.
 *
 *  That is now the only way a row gets a description at all: there is no file
 *  fallback, so every field here is one the board would have had to send. The
 *  bounds are *text*, as they are on the wire — the protocol has no typed fields
 *  and the app parses them, so a test that handed over numbers would be testing
 *  a shape that cannot arrive. */
function meta(over: Partial<BoardMeta> = {}): BoardMeta {
  return {
    name: 'roll_kp',
    type: 0,
    typeName: 'float',
    group: 1,
    groupName: 'rates',
    decimals: 3,
    flags: 0,
    secret: false,
    min: '0.000',
    max: '3.000',
    maxLen: null,
    default: '0.250',
    help: 'rate loop P, roll',
    ...over,
  };
}

function row(over: Partial<ParameterRow> = {}): ParameterRow {
  return {
    index: 0,
    name: 'roll_kp',
    boardValue: '0.250',
    edited: null,
    meta: meta(),
    metaUnavailable: null,
    write: null,
    changedFromBoot: false,
    ...over,
  };
}

function actions() {
  return {
    edit: vi.fn(),
    revert: vi.fn(),
    write: vi.fn(),
    reread: vi.fn(),
    writeAll: vi.fn(),
    reset: vi.fn(),
  };
}

describe('the armed banner', () => {
  it('says the word, not only the colour', () => {
    // Colour never travels alone. Someone reading this on a washed-out bench
    // monitor, or who cannot distinguish the two hues, must still get it.
    const { container } = render(<ArmedBanner live={live()} permission={ALLOWED} />);
    expect(screen.getByText('Disarmed')).toBeInTheDocument();
    expect(container.querySelector('.armed')).toHaveClass('is-disarmed');
  });

  it('marks an armed aircraft unmistakably', () => {
    const { container } = render(
      <ArmedBanner live={live({ armed: 'armed' })} permission={ARMED} />,
    );
    expect(screen.getByText('Armed')).toBeInTheDocument();
    // The consequence is on hover; the refusal itself is on every write control.
    expect(container.querySelector('.armed')).toHaveAttribute('title', ARMED.reason);
    expect(container.querySelector('.armed')).toHaveClass('is-armed');
  });

  it('makes unknown look unknown, and never like disarmed', () => {
    // The one failure this app exists to avoid. A stale armed state is not a
    // disarmed aircraft: the board may have armed since the last frame, and a
    // grey that reads as "probably fine" is how someone writes to a live model.
    const { container } = render(
      <ArmedBanner
        live={live({ armed: 'unknown', stale: true, lastSeenMs: 3200 })}
        permission={STALE}
      />,
    );
    expect(screen.getByText('Armed state unknown')).toBeInTheDocument();
    expect(screen.queryByText('Disarmed')).not.toBeInTheDocument();
    expect(container.querySelector('.armed')).toHaveClass('is-unknown');
    expect(container.querySelector('.armed')).not.toHaveClass('is-disarmed');
    // And the reason states the bound and the arithmetic, not a vibe.
    expect(container.querySelector('.armed')?.getAttribute('title')).toMatch(/2000 ms/);
  });

  it('gives the reason a write was allowed, not only the reason it was not', () => {
    const { container } = render(<ArmedBanner live={live()} permission={ALLOWED} />);
    expect(container.querySelector('.armed')?.getAttribute('title')).toMatch(/read 40 ms ago/);
    expect(screen.getByRole('status')).toHaveAttribute('aria-label', `Disarmed. ${ALLOWED.reason}`);
  });
});

describe('the parameter table', () => {
  it('disables every write when the gate is shut, and says why on the control', async () => {
    const acts = actions();
    render(
      <ParametersPanel
        rows={[row({ edited: '1.000' })]}
        permission={ARMED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={acts}
      />,
    );
    // Visible lockout banner for touch/keyboard/bench operators, not hover-only.
    expect(screen.getByRole('status')).toHaveTextContent(`Writes are locked: ${ARMED.reason}`);
    // Send is refused for a staged row while armed, and the refusal is on the
    // button itself so it is found by hovering as well as by reading around.
    const send = screen.getByRole('button', { name: 'Send' });
    expect(send).toBeDisabled();
    expect(send).toHaveAttribute('title', ARMED.reason);
    expect(send).toHaveAccessibleDescription('roll_kp');
    expect(screen.getByRole('button', { name: /Send all staged/ })).toBeDisabled();

    // Clicking it or pressing Enter in the field must not reach the session.
    await userEvent.click(send);
    fireEvent.keyDown(screen.getByRole('textbox', { name: 'roll_kp, new value' }), { key: 'Enter' });
    expect(acts.write).not.toHaveBeenCalled();

    // Escape still discards the staged edit even while locked.
    fireEvent.keyDown(screen.getByRole('textbox', { name: 'roll_kp, new value' }), { key: 'Escape' });
    expect(acts.revert).toHaveBeenCalledWith(0);
  });

  it('ignores Enter and Escape on a clean row, and sends on Enter when staged and allowed', () => {
    const acts = actions();
    const { rerender } = render(
      <ParametersPanel
        rows={[row({ edited: null })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={acts}
      />,
    );
    const input = screen.getByRole('textbox', { name: 'roll_kp, new value' });
    fireEvent.keyDown(input, { key: 'Enter' });
    fireEvent.keyDown(input, { key: 'Escape' });
    expect(acts.write).not.toHaveBeenCalled();
    expect(acts.revert).not.toHaveBeenCalled();

    rerender(
      <ParametersPanel
        rows={[row({ edited: '0.500' })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={acts}
      />,
    );
    fireEvent.keyDown(screen.getByRole('textbox', { name: 'roll_kp, new value' }), { key: 'Enter' });
    expect(acts.write).toHaveBeenCalledWith(0);
  });

  it('allows a write when the gate is open', async () => {
    const acts = actions();
    render(
      <ParametersPanel
        rows={[row({ edited: '1.000' })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={acts}
      />,
    );
    await userEvent.click(screen.getByRole('button', { name: 'Send' }));
    expect(acts.write).toHaveBeenCalledWith(0);
  });

  it('keeps a staged row to two verbs so the write column cannot overflow', () => {
    // jsdom performs no layout, so "this header text is wider than its column"
    // is untestable here — clientWidth and scrollWidth are both zero. The
    // column widths are verified against the rendered page in the screenshot
    // pass instead. What *can* be pinned is the behaviour that keeps the
    // widest cell state small: a staged row offers exactly Discard and Send,
    // never Read beside them, because three verbs side by side measured 175px
    // and overflowed the column. Read returns once the value is sent or
    // discarded.
    const acts = actions();
    render(
      <ParametersPanel
        rows={[row({ edited: '1.000' })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={acts}
      />,
    );
    const cell = screen.getByRole('button', { name: 'Send' }).parentElement!;
    expect(within(cell).getAllByRole('button').map((button) => button.textContent)).toEqual([
      'Discard',
      'Send',
    ]);
    expect(within(cell).queryByRole('button', { name: 'Read' })).toBeNull();
  });

  it('offers Read and Reset on a clean row, and stops at two', () => {
    // This assertion read `['Read']` alone until milestone 4, and it was right
    // then: the reset had no wire call behind it. It is the same rule as the
    // staged row's — the write column holds at two verbs — so it stays a list
    // equality rather than a "contains", and a third control added here will
    // fail it exactly as it was meant to.
    const acts = actions();
    render(
      <ParametersPanel
        rows={[row()]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={acts}
      />,
    );
    const cell = screen.getByRole('button', { name: 'Read' }).parentElement!;
    expect(within(cell).getAllByRole('button').map((button) => button.textContent)).toEqual([
      'Read',
      'Reset',
    ]);
  });

  it('disables Reset, with the reason on it, on a board that predates param default', () => {
    // The reset is a capability, not a control the app assumes. A board whose
    // HELLO carried no PARAM_DEFAULT bit falls through to the firmware's
    // unknown-command case, so the button must be present-but-refused with the
    // sentence that says why — the alternative, hiding it, leaves a person
    // wondering whether their firmware is old or their click missed.
    const acts = actions();
    const reason = 'this board does not answer `param default`';
    render(
      <ParametersPanel
        rows={[row()]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={reason}
        actions={acts}
      />,
    );
    const button = screen.getByRole('button', { name: 'Reset' });
    expect(button).toBeDisabled();
    expect(button).toHaveAttribute('title', reason);
    const all = screen.getByRole('button', { name: /Reset all to build defaults/ });
    expect(all).toBeDisabled();
    expect(all).toHaveAttribute('title', reason);
  });

  it('sends the row index for one row, and null for the whole table', () => {
    // The two are different requests on the wire — mode 1 with an index, mode 2
    // with none — and the toolbar button must not send row 0 by accident.
    const acts = actions();
    render(
      <ParametersPanel
        rows={[row(), row({ index: 1 })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={acts}
      />,
    );
    return userEvent
      .click(screen.getAllByRole('button', { name: 'Reset' })[1]!)
      .then(() => {
        expect(acts.reset).toHaveBeenCalledWith(1);
        return userEvent.click(screen.getByRole('button', { name: /Reset all to build defaults/ }));
      })
      .then(() => {
        expect(acts.reset).toHaveBeenLastCalledWith(null);
      });
  });

  it('separates requested from echoed from applied, in words', () => {
    render(
      <ParametersPanel
        rows={[
          row({
            write: {
              requested: '1.250',
              echoed: true,
              // The common case: the board took the value, and whether its
              // configuration was rebuilt for it is not something the reply
              // carries.
              applied: null,
              status: 0,
              message: '',
              atMs: 0,
              notAppliedBecause:
                'the board put it in its parameter table, which is all this reply can confirm.',
            },
          }),
        ]}
        permission={ALLOWED}
        unsaved={1}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText('requested')).toBeInTheDocument();
    expect(screen.getByText('1.250')).toBeInTheDocument();
    expect(screen.getByText(/the board put it in its table/)).toBeInTheDocument();
    // The sentence that stops "ok" from being read as "done" — and that does
    // not go the other way either. `null` is not "no".
    expect(screen.getByText('applied')).toBeInTheDocument();
    expect(screen.getByText('not established')).toBeInTheDocument();
    expect(screen.queryByText(/^no —/)).not.toBeInTheDocument();
  });

  it('says "no" for applied only when the write did not land', () => {
    render(
      <ParametersPanel
        rows={[
          row({
            write: {
              requested: '99',
              echoed: false,
              // Knowable, unlike the accepted case: the table did not take the
              // value, so nothing rebuilt from it.
              applied: false,
              status: 4,
              message: 'airframe must be 0..6',
              atMs: 0,
              notAppliedBecause: 'the board refused it',
            },
          }),
        ]}
        permission={ALLOWED}
        unsaved={1}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText('no — the board refused it')).toBeInTheDocument();
    expect(screen.queryByText('not established')).not.toBeInTheDocument();
  });

  it('shows a range when both bounds arrived, and only then', () => {
    render(
      <ParametersPanel
        rows={[row({ meta: meta({ decimals: 3, min: '0.000', max: '3.000' }) })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText('0.000 … 3.000')).toBeInTheDocument();
    expect(screen.queryByText(/no range stated/)).not.toBeInTheDocument();
  });

  it('shows no range rather than a guessed one when a bound will not evaluate', () => {
    // The board spelled both bounds — this is not a missing-metadata case — and
    // one of them is text this parser will not turn into a number. The row says
    // so and quotes what the board actually sent, because "no range" alone reads
    // as "any value".
    render(
      <ParametersPanel
        rows={[row({ meta: meta({ type: 1, typeName: 'u32', decimals: 0, min: '0', max: 'auto' }) })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText(/no range stated/)).toBeInTheDocument();
    expect(screen.getByText(/will not evaluate/)).toBeInTheDocument();
    expect(screen.getByText(/max “auto”/)).toBeInTheDocument();
  });

  it('says a text parameter is bounded by length, not by a range', () => {
    // `maxLen` is set, so the row has a bound the board did state — it is just
    // not a numeric one. Rendering it as "no range" would hide a real limit.
    render(
      <ParametersPanel
        rows={[row({ meta: meta({ type: 2, typeName: 'text', min: '', max: '', maxLen: 16 }) })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText(/bounded by 16 characters/)).toBeInTheDocument();
  });

  it('shows that a board it has no metadata for gets no invented help', () => {
    render(
      <ParametersPanel
        rows={[
          row({
            meta: null,
            metaUnavailable: 'this board answered `param info` with 0x7f, so it predates it',
          }),
        ]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText('no description')).toBeInTheDocument();
    expect(screen.getByText(/not described by the board/i)).toBeInTheDocument();
    // And the reason is the board's own, not this app's guess at one.
    expect(screen.getByText(/predates it/)).toBeInTheDocument();
  });

  it('distinguishes "the board did not describe it" from "the help has not arrived"', () => {
    // Both render an empty help cell, and they are different facts: one is a
    // board that never sent a description, the other is a row whose sentence is
    // still on its way. Collapsing them would call a slow walk a missing one.
    const { unmount } = render(
      <ParametersPanel
        rows={[row({ meta: null })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText('no description')).toBeInTheDocument();
    expect(screen.queryByText('help not read')).not.toBeInTheDocument();
    unmount();

    render(
      <ParametersPanel
        rows={[row({ meta: meta({ help: null }) })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    // Described, so the row is not "no description" — only its prose is pending.
    expect(screen.getByText('help not read')).toBeInTheDocument();
    expect(screen.queryByText('no description')).not.toBeInTheDocument();
  });

  it('shows a described row with no bounds as described, not as missing metadata', () => {
    // The board answered for this row and stated no numeric bound. That is not
    // the same as a board that never answered, and the heading says which.
    render(
      <ParametersPanel
        rows={[row({ meta: meta({ min: '', max: '' }) })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(screen.getByText('no range stated')).toBeInTheDocument();
    expect(screen.getByText(/stated no numeric bound for it/)).toBeInTheDocument();
    expect(screen.queryByText('no description')).not.toBeInTheDocument();
    expect(screen.queryByText(/not described by the board/i)).not.toBeInTheDocument();
  });
});

describe('the limitations list', () => {
  it('shows the normal write-safety rule as a note when the write gate is open', () => {
    const items = Object.values(ALL_LIMITATIONS).filter((item) => item.id === 'armed-state-gates-writes');
    const { container, rerender } = render(<Limitations items={items} permission={ALLOWED} />);
    expect(container.querySelector('.bp5-intent-danger')).toBeNull();
    expect(screen.getByText(/writes need a disarmed aircraft/)).toBeInTheDocument();
    rerender(<Limitations items={items} permission={ARMED} />);
    expect(container.querySelector('.bp5-intent-danger')).toBeInTheDocument();
  });

  it('states every claim with the file it came from', () => {
    const items = Object.values(ALL_LIMITATIONS) as readonly Limitation[];
    render(<Limitations items={items} />);
    for (const item of items) {
      // `getAllBy`, not `getBy`: two entries share an id and a summary and
      // differ only in the detail — the "it says no" and the "it cannot say"
      // wordings of the same limitation. Rendering both at once is not a bug,
      // it is this test exercising every wording there is.
      expect(screen.getAllByText(item.summary).length, item.detail).toBeGreaterThan(0);
      expect(screen.getAllByText(item.detail).length, item.detail).toBe(1);
    }
    // Every cited file is a real source path, not a gesture at one.
    const text = document.body.textContent ?? '';
    expect(text).toMatch(/ak_proto\.c/);
  });

  it('says so plainly when there is nothing to report', () => {
    render(<Limitations items={[]} />);
    expect(screen.getByText(/No limitations recorded/)).toBeInTheDocument();
  });
});

describe('diagnostics', () => {
  it('counts refused frames separately from received ones', () => {
    const snapshot = { counts: { frames: 41, writes: 3, telemetry: 12, issues: 2 } } as SessionSnapshot;
    render(<DiagnosticsPanel snapshot={snapshot} events={[]} />);
    expect(screen.getByText('41')).toBeInTheDocument();
    expect(screen.getByText('pushed')).toBeInTheDocument();
    expect(screen.getByText('2')).toBeInTheDocument();
  });
});

describe('the rail', () => {
  it('leaves an unbackable tab out of the rail and lists it, with the reason, under Identity', async () => {
    // A board that answers `hello` without a capability word: every tab that
    // needs one must say *that*, not "unavailable" and not nothing at all.
    const snapshot = {
      phase: 'ready',
      identity: { product: 'aerialkit-f405', protocolVersion: 1, parameterCount: 92,
        changedSinceSaved: '0', features: null, configHash: null, isDemo: false },
      parameters: [], unsaved: 0,
      permission: ALLOWED, limitations: [], events: [], readError: null, readProgress: null,
      openedAtMs: null, telemetry: { agreedHz: null, received: 0, lastFrameMs: null },
      live: live(),
      rc: { state: null, error: null, atMs: null, watching: false, polls: 0, failed: 0 },
      sensors: { answers: {}, error: null, atMs: null, watching: false, rounds: 0, failed: 0 },
      outputs: {
        list: null, error: null, atMs: null, listing: false,
        test: null, holding: null, untilMs: null, testError: null,
      },
      transport: { label: 'demo', detail: 'in this page' },
      counts: { frames: 0, telemetry: 0, issues: 0, writes: 0 },
    } as unknown as SessionSnapshot;

    render(
      <TabRail
        snapshot={snapshot}
        actions={actions()}
        busy={false}
        streamHz={10}
        setStreamHz={() => {}}
        onStream={() => {}}
        nowMs={0}
        onRefresh={() => {}}
        onSave={() => {}}
        onWatchRc={() => {}}
        onReadRc={() => {}}
        onWatchSensors={() => {}}
        onReadSensors={() => {}}
        onWatchMotors={() => {}}
        onReadMotors={() => {}}
        onWatchAttitude={() => {}}
        onReadPreflight={() => {}}
        onCalibrate={() => {}}
        onAbortCalibration={() => {}}
        onReadCalibration={() => {}}
        onWatchCalibration={() => {}}
        onReadMission={() => {}}
        onMission={() => {}}
        onRefreshOutputs={() => {}}
        onOutputTest={() => {}}
        onStopOutputs={() => {}}
        onSelectLog={() => {}}
        onRefreshLogCount={() => {}}
        onReadLog={() => {}}
        onStreamLog={() => {}}
        onStopLog={() => {}}
      />,
    );

    // The written tabs are openable; the ones with no view at all are present
    // and disabled. Mission used to be the last of the latter, and it is not any
    // more — see below.
    expect(screen.getByRole('button', { name: 'Live' })).toBeEnabled();
    expect(screen.getByRole('button', { name: 'Attitude' })).toBeEnabled();
    expect(screen.getByRole('button', { name: 'Motors & Servos' })).toBeEnabled();

    // Receiver, Sensors, Motors, Preflight and Mission are written and open for
    // a board with no capability word at all. The board is still asked - a
    // firmware that predates the word answers `rc channels`, `sensor info`,
    // `output info`, `preflight` and `mission` with 0x7F - and each panel says
    // so in the board's own terms rather than this rail guessing on its behalf.
    // A tab with no view behind it is left out of the rail, and listed with its
    // reason on the Identity section.
    expect(screen.getByRole('button', { name: 'Receiver' })).toBeEnabled();
    expect(screen.getByRole('button', { name: 'Sensors' })).toBeEnabled();
    expect(screen.getByRole('button', { name: /^Preflight/ })).toBeEnabled();
    expect(screen.getByRole('button', { name: /^Mission/ })).toBeEnabled();
  });
});

describe('the whole page, against the demo board', () => {
  it('connects, reads the table, and shows a real parameter with the demo badge', async () => {
    const user = userEvent.setup();
    render(<App />);

    // Nothing is open until someone clicks. This app never claims a device
    // because a page loaded.
    expect(screen.getByRole('button', { name: 'Open demo' })).toBeInTheDocument();

    await user.click(screen.getByRole('button', { name: 'Open demo' }));

    // The demo board answers to a name the capture did not record, so the page
    // gets the badge without any view having to decide it is a demo.
    expect(await screen.findByText('Demo', {}, { timeout: 30_000 })).toBeInTheDocument();
    expect(screen.getByText('aerialkit-demo')).toBeInTheDocument();

    // A real parameter, from the firmware's own table, read over the protocol.
    // Behind the Parameters tab now — the rail opened on Live, which is the
    // first question a person has, and the table is the second.
    await user.click(screen.getByRole('button', { name: /^Parameters/ }));
    expect(await screen.findByText('rate_kp_roll', {}, { timeout: 30_000 })).toBeInTheDocument();

    // And the page states what it cannot establish, unprompted — the limitation
    // strip is on screen for every connection, not tucked behind a disclosure.
    //
    // These two sentences used to be the F4 finding: "a write reaches the
    // parameter table, not the running aircraft" and "ak_proto.c:211-247 has no
    // equivalent". Both were false — the protocol does fire the post-change
    // callback — and this test was pinning them to the screen.
    //
    // Now the demo board reports APPLIES_ON_WRITE, so the first of those
    // sentences has no business on the screen at all: the board has answered
    // the question and the answer is yes. Pinning its *absence* is the stronger
    // assertion, and it is the one this milestone is for.
    expect(screen.getByText('aerialkit-demo')).toBeInTheDocument();
    expect(
      screen.queryByText(
        'the board confirms the value is in its table, not that the aircraft rebuilt for it',
      ),
    ).toBeNull();
    // And the second of the pair, which milestone 4 retired. This used to be a
    // `getByText` pinning the armed-set note to the screen, and it was right to
    // while the firmware left GATES_ON_ARMED clear — a set really was unchecked
    // against the flight state. The firmware consults `ak_proto_io_t.writable`
    // on every write route now, so the demo board reports the bit and the app
    // has nothing left to warn about. Flipping this assertion to its absence is
    // the assertion; a test that simply deleted it would have thrown away the
    // record that the note was once owed.
    expect(
      screen.queryByText(
        /the board would take a parameter value while armed; this app will not send one/,
      ),
    ).toBeNull();
  }, 60_000);

  it('re-reads the table without growing it, on a board whose groups repeat', async () => {
    // The board's own `group` bytes are not monotonic. This build's run
    // 1, 1, … 1, 3, 1, 2, 2, … 4, 12, 8, 8, 8, 5, 4, 4, 4, 4, so three of the
    // seven groups — 1, 3 and 4 — each begin a second chapter somewhere further
    // down the table. `groupRows` used to key a chapter by its group number
    // alone, which made two siblings share a React key. React cannot tell two
    // children with one key apart, and what it does instead is keep the
    // previous render's rows alongside the new ones.
    //
    // Measured with the old key, on this page: the table went 43 tbody rows to
    // 61 to 79 to 97 — 18 rows and 3 chapters more on every re-read, three being
    // exactly the number of groups the table revisits. Production React strips
    // the duplicate-key warning, so nothing said a word about it.
    //
    // Why this test is at the page level and not on `ParametersPanel`: a
    // synthetic three-row table with groups 1, 3, 1 does **not** reproduce it —
    // that test passed against the broken key. The failure needs the whole
    // table's shape, so the fixture is the real one, read through the same
    // transport a person uses.
    const user = userEvent.setup();
    render(<App />);
    await user.click(screen.getByRole('button', { name: 'Open demo' }));
    await screen.findByText('Demo', {}, { timeout: 30_000 });
    await user.click(screen.getByRole('button', { name: /^Parameters/ }));
    await screen.findByText('rate_kp_roll', {}, { timeout: 30_000 });

    // What the table is supposed to draw, from the source of the demo board's
    // own table rather than from a number written down here.
    const expected = demoParameters().length;
    const drawn = () => {
      const tbody = document.querySelector('tbody');
      return {
        rows: tbody?.querySelectorAll('tr:not(.group)').length ?? -1,
        inputs: tbody?.querySelectorAll('input').length ?? -1,
      };
    };

    await waitFor(() => expect(drawn()).toEqual({ rows: expected, inputs: expected }), { timeout: 30_000 });

    // Two re-reads, because the bug compounded: the second is worse than the
    // first, and one would not distinguish "grew" from "drew one extra". The
    // wait is on the count rather than on a name, because under the bug the name
    // is the thing that appears twice and a `findByText` fails on the duplicate
    // before the count is ever reported — which hides the number that says what
    // went wrong.
    for (let round = 0; round < 2; round += 1) {
      await user.click(screen.getByRole('button', { name: 'Re-read table' }));
      await waitFor(() => expect(drawn()).toEqual({ rows: expected, inputs: expected }), { timeout: 30_000 });
    }

    // And the row on screen is the table that was just read, not a leftover.
    // The value shown here is the demo table's, and it is shown once: under the
    // old key the older copy stayed in the DOM next to the new one.
    const shown = [...document.querySelectorAll('tbody tr:not(.group)')].filter((tr) =>
      tr.textContent?.includes('rate_kp_roll'),
    );
    expect(shown).toHaveLength(1);
  }, 120_000);

  it('offers Web Serial as unavailable rather than hiding it, when the browser has none', async () => {
    render(<App />);
    const picker = screen.getByRole('combobox', { name: 'Connection' });
    const serial = within(picker).getByRole('option', { name: /USB serial/ });
    // jsdom has no navigator.serial, which is every browser without Web Serial.
    expect(serial).toBeDisabled();
    expect(serial.textContent).toContain('not available in this browser');
  });
});

describe('the page for a foreign board', () => {
  it('shows what the board is, and offers exactly the writes that exist', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();
    render(<ForeignWorkspace board={board} />);

    // What it is, from the board's own answer.
    expect(screen.getByText('BTFL')).toBeInTheDocument();
    // Twice: once as a fact and once in the trace, which is what a trace is for.
    expect(screen.getAllByText(/AERIALKIT-SIM \(STM32F405\)/).length).toBeGreaterThan(0);

    // The armed state, from the status frame, with the same three states as
    // our own page — a board whose arming state is unknown must look unknown
    // here too.
    expect(screen.getByText('Disarmed')).toBeInTheDocument();

    // The limitations. **'Read-only.' is gone from this list and its absence is
    // the record**: this page writes now, so the sentence that said it did not
    // would be a lie in the one place a person goes to find out what is safe.
    expect(screen.queryByText(/Read-only\./)).toBeNull();
    expect(screen.getByText(/no "list the settings" command/)).toBeInTheDocument();
    expect(screen.getByText(/Nothing here has been run against a physical board/)).toBeInTheDocument();

    // **The control set, asserted rather than described.** This test used to
    // require that no button on the page wrote, saved, flashed or streamed
    // anything, and that the only button was 'Read'. That was the read-only
    // guarantee at the level a test can check it. The guarantee is deliberately
    // given up, so what replaces it is not a weaker promise but a narrower and
    // more checkable one: the writing controls are named, and the ones that
    // must never exist are still asserted absent.
    const labels = screen.getAllByRole('button').map((button) => button.textContent);
    expect(labels).toEqual(['Read', 'Save to flash']);
    for (const forbidden of [/arm/i, /disarm/i, /motor/i, /stream/i, /flash firmware/i]) {
      expect(screen.queryByRole('button', { name: forbidden })).toBeNull();
    }

    // A write button only exists once a setting has been read, and the save is
    // not offered until something has been written — nothing to persist is not
    // the same as a saved board.
    expect(screen.queryByRole('button', { name: 'Write' })).toBeNull();
    expect(screen.getByRole('button', { name: 'Save to flash' })).toBeDisabled();
  });

  it('refuses every write while the board says it is armed', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();
    await board.lookup('failsafe_throttle');
    transport.arm();
    await board.poll();
    render(<ForeignWorkspace board={board} />);

    expect(screen.getByText('Armed')).toBeInTheDocument();
    expect(screen.getByText(/Writes are refused while the aircraft is armed/)).toBeInTheDocument();

    // The write field is still drawn — a row that vanished would leave a person
    // wondering whether the setting had gone — and it cannot be pressed.
    const field = screen.getByLabelText('new value for failsafe_throttle');
    fireEvent.change(field, { target: { value: '1200' } });
    expect(screen.getByRole('button', { name: 'Write' })).toBeDisabled();
    expect(screen.getByRole('button', { name: 'Save to flash' })).toBeDisabled();
  });

  it('reports a write as the board agreeing, and never on this app’s say-so', async () => {
    const transport = new FixtureTransport();
    const board = new MspBoard(transport);
    await board.open();
    await board.lookup('failsafe_throttle');
    render(<ForeignWorkspace board={board} />);

    fireEvent.change(screen.getByLabelText('new value for failsafe_throttle'), {
      target: { value: '1200' },
    });
    await act(async () => {
      fireEvent.click(screen.getByRole('button', { name: 'Write' }));
    });

    // The board's own echo, named as a change from what it held. Not "sent",
    // not "written" — the sentence is about the board's answer.
    await waitFor(() => {
      expect(screen.getByText(/the board agreed: 1050 → 1200/)).toBeInTheDocument();
    });
    // And only now is persisting offered.
    expect(screen.getByRole('button', { name: 'Save to flash' })).toBeEnabled();
  });
});

describe('the page for a vehicle that is not ours', () => {
  async function vehiclePage(
    paint: (vehicle: MavFixtureVehicle) => void,
  ): Promise<{ board: MavBoard; transport: MavFixtureTransport }> {
    const transport = new MavFixtureTransport();
    const vehicle = transport.vehicle;
    const board = new MavBoard(transport, { linkAlreadyOpen: true });
    vehicle.sayArmed(true);
    paint(vehicle);
    await board.open();
    await Promise.resolve();
    return { board, transport };
  }

  it('shows what the vehicle said, and offers it no way to be flown', async () => {
    const { board } = await vehiclePage((vehicle) => {
      vehicle.say('ATTITUDE');
      vehicle.say('GLOBAL_POSITION_INT');
      vehicle.say('SYS_STATUS');
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.5, type: 9 }];
    });
    await board.readParameters(2000);
    render(<MavWorkspace board={board} />);

    // What it is, from the vehicle's own heartbeat.
    expect(screen.getAllByText('ArduPilot').length).toBeGreaterThan(0);
    expect(screen.getAllByText('quadrotor').length).toBeGreaterThan(0);
    // Armed, and drawn armed — the same three states as our own page.
    expect(screen.getByText('Armed')).toBeInTheDocument();
    expect(screen.getByText(/^from a heartbeat/)).toBeInTheDocument();

    // The parameter table, read rather than guessed at.
    expect(screen.getByText('RATE_RLL_P')).toBeInTheDocument();

    // The limitations, including the one that matters most on this protocol.
    //
    // **'Read-only.' is gone from this list and its absence is the record**,
    // for the same reason and in the same way as the MSP page above: milestone
    // 13 gave this family one write, so the sentence that said it had none
    // would be a lie in the one place a person goes to find out what is safe.
    // The replacement sentence is the more careful claim — that the armed gate
    // is this app's own and not the vehicle's, which is what the pinned
    // ArduPilot and PX4 sources actually say.
    expect(screen.queryByText(/^Read-only\./)).toBeNull();
    expect(screen.getByText(/sends exactly three messages/)).toBeInTheDocument();
    expect(screen.getByText(/gated by this app and not by the vehicle/)).toBeInTheDocument();

    // **The control set, asserted rather than described**, exactly as on the
    // MSP page above. This test used to require that no button on the page
    // wrote a parameter, and that the only write was a stream rate. Milestone
    // 13 gives it one more, so what replaces the old rule is the narrower and
    // more checkable one: the writing controls are named, and the ones that
    // must never exist are still asserted absent.
    for (const label of [/arm/i, /^disarm/i, /takeoff/i, /mission/i, /^set /i, /mode/i, /save/i, /erase/i]) {
      expect(screen.queryByRole('button', { name: label })).toBeNull();
    }
    expect(screen.getByRole('button', { name: 'Write' })).toBeInTheDocument();
    expect(screen.getByText(/Changes only how often the vehicle reports/)).toBeInTheDocument();
  });

  it('says a heading the vehicle does not have, instead of drawing north', async () => {
    const { board } = await vehiclePage((vehicle) => {
      // `0xffff` in GLOBAL_POSITION_INT's `hdg` field: no heading known.
      vehicle.say('GLOBAL_POSITION_INT', { hdg: 0xffff });
    });
    render(<MavWorkspace board={board} />);

    expect(screen.getByText('the vehicle did not say')).toBeInTheDocument();
    // 0° would be a confident lie about which way the aircraft is pointing.
    expect(screen.queryByText('0°')).toBeNull();
  });

  it('counts a message it cannot read rather than showing a blank row', async () => {
    const { board } = await vehiclePage((vehicle) => {
      vehicle.say('COMMAND_ACK');
      const mangled = Uint8Array.from(vehicle.lastSaid!);
      mangled[7] = 248;
      vehicle.sayBytes(mangled);
    });
    render(<MavWorkspace board={board} />);

    expect(screen.getByText('message 248')).toBeInTheDocument();
    expect(screen.getByText(/no definition in this app/)).toBeInTheDocument();
  });

  // The two UI properties of the parameter write. The session has its own tests
  // for the gate and the comparison; these are for the *wiring* — a session
  // that gates correctly and a page that ignores the gate is a live control on
  // an armed vehicle, and `tools/browser-check.mjs` cannot catch it on a
  // machine with no pymavlink oracle, which is every machine in CI.
  it('disables every parameter write while the vehicle is armed, and says why', async () => {
    const { board } = await vehiclePage((vehicle) => {
      vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.5, type: 9 }];
    });
    await board.readParameters(2000);
    render(<MavWorkspace board={board} />);

    // `vehiclePage` arms the vehicle, so the gate is shut on arrival and the
    // row is still drawn — a control that vanished would leave a person
    // wondering whether the page had lost the parameter.
    expect(screen.getByText('RATE_RLL_P')).toBeInTheDocument();
    const button = screen.getByRole('button', { name: 'Write' });
    expect(button).toBeDisabled();
    expect(button).toHaveAttribute('title', 'the vehicle is armed');
  });

  it('draws a sent write as unresolved, which is not the same as written', async () => {
    const transport = new MavFixtureTransport();
    const vehicle = transport.vehicle;
    vehicle.parameters = [{ id: 'RATE_RLL_P', value: 0.5, type: 9 }];
    // The peer that answers a `PARAM_SET` with nothing at all — the shape of a
    // vehicle on a link that dropped the frame, and the only way to reach this
    // sentence. `mavlink_fake_vehicle.py` is deliberately silent for the same
    // reason, which is what makes this reachable in a browser too.
    vehicle.answersParamSet = false;
    vehicle.sayArmed(false);
    const board = new MavBoard(transport, { linkAlreadyOpen: true });
    await board.open();
    await board.readParameters(2000);
    render(<MavWorkspace board={board} />);

    // Inside `act`, because the write patches the snapshot twice — once on send
    // and once when the link answers, or does not — and both are renders.
    await act(async () => {
      await board.writeParameter('RATE_RLL_P', 0.75, 40);
    });

    await waitFor(() => {
      expect(screen.getByText(/the vehicle has not answered yet/)).toBeInTheDocument();
    });
    // And never the words that would claim it worked.
    expect(screen.queryByText(/the vehicle agreed/)).toBeNull();
  });
});

/**
 * The one control in this app that makes an aircraft move.
 *
 * Everything asserted below is a property that, if it broke, would leave a
 * person holding a button that is no longer doing what the button says — so
 * these are not tests that the panel renders. They are tests that the panel
 * cannot be *pressed* into a state the board has not agreed to: the level it
 * sends, the row it names, the gate it respects, and the fact that a release
 * anywhere ends the hold.
 */
describe('the hold-to-run output test', () => {
  const board = (): OutputList => ({
    status: OutputInfoStatus.OK,
    count: 2,
    motors: 1,
    servos: 1,
    capPct: OUTPUT_TEST_MAX_PCT,
    outputs: [
      { kind: OutputKind.MOTOR, kindName: 'motor', index: 0, reversed: false, trimUs: null, travelUs: null },
      { kind: OutputKind.SERVO, kindName: 'servo', index: 1, reversed: true, trimUs: -25, travelUs: 480 },
    ],
  });

  const view = (over: Partial<OutputView> = {}): OutputView => ({
    list: board(),
    error: null,
    atMs: 1,
    listing: false,
    test: null,
    holding: null,
    untilMs: null,
    testError: null,
    ...over,
  });

  function draw(over: Partial<OutputView> = {}, props: Partial<Parameters<typeof OutputTestPanel>[0]> = {}) {
    const onTest = vi.fn();
    const onStop = vi.fn();
    const onRefresh = vi.fn();
    render(
      <OutputTestPanel
        outputs={view(over)}
        busy={false}
        reason={null}
        disarmed
        onRefresh={onRefresh}
        onTest={onTest}
        onStop={onStop}
        {...props}
      />,
    );
    return { onTest, onStop, onRefresh };
  }

  const holdButtons = () => screen.getAllByRole('button', { name: 'Hold to run' });

  it('sends a hold naming the row under the pointer and the level in the field', async () => {
    const { onTest } = draw();
    const user = userEvent.setup();
    await user.clear(screen.getByLabelText('level'));
    await user.type(screen.getByLabelText('level'), '8');

    fireEvent.pointerDown(holdButtons()[0]!);

    expect(onTest).toHaveBeenCalledTimes(1);
    // Motor 0 is the first row and the *board's* motor 0, which is not this
    // list's index 0 — the servo on the second row carries index 1 of its own
    // kind. A panel that sent its row number would name a different pad.
    expect(onTest).toHaveBeenCalledWith({
      op: OutputTestOp.HOLD,
      kind: OutputKind.MOTOR,
      index: 0,
      levelPct: 8,
    });
  });

  it('stops on a release anywhere, not only over the button', async () => {
    const { onStop } = draw();
    fireEvent.pointerDown(holdButtons()[0]!);
    expect(onStop).not.toHaveBeenCalled();

    // The pointer came up over the page, not over the button. A handler on the
    // button alone would leave this hold running with nothing left to release.
    fireEvent.pointerUp(window);
    expect(onStop).toHaveBeenCalledTimes(1);
  });

  it('stops when the browser takes the touch for a scroll', () => {
    const { onStop } = draw();
    fireEvent.pointerDown(holdButtons()[0]!);
    fireEvent.pointerCancel(window);
    expect(onStop).toHaveBeenCalledTimes(1);
  });

  it('stops when the window loses focus, because a pointerup may never arrive', () => {
    const { onStop } = draw();
    fireEvent.pointerDown(holdButtons()[0]!);
    fireEvent.blur(window);
    expect(onStop).toHaveBeenCalledTimes(1);
  });

  it('clamps the level to the firmware ceiling before it is ever sent', async () => {
    const { onTest } = draw();
    const user = userEvent.setup();
    await user.clear(screen.getByLabelText('level'));
    await user.type(screen.getByLabelText('level'), '200');

    fireEvent.pointerDown(holdButtons()[0]!);

    // The board would clamp this too — and would say so in its reply — but a
    // request naming 200 is a request this page should not have made.
    expect(onTest).toHaveBeenCalledWith(expect.objectContaining({ levelPct: OUTPUT_TEST_MAX_PCT }));
    expect(screen.getByLabelText('level')).toHaveValue(OUTPUT_TEST_MAX_PCT);
  });

  it('leaves the buttons shut while the aircraft is armed, or when its state is unknown', () => {
    draw({}, { disarmed: false });
    for (const button of holdButtons()) expect(button).toBeDisabled();
    expect(screen.queryByText(/release to stop/)).toBeNull();
  });

  it('leaves them shut, with the board’s own sentence, when the opcodes are not answered', () => {
    draw({ list: null }, { reason: 'this board does not answer `output info`' });
    expect(screen.getByText(/does not answer `output info`/)).toBeInTheDocument();
    expect(screen.queryByRole('button', { name: 'Hold to run' })).toBeNull();
    // Not merely disabled: the read is refused too, because the board that
    // cannot describe its outputs must not be asked to.
    expect(screen.getByRole('button', { name: 'Read the outputs' })).toBeDisabled();
  });

  it('draws a refused hold as the board’s policy, not as a failure', () => {
    draw({
      test: { status: OutputTestStatus.ARMED, op: OutputTestOp.HOLD, opName: 'hold', kind: OutputKind.MOTOR, index: 0, levelPct: 0, remainingMs: 0, statusText: 'refused: the aircraft is armed', kindName: 'motor' },
    });
    expect(screen.getByText('refused: the aircraft is armed')).toBeInTheDocument();
    // And it says the thing a person actually needs to know after a refusal.
    expect(screen.getByText(/nothing was started, and nothing that was already running was left running/)).toBeInTheDocument();
  });

  it('draws a running hold with the pad it names and the window the board stated', () => {
    draw({
      test: { status: OutputTestStatus.OK, op: OutputTestOp.HOLD, opName: 'hold', kind: OutputKind.MOTOR, index: 0, levelPct: 5, remainingMs: 500, statusText: 'holding', kindName: 'motor' },
      holding: { kind: OutputKind.MOTOR, index: 0 },
      untilMs: 1_300,
    });
    expect(screen.getByText(/driving motor 1 at 5%/)).toBeInTheDocument();
    // The board's own window, not a countdown. This panel printed one once and
    // it was wrong: it counted `untilMs` down against the page's once-a-second
    // clock, so the browser check read "another 1313 ms" about a 500 ms window.
    // A hold under a finger that is still down does not stop at all, and a
    // number ticking towards a stop that will not come is worse than no number.
    expect(
      screen.getByText(new RegExp(`stops it ${OUTPUT_TEST_MAX_MS} ms after the last request`)),
    ).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Running — release to stop' })).toBeInTheDocument();
  });

  it('never draws NONE as an empty aircraft', () => {
    draw({
      list: { status: OutputInfoStatus.NONE, count: 0, motors: 0, servos: 0, capPct: OUTPUT_TEST_MAX_PCT, outputs: [] },
    });
    // No table, because a table with no rows is a claim about the aircraft.
    expect(screen.queryByRole('button', { name: 'Hold to run' })).toBeNull();
    expect(screen.getByText(/no output list/)).toBeInTheDocument();
  });

  it('draws a servo with no linkage as unknown rather than as centre', () => {
    draw({
      list: {
        ...board(),
        count: 1,
        motors: 1,
        servos: 0,
        outputs: [{ kind: OutputKind.MOTOR, kindName: 'motor', index: 0, reversed: false, trimUs: null, travelUs: null }],
      },
    });
    // A motor has no centre and no travel. `0 µs` would be a reading.
    expect(screen.getAllByText('—')).toHaveLength(3);
  });

  it('renews the hold while the pointer is down, because the board ends one it has not heard about again', () => {
    // **Without this the control is one window long and then lies.** The board
    // stops driving an output `OUTPUT_TEST_MAX_MS` after the last request
    // naming it, so a single press would spin a pad for 500 ms and leave the
    // button reading "Running — release to stop" over an output the board had
    // already let go. This is the assertion that fails if renewal is removed:
    // the press sends one frame and nothing after it.
    vi.useFakeTimers();
    try {
      const { onTest, onStop } = draw();
      fireEvent.pointerDown(holdButtons()[0]!);
      expect(onTest).toHaveBeenCalledTimes(1);

      act(() => {
        vi.advanceTimersByTime(RENEW_MS * 3);
      });

      // The press, then one per period. Each names the same pad and the same
      // level: a renewal is the same hold continuing, not a new decision.
      expect(onTest).toHaveBeenCalledTimes(4);
      expect(onTest).toHaveBeenLastCalledWith({
        op: OutputTestOp.HOLD,
        kind: OutputKind.MOTOR,
        index: 0,
        levelPct: 5,
      });

      fireEvent.pointerUp(window);
      act(() => {
        vi.advanceTimersByTime(RENEW_MS * 3);
      });
      // And the hand being off stops it dead: no frame goes out after the
      // release, whatever the timer had left to run.
      expect(onTest).toHaveBeenCalledTimes(4);
      expect(onStop).toHaveBeenCalledTimes(1);
    } finally {
      vi.useRealTimers();
    }
  });

  it('renews inside the board’s window, with a margin for a slow link', () => {
    // The relationship rather than the numbers. A firmware that shortened its
    // hold window would otherwise turn renewal into a control that stutters -
    // and this test would still pass if only `RENEW_MS` were written down.
    expect(RENEW_MS).toBeLessThan(OUTPUT_TEST_MAX_MS);
    expect(RENEW_MS * 2).toBeLessThan(OUTPUT_TEST_MAX_MS);
  });

  it('does not re-level a hold that is already running', async () => {
    const { onTest } = draw();
    const user = userEvent.setup();
    await user.clear(screen.getByLabelText('level'));
    await user.type(screen.getByLabelText('level'), '5');
    fireEvent.pointerDown(holdButtons()[0]!);

    vi.useFakeTimers();
    try {
      // A second person, or the same one, moving the field while the pad is
      // being driven. The hold's level is what the board accepted; letting the
      // field re-level a running output would be this page changing something
      // nobody pressed for.
      fireEvent.change(screen.getByLabelText('level'), { target: { value: '12' } });
      act(() => {
        vi.advanceTimersByTime(RENEW_MS);
      });
      expect(onTest).toHaveBeenLastCalledWith(expect.objectContaining({ levelPct: 5 }));
    } finally {
      vi.useRealTimers();
    }
  });

  it('stops renewing when the board refuses one, rather than driving past a refusal', () => {
    // The board re-reads the arm gate on every frame it builds, so an aircraft
    // that arms mid-hold is a refusal on the next renewal. Continuing to send
    // would be this page driving a control the board has just refused, and the
    // hand is down on a button whose hold has ended.
    vi.useFakeTimers();
    try {
      const onTest = vi.fn();
      const onStop = vi.fn();
      const refused = {
        status: OutputTestStatus.ARMED,
        op: OutputTestOp.HOLD,
        opName: 'hold',
        kind: OutputKind.MOTOR,
        index: 0,
        levelPct: 0,
        remainingMs: 0,
        statusText: 'refused: the aircraft is armed',
        kindName: 'motor',
      };
      const props = {
        busy: false,
        reason: null,
        disarmed: true,
        onRefresh: vi.fn(),
        onTest,
        onStop,
      };
      const { rerender } = render(<OutputTestPanel outputs={view()} {...props} />);
      fireEvent.pointerDown(holdButtons()[0]!);
      expect(onTest).toHaveBeenCalledTimes(1);

      // The board's answer lands: not OK.
      rerender(<OutputTestPanel outputs={view({ test: refused })} {...props} />);
      act(() => {
        vi.advanceTimersByTime(RENEW_MS * 3);
      });

      expect(onTest).toHaveBeenCalledTimes(1);
      expect(screen.getByText('refused: the aircraft is armed')).toBeInTheDocument();
    } finally {
      vi.useRealTimers();
    }
  });
});

/**
 * The parameter-driven tabs, and the paragraph each one carries.
 *
 * These are the tabs that are only a *view* of the table `Parameters` already
 * draws, narrowed by the group byte the board sent. So the thing worth testing
 * is not that they render — it is the three sentences they must not confuse:
 * *this group is empty on this board*, *this board cannot describe its table*,
 * and *the table has not been read yet*. A screen that says the first when the
 * truth is the second has told someone their aircraft has no power parameters
 * when what it has is old firmware.
 */
describe('the parameter-driven tabs', () => {
  function snapshotOf(rows: ParameterRow[]): SessionSnapshot {
    return {
      phase: 'ready',
      identity: {
        product: 'aerialkit-f405',
        protocolVersion: 1,
        parameterCount: rows.length,
        changedSinceSaved: '0',
        features: null,
        configHash: null,
        isDemo: false,
      },
      parameters: rows,
      unsaved: 0,
      permission: ALLOWED,
      limitations: [],
      events: [],
      readError: null,
      readProgress: null,
      openedAtMs: null,
      telemetry: { agreedHz: null, received: 0, lastFrameMs: null },
      live: live(),
      rc: { state: null, error: null, atMs: null, watching: false, polls: 0, failed: 0 },
      sensors: { answers: {}, error: null, atMs: null, watching: false, rounds: 0, failed: 0 },
      outputs: {
        list: null,
        error: null,
        atMs: null,
        listing: false,
        test: null,
        holding: null,
        untilMs: null,
        testError: null,
      },
      transport: { label: 'demo', detail: 'in this page' },
      counts: { frames: 0, telemetry: 0, issues: 0, writes: 0 },
    } as unknown as SessionSnapshot;
  }

  /** One group tab's view, drawn on its own. The rail is tested elsewhere; what
   *  these are about is what the tab says once it is open. */
  function draw(id: string, rows: ParameterRow[]) {
    const tab = TABS.find((candidate) => candidate.id === id);
    if (tab === undefined) throw new Error(`there is no ${id} tab`);
    const props = {
      snapshot: snapshotOf(rows),
      actions: actions(),
      busy: false,
    } as unknown as Parameters<typeof tab.render>[0];
    return render(<>{tab.render(props)}</>);
  }

  it('draws its own group and nothing else', () => {
    draw('rates', [
      row({ index: 0, name: 'rate_kp_roll', meta: meta({ name: 'rate_kp_roll', group: 1 }) }),
      row({
        index: 1,
        name: 'vbat_ratio',
        meta: meta({ name: 'vbat_ratio', group: 7, groupName: 'power' }),
      }),
    ]);

    expect(screen.getByText('rate_kp_roll')).toBeInTheDocument();
    // The other group's row is not on this tab. It is still in Parameters —
    // this is a narrowing, not a second table.
    expect(screen.queryByText('vbat_ratio')).not.toBeInTheDocument();
    expect(screen.getByText(/1 of 2 parameters/)).toBeInTheDocument();
  });

  it('calls an empty group a reading about the board, not a gap in the app', () => {
    // Every row described, none of them in the group this tab is for. The
    // board has answered fully; it simply has no `power` parameters.
    const { container } = draw('power', [
      row({ index: 0, name: 'rate_kp_roll', meta: meta({ name: 'rate_kp_roll', group: 1 }) }),
    ]);

    const said = container.querySelector('p.muted')?.textContent ?? '';
    expect(said).toContain('This board has no');
    expect(said).toContain('power');
  });

  it('never says "no power parameters" about a board that cannot describe its table', () => {
    // The failure this test exists for. `meta: null` on every row is a board
    // that answers `param get` and not `param info` — and the honest sentence
    // is about the missing *metadata*, because nothing has said what the groups
    // are. Rendering "this board has no power parameters" here would be the app
    // inventing an aircraft fact out of its own blindness.
    const { container } = draw('power', [
      row({ index: 0, name: 'vbat_ratio', meta: null }),
      row({ index: 1, name: 'rate_kp_roll', meta: null }),
    ]);

    const said = container.querySelector('p.muted')?.textContent ?? '';
    expect(said).toContain('does not say which parameters');
    expect(said).not.toContain('This board has no');
  });

  it('says the table has not been read rather than that it is empty', () => {
    // Third answer, third sentence. No rows at all is not a board with no
    // parameters — it is a page that has not asked yet.
    const { container } = draw('failsafe', []);
    const said = container.querySelector('p.muted')?.textContent ?? '';
    expect(said).toContain('have not been read yet');
    expect(said).not.toContain('This board has no');
    expect(said).not.toContain('does not say which');
  });

  it('has a paragraph for every group tab, and no paragraph without a tab', () => {
    // The two lists are one list. A group tab whose blurb went missing would
    // open onto a table with no explanation; a blurb for a group with no tab
    // would be prose nothing renders, which reads exactly like a tab that
    // exists.
    const grouped = TABS.filter((tab) => tab.group !== undefined);
    const numbers = grouped.map((tab) => tab.group).sort((a, b) => (a ?? 0) - (b ?? 0));
    expect(numbers).toEqual([1, 2, 3, 5, 7, 8]);
    expect(Object.keys(BLURBS).map(Number).sort((a, b) => a - b)).toEqual(numbers);
  });

  it('keeps each description to one short line', () => {
    for (const [group, blurb] of Object.entries(BLURBS)) {
      expect(blurb.length, `group ${group}`).toBeLessThanOrEqual(90);
    }
  });
});

describe('the airframe row note', () => {
  it('marks the one row whose change rebuilds the mixer', () => {
    // The plan's milestone-3 item, and the reason it is a *row* note rather
    // than a paragraph: `airframe` sits among ordinary numbers and looks like
    // one. Nothing on the wire distinguishes it, so the app says it here.
    const { container } = render(
      <ParametersPanel
        rows={[row({ index: 0, name: 'airframe', boardValue: '1' })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    const note = container.querySelector('.rownote');
    expect(note).not.toBeNull();
    expect(note?.textContent).toMatch(/rebuilds the mixer/);
    expect(note?.textContent).toMatch(/ak_flight\.c:ak_flight_apply_airframe/);
  });

  it('says nothing extra about a row it knows nothing about', () => {
    // The other half, and the one that matters more: a note on every row would
    // be decoration, and decoration is what a reader learns to skip.
    const { container } = render(
      <ParametersPanel
        rows={[row({ index: 0, name: 'roll_kp' })]}
        permission={ALLOWED}
        unsaved={0}
        busy={false}
        resetReason={null}
        actions={actions()}
      />,
    );
    expect(container.querySelector('.rownote')).toBeNull();
  });
});

describe('the backup file', () => {
  function snapshotOf(rows: ParameterRow[], over: Partial<SessionSnapshot> = {}): SessionSnapshot {
    return {
      phase: 'ready',
      identity: {
        product: 'aerialkit-f405',
        protocolVersion: 1,
        parameterCount: rows.length,
        changedSinceSaved: '0',
        features: null,
        configHash: 2313674002,
        isDemo: false,
      },
      parameters: rows,
      unsaved: 0,
      permission: ALLOWED,
      limitations: [],
      events: [],
      readError: null,
      readProgress: null,
      openedAtMs: null,
      telemetry: { agreedHz: null, received: 0, lastFrameMs: null },
      live: live(),
      rc: { state: null, error: null, atMs: null, watching: false, polls: 0, failed: 0 },
      sensors: { answers: {}, error: null, atMs: null, watching: false, rounds: 0, failed: 0 },
      outputs: {
        list: null,
        error: null,
        atMs: null,
        listing: false,
        test: null,
        holding: null,
        untilMs: null,
        testError: null,
      },
      transport: { label: 'demo', detail: 'in this page' },
      counts: { frames: 0, telemetry: 0, issues: 0, writes: 0 },
      ...over,
    } as unknown as SessionSnapshot;
  }

  const AT = '2026-10-01T09:15:00.000Z';

  it('writes the firmware’s own lines, one name and value per line', () => {
    const exported = exportText(
      snapshotOf([row({ index: 0, name: 'roll_kp', boardValue: '0.400' })]),
      AT,
    );
    expect(exported.text).toContain('roll_kp=0.400\n');
    expect(exported.written).toBe(1);
  });

  it('carries a header naming the board, the protocol, the hash and the time', () => {
    const { text } = exportText(snapshotOf([row({})]), AT);
    expect(text).toContain('# product: aerialkit-f405');
    expect(text).toContain('# protocol: 1');
    expect(text).toContain('# config_hash: 2313674002 (0x89e7dd12)');
    expect(text).toContain(`# written: ${AT}`);
  });

  it('never puts a separator in a comment line', () => {
    // `ak_params_deserialize` reads the *first* separator on a line and takes
    // what precedes it as a name, so a header line containing one is a
    // parameter named `# product` — an unknown name, counted against the file.
    // This is the invariant that keeps a header a header, and the prose inside
    // these lines is the kind of thing that would grow one by accident.
    const { text } = exportText(
      snapshotOf([row({ index: 0, name: 'roll_kp', boardValue: '***' })]),
      AT,
    );
    const comments = text.split('\n').filter((line) => line.startsWith('#'));
    expect(comments.length).toBeGreaterThan(4);
    for (const line of comments) {
      expect(line, line).not.toContain('=');
    }
  });

  it('omits a secret rather than writing the board’s mask as its value', () => {
    // A file containing `wifi_password=***` restores a password of three
    // asterisks. The wire cannot carry the real one, so the honest export
    // leaves the row out and says so.
    const exported = exportText(
      snapshotOf([
        row({ index: 0, name: 'roll_kp', boardValue: '0.250' }),
        row({ index: 1, name: 'wifi_password', boardValue: MASK, meta: meta({ secret: true }) }),
      ]),
      AT,
    );
    expect(exported.text).toContain('roll_kp=0.250');
    expect(exported.text).not.toContain('wifi_password=');
    expect(exported.masked).toEqual(['wifi_password']);
    expect(exported.text).toContain('# masked: wifi_password');
  });

  it('refuses the mask on the way back in, in the other direction', () => {
    const acts = actions();
    const report = stageRestore(
      snapshotOf([row({ index: 0, name: 'wifi_password', boardValue: 'hunter2' })]),
      parseText('wifi_password=***\n'),
      acts,
    );
    expect(acts.edit).not.toHaveBeenCalled();
    expect(report.masked).toEqual(['wifi_password']);
  });

  it('stages what differs and leaves what matches alone', () => {
    const acts = actions();
    const report = stageRestore(
      snapshotOf([
        row({ index: 3, name: 'roll_kp', boardValue: '0.250' }),
        row({ index: 4, name: 'pitch_kp', boardValue: '0.250' }),
      ]),
      parseText('roll_kp=0.400\npitch_kp=0.250\n'),
      acts,
    );
    expect(acts.edit).toHaveBeenCalledTimes(1);
    expect(acts.edit).toHaveBeenCalledWith(3, '0.400');
    expect(report.staged).toBe(1);
    expect(report.same).toBe(1);
  });

  it('reports a name this board does not have instead of refusing the file', () => {
    const acts = actions();
    const report = stageRestore(
      snapshotOf([row({ index: 0, name: 'roll_kp' })]),
      parseText('roll_kp=0.250\ngain_removed=1.0\n'),
      acts,
    );
    expect(report.unknown).toEqual(['gain_removed']);
    expect(report.same).toBe(1);
  });

  it('reads a file the console wrote, which has no header at all', () => {
    // The firmware's `serialize` writes lines and nothing else. A parser that
    // needed the header would refuse the one file this format exists for.
    const parsed = parseText('roll_kp=0.400\n\npitch_kp=0.35\n');
    expect(parsed.entries).toEqual([
      { name: 'roll_kp', value: '0.400' },
      { name: 'pitch_kp', value: '0.35' },
    ]);
    expect(parsed.header.size).toBe(0);
    expect(parsed.malformed).toBe(0);
  });

  it('survives its own round trip unchanged', () => {
    const rows = [
      row({ index: 0, name: 'roll_kp', boardValue: '0.400' }),
      row({ index: 1, name: 'airframe', boardValue: '1' }),
      row({ index: 2, name: 'wifi_ssid', boardValue: 'a net with spaces' }),
    ];
    const { text } = exportText(snapshotOf(rows), AT);
    const parsed = parseText(text);
    expect(parsed.entries).toEqual([
      { name: 'roll_kp', value: '0.400' },
      { name: 'airframe', value: '1' },
      { name: 'wifi_ssid', value: 'a net with spaces' },
    ]);
    expect(parsed.malformed).toBe(0);
  });

  it('names the file after the board and the time', () => {
    expect(fileNameFor(snapshotOf([]), AT)).toBe('aerialkit-f405-parameters-2026-10-01-09-15-00.txt');
  });
});

describe('the firmware tab', () => {
  function draw(id: string, snapshot: SessionSnapshot) {
    const tab = TABS.find((candidate) => candidate.id === id);
    if (tab === undefined) throw new Error(`there is no ${id} tab`);
    return render(
      <>{tab.render({ snapshot, nowMs: 0 } as unknown as Parameters<typeof tab.render>[0])}</>,
    );
  }

  function snapshotWith(over: Partial<SessionSnapshot['identity']>): SessionSnapshot {
    return {
      phase: 'ready',
      identity: {
        product: 'aerialkit-f405',
        protocolVersion: 1,
        parameterCount: 92,
        changedSinceSaved: '3',
        features: null,
        configHash: 7,
        isDemo: false,
        ...over,
      },
      parameters: [],
      unsaved: 0,
      permission: ALLOWED,
      limitations: [],
      events: [],
      readError: null,
      readProgress: null,
      openedAtMs: 0,
      telemetry: { agreedHz: null, received: 0, lastFrameMs: null },
      live: live(),
      rc: { state: null, error: null, atMs: null, watching: false, polls: 0, failed: 0 },
      sensors: { answers: {}, error: null, atMs: null, watching: false, rounds: 0, failed: 0 },
      outputs: {
        list: null,
        error: null,
        atMs: null,
        listing: false,
        test: null,
        holding: null,
        untilMs: null,
        testError: null,
      },
      transport: { label: 'demo', detail: 'in this page' },
      counts: { frames: 0, telemetry: 0, issues: 0, writes: 0 },
    } as unknown as SessionSnapshot;
  }

  it('quotes the refusal rather than disabling a button', () => {
    // A greyed-out Flash button is an invitation to look for the setting that
    // ungrey it. There is no such setting, so there is no such button.
    const { container } = draw('firmware', snapshotWith({}));
    expect(screen.getByText(/does not flash the flight controller/)).toBeInTheDocument();
    expect(screen.getByText(/disarm and run/)).toBeInTheDocument();
    const names = [...container.querySelectorAll('button')].map((b) => b.textContent ?? '');
    expect(names.join(' ')).not.toMatch(/flash/i);
  });

  it('says the wire carries no revision, and where the revision is', () => {
    draw('firmware', snapshotWith({}));
    expect(screen.getByText(/not sent over this link/)).toBeInTheDocument();
  });

  it('names the optional commands the board claims', () => {
    draw('firmware', snapshotWith({ features: 0x01 | 0x04 | 0x80 }));
    expect(screen.getByText('PARAM_INFO')).toBeInTheDocument();
    expect(screen.getByText('APPLIES_ON_WRITE')).toBeInTheDocument();
    expect(screen.getByText('OUTPUT_TEST')).toBeInTheDocument();
    expect(screen.queryByText('MISSION')).toBeNull();
  });

  it('keeps an absent capability word apart from a word with no bits set', () => {
    // The rule the whole feature word rests on. `null` is "this firmware cannot
    // say"; zero is "it answers none of them". Rendering them alike would be
    // this app inventing a reading out of a missing byte.
    const { unmount } = draw('firmware', snapshotWith({ features: null }));
    expect(screen.getByText(/does not say which optional commands/)).toBeInTheDocument();
    unmount();

    draw('firmware', snapshotWith({ features: 0 }));
    expect(screen.getByText(/with no bits set/)).toBeInTheDocument();
    expect(screen.queryByText(/does not say which optional commands/)).toBeNull();
  });
});

describe('the mission panel', () => {
  /** A parameter row as the board's table carries it. Only `name` and
   *  `boardValue` matter to the plot, which is the point: the waypoints are
   *  ordinary rows and this panel has no way to write one. */
  function row(name: string, boardValue: string | null, index = 0): ParameterRow {
    return {
      index,
      name,
      boardValue,
      edited: null,
      meta: null,
      metaUnavailable: null,
      write: null,
      changedFromBoot: false,
    };
  }

  /** A mission reply, as `parseMission` would hand it over. */
  function reply(over: Partial<MissionReply> = {}): MissionReply {
    return {
      status: MissionStatus.OK,
      op: MissionVerb.STATUS,
      verb: MissionVerb.STATUS,
      active: false,
      requested: false,
      count: 0,
      index: null,
      channel: null,
      reached: 0,
      started: 0,
      cancelled: 0,
      holdAltMm: 0,
      ...over,
    };
  }

  function draw(
    mission: MissionViewState,
    parameters: readonly ParameterRow[] = [],
    status: Status | null = null,
  ) {
    return render(
      <MissionView
        mission={mission}
        parameters={parameters}
        status={status}
        nowMs={1000}
        busy={false}
        reason={null}
        onRead={() => {}}
        onMission={() => {}}
      />,
    );
  }

  const reading = (state: MissionReply | null, over: Partial<MissionViewState> = {}): MissionViewState => ({
    state,
    error: null,
    atMs: state === null ? null : 900,
    reading: false,
    ...over,
  });

  /** The plotted circles, keyed by the label the plot draws beside them. */
  function plotted(container: HTMLElement): Map<string, { x: number; y: number; flying: boolean }> {
    const out = new Map<string, { x: number; y: number; flying: boolean }>();
    for (const g of container.querySelectorAll('svg.mission-plot g')) {
      const label = g.querySelector('text')?.textContent ?? '';
      const transform = g.getAttribute('transform') ?? '';
      const match = /translate\(([-\d.]+) ([-\d.]+)\)/.exec(transform);
      if (match === null) continue;
      out.set(label, {
        x: Number(match[1]),
        y: Number(match[2]),
        flying: g.querySelector('circle')?.classList.contains('flying') === true,
      });
    }
    return out;
  }

  it('draws two facts and never derives one from the other', () => {
    // The case the wire carries two bytes for: asked for, not flying. A panel
    // that computed one from the other would be wrong here in whichever
    // direction it chose, and the wrong direction is "a mission is running".
    const { container } = draw(reading(reply({ requested: true, active: false })));
    const facts = [...container.querySelectorAll('.mission-fact')];
    expect(facts).toHaveLength(2);
    expect(facts[0]!.textContent).toMatch(/a mission is asked for/);
    expect(facts[1]!.textContent).toMatch(/not flying anything/);
    // And the note says the same thing in one sentence, from the same two
    // bytes rather than from a third source.
    expect(screen.getByText(/requested, not flying, read/)).toBeInTheDocument();
  });

  it('says "not read" rather than drawing an idle aircraft', () => {
    draw(reading(null));
    expect(screen.getByText(/Nothing read yet/)).toBeInTheDocument();
    expect(document.querySelectorAll('.mission-fact')).toHaveLength(0);
    // The status sentence is the board's verdict, so it cannot be shown before
    // the board has given one.
    expect(document.querySelector('.mission-grid')).toBeNull();
  });

  it('shows a refusal as the board’s answer, not as a failure of the exchange', () => {
    const { container } = draw(reading(reply({ status: MissionStatus.NO_WAYPOINTS })));
    // Said twice on purpose, and the two are different claims: the warning is
    // the board's verdict on the verb just sent, and the row is what its table
    // holds right now. Both are the board's words rather than this app's.
    const notices = [...container.querySelectorAll('.bp5-callout')];
    expect(notices).toHaveLength(1);
    expect(notices[0]!.className).toContain('bp5-intent-warning');
    expect(notices[0]!.textContent).toMatch(/there is nothing to fly/);
    expect(screen.getByText(/none — there is nothing to fly/)).toBeInTheDocument();
    // No error notice: a refusal is an answer about the aircraft rather than a
    // broken exchange, and dressing it as a failure sends a person to look at
    // the cable.
    expect(container.querySelector('.bp5-callout-danger')).toBeNull();
  });

  it('keeps a failed exchange from erasing what was last read', () => {
    const { container } = draw(reading(reply({ requested: true }), { error: 'the cable was pulled' }));
    expect(screen.getByRole('alert')).toHaveTextContent('the cable was pulled');
    // The reading is still there. A mission requested before the cable was
    // pulled is still requested, and this app has no way to learn otherwise.
    expect(container.querySelectorAll('.mission-fact')).toHaveLength(2);
    expect(screen.getByText(/requested, not flying, read/)).toBeInTheDocument();
  });

  it('scales longitude by cos(latitude), so equal ground distances draw equal', () => {
    // **The one claim the caption makes and nothing else checked.** At 51.5°N a
    // degree of longitude is 0.622 degrees of latitude on the ground, so three
    // waypoints whose ground distances are equal must be drawn equidistant. A
    // plot without the correction draws the east–west leg 1.6 times too long —
    // and every mission on it looks plausible, which is why this is worth a
    // test rather than a comment.
    const lat = 51.5;
    const kx = Math.cos((lat * Math.PI) / 180);
    // From the origin: one leg east of 0.1° of latitude, one leg north of 0.1°
    // of latitude. Equal on the ground, so they must be equal on the frame.
    const parameters = [
      row('wp0_lat', lat.toFixed(7)),
      row('wp0_lon', '0.0000000'),
      row('wp1_lat', lat.toFixed(7)),
      row('wp1_lon', (0.1 / kx).toFixed(7)),
      row('wp2_lat', (lat + 0.1).toFixed(7)),
      row('wp2_lon', '0.0000000'),
    ];
    const { container } = draw(reading(reply({ count: 3 })), parameters);
    const points = plotted(container);
    expect(points.size).toBe(3);

    const east = points.get('2')!;
    const north = points.get('3')!;
    const origin = points.get('1')!;
    const eastLeg = Math.hypot(east.x - origin.x, east.y - origin.y);
    const northLeg = Math.hypot(north.x - origin.x, north.y - origin.y);
    // A per-cent, not an equality: the two legs are equal in the world and the
    // frame is allowed rounding. What it is not allowed is `1 / cos(51.5°)`.
    expect(eastLeg).toBeGreaterThan(northLeg * 0.99);
    expect(eastLeg).toBeLessThan(northLeg * 1.01);
    // And north really is up: a frame that got the sign wrong would plot the
    // northern waypoint below the origin.
    expect(north.y).toBeLessThan(origin.y);
    expect(east.y).toBeCloseTo(origin.y, 5);
  });

  it('marks the waypoint being flown, and only when the aircraft is flying', () => {
    const parameters = [
      row('wp0_lat', '51.5000000'),
      row('wp0_lon', '-0.1200000'),
      row('wp1_lat', '51.6000000'),
      row('wp1_lon', '-0.1300000'),
    ];
    // `requested` is true and `active` is false, so nothing is marked: a panel
    // that keyed the mark off the index alone would light a waypoint for a
    // mission that is not being flown.
    const idle = draw(reading(reply({ requested: true, count: 2, index: 1 })), parameters);
    expect([...plotted(idle.container).values()].some((p) => p.flying)).toBe(false);
    idle.unmount();

    const flying = draw(reading(reply({ active: true, count: 2, index: 1 })), parameters);
    const marked = [...plotted(flying.container)].filter(([, p]) => p.flying);
    expect(marked).toHaveLength(1);
    expect(marked[0]![0]).toBe('2');
  });

  it('does not draw half a waypoint, and says which slot it left out', () => {
    // `wp2_lat` with no `wp2_lon` is a table this app read rather than one it
    // tidied. Drawing the missing half at nought degrees would put a waypoint
    // in the Atlantic.
    const { container } = draw(reading(reply({ count: 3 })), [
      row('wp0_lat', '51.5000000'),
      row('wp0_lon', '-0.1200000'),
      row('wp2_lat', '51.7000000'),
    ]);
    const labels = [...plotted(container).keys()];
    expect(labels).toEqual(['1']);
    expect(screen.getByText(/1 slot in the table has no position/)).toBeInTheDocument();
    expect(screen.getByText(/not drawn: 3/)).toBeInTheDocument();
  });

  it('plots the aircraft even when the table carries no waypoints', () => {
    // The state a bench board is actually in. The plot must still be a frame
    // with the aircraft on it rather than a blank box or a fabricated grid.
    const { container } = draw(reading(reply({ count: 0 })), [], {
      lat: 51.5,
      lon: -0.12,
    } as Status);
    expect(container.querySelector('svg.mission-plot')).not.toBeNull();
    expect([...plotted(container).keys()]).toEqual(['aircraft']);
  });

  it('asks twice before starting and once before stopping', async () => {
    // The asymmetry, checked on the buttons: the first press on Start must not
    // call `onMission` at all, and Stop must call it on the first.
    const sent: MissionVerb[] = [];
    render(
      <MissionView
        mission={reading(reply({ count: 2 }))}
        parameters={[]}
        status={null}
        nowMs={1000}
        busy={false}
        reason={null}
        onRead={() => {}}
        onMission={(verb) => sent.push(verb)}
      />,
    );

    await userEvent.click(screen.getByRole('button', { name: /^Start$/ }));
    expect(sent).toEqual([]);
    await userEvent.click(screen.getByRole('button', { name: /^Confirm: start the mission$/ }));
    expect(sent).toEqual([MissionVerb.START]);

    await userEvent.click(screen.getByRole('button', { name: /^Stop$/ }));
    expect(sent).toEqual([MissionVerb.START, MissionVerb.STOP]);
  });

  it('will not offer to fly a board it has no way to ask', () => {
    // The `reason` sentence is the rail's, so this is the same objection in the
    // panel: the buttons are gone rather than greyed, because a disabled Start
    // is an invitation to find the setting that enables it.
    render(
      <MissionView
        mission={reading(null)}
        parameters={[]}
        status={null}
        nowMs={1000}
        busy={false}
        reason="this board predates `mission` (0x14)"
        onRead={() => {}}
        onMission={() => {}}
      />,
    );
    expect(screen.getByText(/this board predates/)).toBeInTheDocument();
    for (const name of [/^Start$/, /^Stop$/, /^Set home$/, /^Clear home$/]) {
      expect(screen.queryByRole('button', { name })).toBeNull();
    }
  });
});

describe('the preflight fail count styling', () => {
  function preflightWith(verdicts: readonly PreflightVerdict[]): PreflightViewState {
    return {
      lines: verdicts.map((verdict, index) => ({
        index,
        name: `check${index}`,
        verdict,
        detail: `check${index}: reading`,
      })),
      declared: verdicts.length,
      error: null,
      atMs: 900,
      reading: false,
    };
  }

  it('marks 0 FAIL with is-zero and clears it when failures are present', () => {
    const { container, rerender } = render(
      <PreflightView
        preflight={preflightWith([PreflightVerdict.PASS, PreflightVerdict.FACT])}
        nowMs={1000}
        busy={false}
        reason={null}
        onRead={() => {}}
      />,
    );
    const zeroFail = container.querySelector('.preflight-count.verdict-0');
    expect(zeroFail).not.toBeNull();
    expect(zeroFail).toHaveClass('is-zero');
    expect(zeroFail?.textContent).toContain('0 FAIL');

    rerender(
      <PreflightView
        preflight={preflightWith([PreflightVerdict.FAIL, PreflightVerdict.PASS])}
        nowMs={1000}
        busy={false}
        reason={null}
        onRead={() => {}}
      />,
    );
    const oneFail = container.querySelector('.preflight-count.verdict-0');
    expect(oneFail).not.toHaveClass('is-zero');
    expect(oneFail?.textContent).toContain('1 FAIL');
  });
});

describe('the calibration panel wording', () => {
  function calState(over: Partial<CalibrationState> = {}): CalibrationState {
    return {
      status: CalibrateStatus.OK,
      verb: CalibrateVerb.GYRO,
      verbRaw: CalibrateVerb.GYRO,
      active: false,
      step: null,
      faces: 0,
      facesDone: 0,
      samples: 500,
      rejected: 0,
      results: [0, 0, 0, 0, 0, 0],
      resultNames: ['bias roll (mdps)', 'bias pitch (mdps)', 'bias yaw (mdps)'],
      ...over,
    };
  }

  function calView(state: CalibrationState | null): CalibrationViewState {
    return { state, error: null, atMs: 900, reading: false, watching: false };
  }

  it('names the real firmware parameters and notes when running on the demo board', () => {
    const { rerender } = render(
      <CalibrationView
        calibration={calView(null)}
        nowMs={1000}
        busy={false}
        reason={null}
        disarmed
        isDemo
        onCalibrate={() => {}}
        onAbort={() => {}}
        onRead={() => {}}
        onWatch={() => {}}
      />,
    );
    expect(screen.getByText(/gyro_bias_roll/)).toBeInTheDocument();
    expect(screen.getByText(/gyro_bias_pitch/)).toBeInTheDocument();
    expect(screen.getByText(/gyro_bias_yaw/)).toBeInTheDocument();
    expect(screen.queryByText(/gyro_bias_dps/)).toBeNull();
    expect(screen.getByText(/rc_mid/)).toBeInTheDocument();
    expect(screen.queryByText(/rc_trim/)).toBeNull();
    expect(screen.getAllByText(/Demo board:/).length).toBeGreaterThanOrEqual(1);
    expect(screen.getByText(/no parameters are written/)).toBeInTheDocument();

    rerender(
      <CalibrationView
        calibration={calView(null)}
        nowMs={1000}
        busy={false}
        reason={null}
        disarmed
        onCalibrate={() => {}}
        onAbort={() => {}}
        onRead={() => {}}
        onWatch={() => {}}
      />,
    );
    expect(screen.queryByText(/Demo board:/)).toBeNull();
    expect(screen.getByText(/Calibrations are lost at power-off until you save/)).toBeInTheDocument();
  });

  it('matches IMPLAUSIBLE and stop-session wording to the active verb', () => {
    const { rerender } = render(
      <CalibrationView
        calibration={calView(
          calState({ status: CalibrateStatus.IMPLAUSIBLE, verb: CalibrateVerb.GYRO }),
        )}
        nowMs={1000}
        busy={false}
        reason={null}
        disarmed
        onCalibrate={() => {}}
        onAbort={() => {}}
        onRead={() => {}}
        onWatch={() => {}}
      />,
    );
    expect(screen.getByText(/out of range/)).toBeInTheDocument();
    expect(screen.queryByText(/six faces did not agree/)).toBeNull();

    rerender(
      <CalibrationView
        calibration={calView(
          calState({
            status: CalibrateStatus.IMPLAUSIBLE,
            verb: CalibrateVerb.ACCEL,
            resultNames: [
              'bias x (ug)',
              'bias y (ug)',
              'bias z (ug)',
              'scale x (x1e6)',
              'scale y (x1e6)',
              'scale z (x1e6)',
            ],
          }),
        )}
        nowMs={1000}
        busy={false}
        reason={null}
        disarmed
        onCalibrate={() => {}}
        onAbort={() => {}}
        onRead={() => {}}
        onWatch={() => {}}
      />,
    );
    expect(screen.getByText(/six faces did not agree/)).toBeInTheDocument();

    rerender(
      <CalibrationView
        calibration={calView(
          calState({
            verb: CalibrateVerb.ACCEL,
            active: true,
            step: 1,
            faces: 0b000001,
            facesDone: 1,
            resultNames: [
              'bias x (ug)',
              'bias y (ug)',
              'bias z (ug)',
              'scale x (x1e6)',
              'scale y (x1e6)',
              'scale z (x1e6)',
            ],
          }),
        )}
        nowMs={1000}
        busy={false}
        reason={null}
        disarmed
        onCalibrate={() => {}}
        onAbort={() => {}}
        onRead={() => {}}
        onWatch={() => {}}
      />,
    );
    expect(screen.getByText(/Faces already measured are discarded/)).toBeInTheDocument();
    expect(screen.queryByText(/Faces already measured are kept/)).toBeNull();
  });

  it('hides zeroed accel result slots until all six faces are measured', () => {
    render(
      <CalibrationView
        calibration={calView(
          calState({
            verb: CalibrateVerb.ACCEL,
            active: false,
            faces: 0b000011,
            facesDone: 2,
            resultNames: [
              'bias x (ug)',
              'bias y (ug)',
              'bias z (ug)',
              'scale x (x1e6)',
              'scale y (x1e6)',
              'scale z (x1e6)',
            ],
          }),
        )}
        nowMs={1000}
        busy={false}
        reason={null}
        disarmed
        onCalibrate={() => {}}
        onAbort={() => {}}
        onRead={() => {}}
        onWatch={() => {}}
      />,
    );
    expect(screen.queryByText('bias x (ug)')).toBeNull();
    expect(screen.getByText(/Accelerometer calibration in progress \(2 of 6 faces measured\)/)).toBeInTheDocument();
    expect(screen.getByText(/Stop is available only while a face is sampling/)).toBeInTheDocument();
  });
});

describe('the outputs airframe layout', () => {
  it('places Y4 motors with rear coaxial M1/M3 on the centerline and front M2/M4 forward', () => {
    const status: Status = {
      flightState: 0,
      linkLive: 1,
      gpsFixType: 0,
      gpsSatellites: 0,
      rollDeg: 0,
      pitchDeg: 0,
      yawDeg: 0,
      lat: 0,
      lon: 0,
      motors: [10, 20, 30, 40],
      arming: null,
    };
    const { container } = render(<OutputsView live={live({ status })} airframe={4} onWatch={() => {}} />);
    const transforms = [...container.querySelectorAll('.outputs-map svg g')].map((g) => g.getAttribute('transform'));
    expect(transforms).toEqual([
      'translate(0 56)',
      'translate(78 -60)',
      'translate(0 96)',
      'translate(-78 -60)',
    ]);
    expect(screen.getByText('Y4')).toBeInTheDocument();
  });
});
