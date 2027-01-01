import { afterEach, describe, expect, it, vi } from 'vitest';
import { act, cleanup, render, screen, within } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { AerialKitSession } from '../src/session/aerialkit';
import type { SessionSnapshot } from '../src/session/types';
import { ModesView } from '../src/ui/views/Modes';
import { BoardLink, LinkTransport, makeBoard } from './helpers';

/** The board's own table, with the receiver replaced by the switch positions a test wants. */
async function board() {
  const session = new AerialKitSession(new LinkTransport(new BoardLink(makeBoard({}))), { pollMs: 1_000_000 });
  await session.open();
  await session.refresh();
  await session.refreshRc();
  const base = session.snapshot;
  const actions = { edit: vi.fn(), revert: vi.fn(), reread: vi.fn(), write: vi.fn(), writeAll: vi.fn(), reset: vi.fn() };
  const index = (name: string) => base.parameters.find((row) => row.name === name)!.index;
  let reading = 0;
  const template = base.parameters.find((row) => row.name === 'arm_channel')!;
  const snapshot = (high: readonly number[] = [], set: Readonly<Record<string, number>> = {}): SessionSnapshot => ({
    ...base,
    parameters: [
      ...base.parameters.filter((row) => !(row.name in set)),
      ...Object.entries(set).map(([name, value], at) => ({
        ...template,
        name,
        index: base.parameters.find((row) => row.name === name)?.index ?? 900 + at,
        boardValue: String(value),
        edited: null,
      })),
    ],
    rc: {
      ...base.rc,
      atMs: ++reading,
      state: {
        ...base.rc.state!,
        frames: 100,
        sticks: [0, 0, 0, 0],
        channels: [992, 992, 172, 992, 172, 172, 172, 172].map((value, at) => (high.includes(at + 1) ? 1811 : value)),
      },
    },
  });
  const view = (now: SessionSnapshot) => (
    <ModesView snapshot={now} actions={actions} busy={false} onWatch={() => {}} onSave={() => {}} />
  );
  return { session, actions, index, snapshot, view };
}

describe('the Modes tab', () => {
  afterEach(cleanup);

  it('binds a detected switch only after it has been switched back off', async () => {
    const { session, actions, index, snapshot, view } = await board();
    const user = userEvent.setup();
    const { rerender } = render(view(snapshot()));
    await user.click(within(screen.getByRole('group', { name: 'Arm' })).getByRole('button', { name: 'Detect' }));
    act(() => rerender(view(snapshot([7]))));
    expect(actions.edit).not.toHaveBeenCalled();
    act(() => rerender(view(snapshot())));
    expect(actions.edit).toHaveBeenCalledWith(index('arm_channel'), '7');
    expect(actions.write).toHaveBeenCalledWith(index('arm_channel'));
    await session.close();
  });

  it('will not give the arm function a switch that is on', async () => {
    const { session, actions, snapshot, view } = await board();
    const user = userEvent.setup();
    render(view(snapshot([8])));
    await user.selectOptions(screen.getByRole('combobox', { name: 'Arm channel' }), '8');
    expect(screen.getByRole('alert')).toHaveTextContent('Switch it off');
    expect(actions.write).not.toHaveBeenCalled();
    await session.close();
  });

  it('will not bind a detected switch that started on, for any function', async () => {
    const { session, actions, snapshot, view } = await board();
    const user = userEvent.setup();
    const { rerender } = render(view(snapshot([7])));
    await user.click(
      within(screen.getByRole('group', { name: 'Angle mode (self-level)' })).getByRole('button', { name: 'Detect' }),
    );
    act(() => rerender(view(snapshot())));
    act(() => rerender(view(snapshot([7]))));
    expect(screen.getByRole('alert')).toHaveTextContent('Switch it off');
    expect(actions.write).not.toHaveBeenCalled();
    await session.close();
  });

  const ARM = 'arm_channel', ANGLE = 'mode_channel', VELOCITY = 'velocity_channel', MANUAL = 'manual_channel';
  const NAME: Record<string, string> = {
    [ARM]: 'Arm',
    [ANGLE]: 'Angle mode (self-level)',
    [VELOCITY]: 'Velocity hold',
    [MANUAL]: 'Manual (sticks straight to the servos)',
    mission_channel: 'Mission',
    launch_channel: 'Hand launch',
  };
  const PAIRS: readonly (readonly [string, string, string])[] = [
    [ARM, ANGLE, 'ignores both'],
    [ARM, VELOCITY, 'ignores Velocity hold'],
    [ANGLE, VELOCITY, 'ignores Velocity hold'],
    [ARM, MANUAL, 'ignores Manual'],
    [ANGLE, MANUAL, 'ignores Manual'],
    [VELOCITY, MANUAL, 'ignores Manual'],
    [ARM, 'mission_channel', 'This page does not let'],
    [ARM, 'launch_channel', 'This page does not let'],
  ];
  const BOTH_WAYS = PAIRS.flatMap(([a, b, says]) => [[a, b, says], [b, a, says]] as const);

  it.each(BOTH_WAYS)('will not put %s on the channel of %s', async (moving, holder, says) => {
    const { session, actions, snapshot, view } = await board();
    const user = userEvent.setup();
    const others = { [ARM]: 5, [ANGLE]: 6, [VELOCITY]: 0, [MANUAL]: 0, mission_channel: 0, launch_channel: 0 };
    render(view(snapshot([], { ...others, [moving]: 7, [holder]: 8 })));
    await user.selectOptions(screen.getByRole('combobox', { name: `${NAME[moving]} channel` }), '8');
    expect(screen.getByRole('alert')).toHaveTextContent(`already does ${NAME[holder]}`);
    expect(screen.getByRole('alert')).toHaveTextContent(says);
    expect(actions.write).not.toHaveBeenCalled();
    await session.close();
  });

  it('lets mission share a channel the board accepts', async () => {
    const { session, actions, snapshot, view } = await board();
    const user = userEvent.setup();
    render(view(snapshot([], { [ARM]: 5, [ANGLE]: 8, [VELOCITY]: 0, [MANUAL]: 0, mission_channel: 0 })));
    await user.selectOptions(screen.getByRole('combobox', { name: 'Mission channel' }), '8');
    expect(actions.write).toHaveBeenCalledTimes(1);
    await session.close();
  });
});
