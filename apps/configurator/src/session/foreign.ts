import type { Transport, TransportInfo } from '../transport/types';
import {
  MspClient,
  MspCommand,
  MSP_EEPROM_WRITE,
  MspRefusal,
  decodeInavValue,
  encodeInavValue,
  inavValueSize,
  parseAnalog,
  parseAttitude,
  parseInavSettingInfo,
  parseRawGps,
  parseSetting,
  parseSettingInfo,
  parseStatus,
  settingCommandsFor,
  InavSettingType,
  type InavSettingInfo,
  type MspAnalog,
  type MspAttitude,
  type MspIdentity,
  type MspRawGps,
  type MspSettingInfo,
  type MspStatus,
  type SettingCommands,
} from '../protocol/msp';
import type { ArmedState } from './types';

/**
 * A board that is not ours, read-only.
 *
 * This is deliberately **not** the `Session` the AerialKit workspace talks to.
 * That interface has `edit`, `write`, `save` and `stream` on it, and a foreign
 * board supports none of them: MSP has no save, no telemetry subscription, and
 * this app will not write a parameter whose semantics it does not know. An
 * implementation that threw from four methods would be a `Session` in name
 * only, and the first caller to forget would find out at runtime.
 *
 * So a foreign board gets its own, smaller vocabulary — one that has no way to
 * express a write. The type is the safety property.
 *
 * What it *does* establish, before anything else: what the board is. Every call
 * here is a read, and the reads are real — the decoders under them are pinned
 * against frames captured from Betaflight's own layouts.
 */

/** Armed state goes stale on the same bound as our own board's. A screen that
 *  keeps saying "disarmed" about a stale frame is the failure mode this exists
 *  to prevent; unknown is not disarmed. */
const STALE_MS = 2000;

export interface ForeignLive {
  readonly status: MspStatus | null;
  readonly attitude: MspAttitude | null;
  readonly analog: MspAnalog | null;
  readonly gps: MspRawGps | null;
  readonly armed: ArmedState;
  readonly lastSeenMs: number | null;
  readonly stale: boolean;
}

/**
 * One setting, as the board answered.
 *
 * `value` is null and `refusal` is set when the board said no. Those are kept
 * apart because they are different facts: a board that has no setting called
 * that is not a board whose setting is empty.
 */
export interface ForeignSetting {
  readonly name: string;
  readonly value: string | null;
  readonly refusal: string | null;
  readonly info: MspSettingInfo | null;
  /** INAV keeps its description in a binary struct rather than in text, so the
   *  two are separate fields rather than one union: a setting read from one
   *  firmware has one of them and never both. */
  readonly inavInfo: InavSettingInfo | null;
  readonly atMs: number;
  /**
   * Whether a write to this setting was **confirmed by the board**, and null
   * when no write has been asked for.
   *
   * Three values because there are three facts, and the middle one is the whole
   * reason this field exists. `true` is Betaflight's case: the reply to a set is
   * the board reading the value back, so the confirmation and the write are the
   * same frame. `false` is INAV's until a second read lands — the board ACKed,
   * which says it understood, and understanding is not agreement. `null` is a
   * setting nobody has written, which is not the same as a write that failed.
   */
  readonly applied: boolean | null;
  /** What the board said about the write itself, when it said no. */
  readonly writeRefusal: string | null;
  /** The value the board reported *before* the write, kept so a read-back can
   *  be compared against something rather than merely displayed. */
  readonly before: string | null;
}

export interface ForeignEvent {
  readonly atMs: number;
  readonly level: 'info' | 'warn' | 'error';
  readonly text: string;
}

export interface ForeignSnapshot {
  readonly phase: 'closed' | 'opening' | 'reading' | 'ready' | 'failed';
  readonly failure: string | null;
  readonly transport: TransportInfo;
  readonly identity: MspIdentity | null;
  readonly live: ForeignLive;
  readonly settings: readonly ForeignSetting[];
  readonly events: readonly ForeignEvent[];
  readonly counts: { readonly frames: number; readonly issues: number };
  /** When the board last confirmed writing its configuration to flash, or null
   *  for a board that has not been asked in this session. Kept apart from the
   *  settings because it is a fact about the *board*, not about any one of
   *  them: a save persists whatever the running configuration happens to be. */
  readonly savedAtMs: number | null;
}

/**
 * The facts this connection cannot establish, stated rather than implied.
 *
 * Same discipline as the AerialKit workspace's list: if the interface is going
 * to draw a value, it also has to be able to say what it is not.
 */
export const FOREIGN_LIMITATIONS: readonly string[] = [
  // This was "Read-only." until the write landed, and the sentence that
  // replaces it has to carry the same weight: what is now true is narrower and
  // more checkable than what was true before, so it is stated as four facts
  // rather than as one promise.
  'A write changes the running configuration, not the board\'s flash. Persisting it is a separate act, offered separately, and the board refuses that one itself while armed.',
  'A write is refused while the aircraft is armed, or while the armed state is stale — unknown is not disarmed. Betaflight\'s reply to a set carries the value back; INAV answers with an empty acknowledgement, so a write there stands as unconfirmed until a re-read agrees.',
  'There is no "list the settings" command in MSP. A setting is read by typing its name; a ground station showing a table ships the list of names itself.',
  'MSP carries no parameter ranges, help text or decimals. Where a value has a unit, the unit is the board\'s, not this app\'s.',
  'A setting\'s description is windowed by the board, and this app reads the first window only — a long description is shown as what came back rather than paged to the end.',
  'The armed state is read from the status frame and goes stale after 2 s. A stale state is shown as unknown, never as disarmed.',
  // This entry said "MAVLink is not implemented. A vehicle that heartbeats on
  // its own is reported as unrecognised rather than guessed at." until
  // 2026-10-02, and both halves of it had been false since the MAVLink family
  // landed: a vehicle that heartbeats is detected as MAVLink and shown on its
  // own page. The sentence below is the same fact about *this* page - that it
  // speaks MSP and nothing else - without the claim about the app, which is
  // what went stale.
  'This page speaks MSP. A board that answers MAVLink instead is detected as a vehicle and shown on the MAVLink page, not here.',
  'Nothing here has been run against a physical board. It is verified against frames captured from this repository\'s own stand-ins, whose INAV mode answers with INAV\'s own commands and not Betaflight\'s.',
];

export class MspBoard {
  private readonly client: MspClient;
  private readonly listeners = new Set<() => void>();
  private state: ForeignSnapshot;
  private clock: () => number;
  private lastArmedAtMs: number | null = null;
  private readonly linkAlreadyOpen: boolean;
  /** Which firmware's settings commands to speak, from the variant the board
   *  reported. Null until it has, and null for good if it reports a firmware
   *  this app has no settings commands for — see `settingCommandsFor`. */
  private commands: SettingCommands | null = null;
  /** The types INAV reported per setting name. INAV's read and write both need
   *  the width before they can encode anything, and the only place that width
   *  is stated is the description — so on an INAV board a description is not an
   *  optional nicety, it is what makes a read possible at all. */
  private readonly inavTypes = new Map<string, InavSettingType>();

  constructor(
    private readonly transport: Transport,
    options: {
      readonly now?: () => number;
      readonly timeoutMs?: number;
      /** The link is already open — detection had to ask the board what it was
       *  before this class could be chosen. See `AerialKitSessionOptions`. */
      readonly linkAlreadyOpen?: boolean;
    } = {},
  ) {
    this.clock = options.now ?? (() => Date.now());
    this.linkAlreadyOpen = options.linkAlreadyOpen ?? false;
    this.state = {
      phase: 'closed',
      failure: null,
      transport: transport.info,
      identity: null,
      live: {
        status: null,
        attitude: null,
        analog: null,
        gps: null,
        armed: 'unknown',
        lastSeenMs: null,
        stale: true,
      },
      settings: [],
      events: [],
      counts: { frames: 0, issues: 0 },
      savedAtMs: null,
    };
    this.client = new MspClient(transport, {
      timeoutMs: options.timeoutMs ?? 1000,
      onIssue: (issue) => this.log('warn', issue),
      // MSP has no telemetry push, so a frame nobody asked for is worth
      // counting rather than discarding quietly. A board that emits them is a
      // board doing something this app does not understand yet.
      onUnsolicited: () => this.patch({ counts: { ...this.state.counts, frames: this.client.stats.frames } }),
      onClosed: (reason) => {
        this.patch({ phase: 'closed' });
        this.log('warn', `the link closed: ${reason}`);
      },
    });
  }

  get snapshot(): ForeignSnapshot {
    return this.state;
  }

  subscribe(listener: () => void): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  async open(): Promise<void> {
    this.patch({ phase: 'opening', failure: null });
    try {
      if (!this.linkAlreadyOpen) await this.transport.open();
      this.patch({ phase: 'reading' });
      const identity = await this.client.identify();
      this.patch({ identity });
      this.commands = settingCommandsFor(identity.variant);
      this.log(
        'info',
        `${identity.variant.variant} ${identity.release.version || '(release not reported)'} — ` +
          `${identity.board?.boardName ?? '?'} (${identity.board?.targetName ?? '?'})`,
      );
      // Said out loud rather than left to be discovered one timeout at a time.
      // A board whose variant this app has no settings commands for will answer
      // nothing to any of them, and "the board does not have a setting by that
      // name" would be the wrong reason for a right-looking answer.
      if (this.commands === null) {
        this.log(
          'warn',
          `this app has no settings commands for a board calling itself ${identity.variant.variant}, ` +
            'so settings cannot be read from it',
        );
      }
      await this.poll();
      this.patch({ phase: 'ready' });
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      this.patch({ phase: 'failed', failure: message });
      this.log('error', message);
    }
  }

  /**
   * One round of the live reads.
   *
   * Sequential, because MSP ties a reply to its request by the command number
   * alone and two outstanding requests could not be told apart. One field that
   * fails does not abandon the others: a board that answers status but not GPS
   * is a board with no GPS, and that is worth showing.
   */
  async poll(): Promise<void> {
    const status = await this.read(MspCommand.STATUS, parseStatus);
    const attitude = await this.read(MspCommand.ATTITUDE, parseAttitude);
    const analog = await this.read(MspCommand.ANALOG, parseAnalog);
    const gps = await this.read(MspCommand.RAW_GPS, parseRawGps);

    const at = this.clock();
    if (status !== null) this.lastArmedAtMs = at;
    this.patch({
      live: {
        status: status ?? this.state.live.status,
        attitude: attitude ?? this.state.live.attitude,
        analog: analog ?? this.state.live.analog,
        gps: gps ?? this.state.live.gps,
        armed: status === null ? this.state.live.armed : status.armed ? 'armed' : 'disarmed',
        lastSeenMs: this.lastArmedAtMs === null ? null : at - this.lastArmedAtMs,
        stale: this.lastArmedAtMs === null || at - this.lastArmedAtMs > STALE_MS,
      },
      counts: { frames: this.client.stats.frames, issues: this.client.stats.issues },
    });
    // A board that answered nothing at all has stopped being a connection,
    // whatever the socket says.
    if (status === null && attitude === null && analog === null && gps === null) {
      this.patch({
        live: { ...this.state.live, armed: 'unknown', stale: true },
      });
    }
  }

  /** Ages the armed state against the clock, so "stale" is a fact about time
   *  rather than about when a frame happened to arrive. */
  age(): void {
    if (this.lastArmedAtMs === null) return;
    const elapsed = this.clock() - this.lastArmedAtMs;
    const stale = elapsed > STALE_MS;
    if (stale === this.state.live.stale && this.state.live.lastSeenMs !== null) {
      this.patch({ live: { ...this.state.live, lastSeenMs: elapsed } });
      return;
    }
    this.patch({
      live: { ...this.state.live, lastSeenMs: elapsed, stale, armed: stale ? 'unknown' : this.state.live.armed },
    });
  }

  /**
   * Reads one setting by name.
   *
   * The name is not a nicety of this interface — it is the protocol. There is
   * no request that lists them, so this is the only way to read one, and the
   * board's answer is either `name = value` or a refusal.
   */
  async lookup(name: string): Promise<void> {
    const trimmed = name.trim();
    if (trimmed === '') return;
    const commands = this.commands;
    if (commands === null) {
      this.record({
        name: trimmed,
        value: null,
        refusal: this.noCommandsReason(),
        info: null,
        atMs: this.clock(),
        applied: null,
        writeRefusal: null,
        before: null,
      });
      return;
    }
    const atMs = this.clock();
    // INAV answers the value as its native width and says nothing about which
    // width that is, so the description has to be in hand before the read can
    // be decoded. Asking for it here rather than making the caller do it in the
    // right order is the difference between a panel that works and a panel
    // that works only if a person pressed the other button first.
    if (commands.encoding === 'typed' && !this.inavTypes.has(trimmed)) {
      await this.describe(trimmed);
    }
    try {
      const payload =
        commands.encoding === 'text'
          ? await this.client.requestV2(commands.read, encode(trimmed))
          : await this.client.requestV2(commands.read, encode(`${trimmed}\0`));
      const value =
        commands.encoding === 'text'
          ? parseSetting(payload).value
          : this.readTypedValue(trimmed, payload);
      if (value === null) {
        this.record({
          name: trimmed,
          value: null,
          refusal: `this app does not decode a ${InavSettingType[
            this.inavTypes.get(trimmed) ?? InavSettingType.STRING
          ].toLowerCase()} setting`,
          info: this.state.settings.find((s) => s.name === trimmed)?.info ?? null,
          atMs,
          applied: null,
          writeRefusal: null,
          before: null,
        });
        return;
      }
      const existing = this.state.settings.find((s) => s.name === trimmed);
      this.record({
        name: trimmed,
        value,
        refusal: null,
        info: existing?.info ?? null,
        atMs,
        applied: existing?.applied ?? null,
        writeRefusal: existing?.writeRefusal ?? null,
        before: existing?.before ?? null,
      });
    } catch (error) {
      if (error instanceof MspRefusal) {
        // The board said no. That is an answer, and it is recorded as one.
        this.record({
          name: trimmed,
          value: null,
          refusal: 'the board does not have a setting by that name',
          info: null,
          atMs,
        });
        return;
      }
      this.record({
        name: trimmed,
        value: null,
        refusal: error instanceof Error ? error.message : String(error),
        info: null,
        atMs,
      });
    }
  }

  /** The description behind a name: pgn, type, min, max, default. Delivered in
   *  windows by the board, so this asks once and reports what came back. */
  async describe(name: string): Promise<void> {
    const trimmed = name.trim();
    if (trimmed === '') return;
    const commands = this.commands;
    if (commands === null) {
      this.log('warn', `no description for ${trimmed}: ${this.noCommandsReason()}`);
      return;
    }
    try {
      // INAV's request carries the name NUL-terminated and nothing else; its
      // reply is a binary struct, and it is the only place the value's width is
      // stated. Betaflight's is the same request shape — a name and an optional
      // offset that this app does not send — answered with text.
      const payload = await this.client.requestV2(commands.info, encode(`${trimmed}\0`));
      if (commands.encoding === 'typed') {
        const inav = parseInavSettingInfo(payload);
        this.inavTypes.set(trimmed, inav.type);
      }
      const info = commands.encoding === 'text' ? parseSettingInfo(payload) : null;
      const existing = this.state.settings.find((item) => item.name === trimmed);
      this.record({
        name: trimmed,
        value: existing?.value ?? null,
        refusal: null,
        info,
        atMs: this.clock(),
        inavInfo: commands.encoding === 'typed' ? parseInavSettingInfo(payload) : null,
      });
    } catch (error) {
      this.log('warn', `no description for ${trimmed}: ${error instanceof Error ? error.message : String(error)}`);
    }
  }

  /**
   * Writes one setting, and reports it as applied only if the board agrees.
   *
   * The two firmwares differ here in a way that a single implementation would
   * have to lie about, so this branches and says which it is doing:
   *
   *  - **Betaflight** confirms the value in the reply to the set itself. The
   *    reply *is* the read-back, and a set whose reply disagrees with what was
   *    asked for is recorded as not applied — the board is the authority on
   *    what it holds, not the request.
   *  - **INAV** answers an empty acknowledgement that carries no value at all.
   *    So the write is recorded as unconfirmed and a *separate read* is issued;
   *    `applied` becomes true only when that read agrees. An ACK that is
   *    mistaken for agreement is the exact failure the four-fact discipline
   *    exists to prevent, and it is easier to make here than anywhere else in
   *    this app because the ACK looks like success.
   */
  async write(name: string, text: string): Promise<void> {
    const trimmed = name.trim();
    if (trimmed === '') return;
    const commands = this.commands;
    const atMs = this.clock();
    const before = this.state.settings.find((s) => s.name === trimmed)?.value ?? null;
    const refuse = (writeRefusal: string): void => {
      this.record({ name: trimmed, value: before, refusal: null, info: null, atMs, applied: false, before, writeRefusal });
    };
    if (commands === null) {
      refuse(this.noCommandsReason());
      return;
    }
    // The armed gate, before a frame is spent. The board enforces this itself
    // for the flash write, but a *set* on either firmware is not refused while
    // armed — it would simply be overwritten by the flight controller's own
    // configuration handling, so the honest thing is to refuse it here and say
    // why rather than to send it and let a person believe it took.
    if (this.state.live.stale || this.state.live.armed !== 'disarmed') {
      refuse(
        this.state.live.stale
          ? 'the armed state has gone stale, and a stale state is not a disarmed one'
          : 'the aircraft is armed',
      );
      return;
    }
    if (commands.encoding === 'text') {
      try {
        const payload = await this.client.requestV2(
          commands.write,
          encode(`${trimmed} = ${text.trim()}`),
        );
        const echoed = parseSetting(payload);
        this.record({
          name: trimmed,
          value: echoed.value,
          refusal: null,
          info: null,
          atMs,
          applied: echoed.value === text.trim(),
          before,
          writeRefusal:
            echoed.value === text.trim()
              ? null
              : `the board answered ${echoed.value}, not ${text.trim()}`,
        });
      } catch (error) {
        refuse(error instanceof MspRefusal ? 'the board refused the write' : message(error));
      }
      return;
    }
    // INAV: the value goes as its native width, which means the type has to be
    // known, which means the description has to have been read.
    const kind = this.inavTypes.get(trimmed);
    const info = this.state.settings.find((s) => s.name === trimmed)?.inavInfo ?? null;
    if (kind === undefined || info === null) {
      refuse('this app has no description for it, and INAV states a value\'s width only in the description');
      return;
    }
    const encoded = encodeInavValue(kind, text, { min: info.min, max: info.max });
    if ('refuses' in encoded) {
      refuse(encoded.refuses);
      return;
    }
    try {
      const nameBytes = encode(`${trimmed}\0`);
      const payload = new Uint8Array(nameBytes.length + encoded.bytes.length);
      payload.set(nameBytes, 0);
      payload.set(encoded.bytes, nameBytes.length);
      await this.client.requestV2(commands.write, payload);
      // The ACK said the board understood. It did not say what it holds, so the
      // write is unconfirmed and the read is what decides.
      this.record({ name: trimmed, value: before, refusal: null, info: null, atMs, applied: false, before, writeRefusal: null });
      await this.lookup(trimmed);
      const after = this.state.settings.find((s) => s.name === trimmed)?.value ?? null;
      const confirmed = after !== null && Math.abs(Number(after) - Number(text.trim())) < 1e-6;
      this.record({
        name: trimmed,
        value: after,
        refusal: null,
        info: null,
        atMs: this.clock(),
        applied: confirmed,
        before,
        writeRefusal: confirmed ? null : `the board still reads ${after ?? 'nothing'}`,
      });
    } catch (error) {
      refuse(error instanceof MspRefusal ? 'the board refused the write' : message(error));
    }
  }

  /**
   * Writes the running configuration to the board's flash — the separate act.
   *
   * Never implied by a write: a set lands in RAM on both firmwares, and losing
   * the battery undoes it. Both firmwares refuse this while armed in their own
   * code, so the gate here is the second of two rather than the only one.
   */
  async save(): Promise<void> {
    const at = this.clock();
    if (this.clock() - (this.lastArmedAtMs ?? -Infinity) > STALE_MS || this.state.live.armed !== 'disarmed') {
      this.log(
        'error',
        this.state.live.stale
          ? 'not saving: the armed state has gone stale, and a stale state is not a disarmed one'
          : 'not saving: the aircraft is armed',
      );
      return;
    }
    try {
      await this.client.request(MSP_EEPROM_WRITE);
      this.log('info', `the board wrote its configuration to flash at ${new Date(at).toISOString()}`);
      this.patch({ savedAtMs: at });
    } catch (error) {
      this.log('warn', `the board did not save: ${message(error)}`);
    }
  }

  /** The value INAV answered with, decoded at the width its description
   *  reported. Null when either is missing — which is not zero. */
  private readTypedValue(name: string, payload: Uint8Array): string | null {
    const kind = this.inavTypes.get(name);
    if (kind === undefined) return null;
    if (inavValueSize(kind) === null) return null;
    const decoded = decodeInavValue(kind, payload);
    return decoded === null ? null : String(decoded);
  }

  private noCommandsReason(): string {
    const variant = this.state.identity?.variant.variant ?? 'an unidentified firmware';
    return `this app has no settings commands for a board calling itself ${variant}`;
  }

  async close(): Promise<void> {
    this.client.close();
    await this.transport.close();
  }

  private async read<T>(command: number, parse: (payload: Uint8Array) => T): Promise<T | null> {
    try {
      return parse(await this.client.request(command));
    } catch {
      // Silence from one command is not a failure of the connection. MSP
      // answers a command it does not know with nothing at all, so this is the
      // ordinary way a board says "I do not have that".
      return null;
    }
  }

  /** The three fields a *read* has nothing to say about default rather than
   *  being repeated at eleven call sites, where one of them would eventually be
   *  given the wrong value. A read is not a write, so it neither confirms one
   *  nor refuses one; `null` says exactly that and `false` would not. */
  private record(setting: Omit<ForeignSetting, 'applied' | 'writeRefusal' | 'before' | 'inavInfo'> &
    Partial<Pick<ForeignSetting, 'applied' | 'writeRefusal' | 'before' | 'inavInfo'>>): void {
    const full: ForeignSetting = {
      applied: null,
      writeRefusal: null,
      before: null,
      inavInfo: null,
      ...setting,
    };
    const others = this.state.settings.filter((item) => item.name !== full.name);
    this.patch({ settings: [...others, full].sort((a, b) => a.name.localeCompare(b.name)) });
  }

  private log(level: ForeignEvent['level'], text: string): void {
    this.patch({ events: [...this.state.events, { atMs: this.clock(), level, text }].slice(-100) });
  }

  private patch(change: Partial<ForeignSnapshot>): void {
    this.state = { ...this.state, ...change };
    for (const listener of this.listeners) listener();
  }
}

function encode(text: string): Uint8Array {
  return new TextEncoder().encode(text);
}

function message(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}
