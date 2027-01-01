import type { Transport, TransportInfo } from '../transport/types';
import {
  MAV_CMD_SET_MESSAGE_INTERVAL,
  MAVLINK_MESSAGES,
  MavResult,
  MavlinkClient,
  MavProtocolError,
  attitudeOf,
  bytesBeyondTable,
  autopilotVersionOf,
  commandAckOf,
  globalPositionOf,
  gpsOf,
  heartbeatOf,
  mavLayout,
  paramValueOf,
  rcChannelsOf,
  servoOutputOf,
  statusTextOf,
  sysStatusOf,
  vfrHudOf,
  type MavAttitude,
  type MavAutopilotVersion,
  type MavCommandAck,
  type MavGlobalPosition,
  type MavGps,
  type MavHeartbeat,
  type MavIssue,
  type MavParamValue,
  type MavRcChannels,
  type MavServoOutput,
  type MavStatusText,
  type MavSysStatus,
  type MavVfrHud,
  type MavlinkFrame,
} from '../protocol/mavlink';
import type { ArmedState } from './types';

/**
 * A vehicle, listened to — and the one foreign family this app can write to.
 *
 * The third foreign board, and the one with the most ways to hurt somebody. MSP
 * has no write this app would want; MAVLink has all of them. `COMMAND_LONG`
 * carries `MAV_CMD_COMPONENT_ARM_DISARM`, `MAV_CMD_NAV_TAKEOFF` and
 * `MAV_CMD_DO_SET_HOME`, `PARAM_SET` writes a parameter the running autopilot
 * acts on, and a mission upload can fly an aircraft to a place it was not going.
 *
 * **This class used to have no method that could express any of those three,
 * and that type-level guarantee was given up on purpose** — the same overturn,
 * on the same day, as `MspBoard`'s. `PARAM_SET` is now one of the things it can
 * send, and the other two are still not: there is no `command()` and no way to
 * reach `COMMAND_LONG` with a command of the caller's choosing. The list of
 * methods is asserted by a test, so what is left is a list rather than an
 * absence, and a test that fails if it grows. What it can do is exactly:
 *
 *   - **listen.** The vehicle talks on its own; this class keeps what it says.
 *   - **`readParameters()`** — `PARAM_REQUEST_LIST`, which unlike MSP really
 *     does enumerate a parameter table.
 *   - **`requestStream()`** — ask the vehicle to change a telemetry rate. This
 *     changes what the vehicle *says*, never what it does.
 *   - **`writeParameter()`** — the one that changes how it flies.
 *
 * **The gate on `writeParameter` is this app's own, and that is a correction
 * rather than a choice.** The sentence that used to stand here — "ArduPilot
 * refuses one while armed" — is false, and it was checked against the pinned
 * sources rather than believed. `armed` does not appear anywhere in
 * `upstream/ardupilot-4.7.1/libraries/GCS_MAVLink/GCS_Param.cpp`, nor in
 * `upstream/px4-1.17.0/src/modules/mavlink/mavlink_parameters.cpp`. ArduPilot's
 * `handle_param_set` gates on a per-parameter `allow_set_via_mavlink` flag and
 * on nothing else, and PX4's gates on the declared type matching the one it
 * holds. Neither looks at whether the aircraft is flying. So a `PARAM_SET` sent
 * to an armed ArduPilot is a write the vehicle will *take*, and the only thing
 * between this app and that is this file. Everything that follows from that is
 * in `writeParameter`'s own comment.
 *
 * There is also **no separate save, and the command that looks like one is a
 * wipe.** ArduPilot persists on set; the only storage command it accepts is
 * `MAV_CMD_PREFLIGHT_STORAGE` with `param1 == 2`, which is `AP_Param::erase_all()`.
 * This app has no method that could send it.
 */

/** The same bound the other two families use. A heartbeat that stopped arriving
 *  is not a vehicle that disarmed. */
const STALE_MS = 2000;

export interface MavLive {
  readonly heartbeat: MavHeartbeat | null;
  readonly attitude: MavAttitude | null;
  readonly position: MavGlobalPosition | null;
  readonly gps: MavGps | null;
  readonly sysStatus: MavSysStatus | null;
  readonly vfrHud: MavVfrHud | null;
  readonly rc: MavRcChannels | null;
  readonly servos: MavServoOutput | null;
  /** The vehicle's own messages, newest last, bounded. */
  readonly status: readonly MavStatusText[];
  readonly armed: ArmedState;
  readonly lastSeenMs: number | null;
  readonly stale: boolean;
}

/** One parameter, as the vehicle reported it. */
export interface MavParameter {
  readonly id: string;
  readonly value: number;
  readonly type: number;
  readonly index: number;
  readonly atMs: number;
}

/**
 * One parameter write, and what became of it.
 *
 * The four-fact discipline, on a vehicle that does not help. A `PARAM_SET` is
 * answered by an ordinary `PARAM_VALUE` — the same message the vehicle streams
 * on its own — so there is no acknowledgement to read and no correlation to
 * make. The only thing that can establish a write landed is the vehicle's own
 * next word on that parameter, and that is what `outcome` records:
 *
 *  - `pending` — sent; the vehicle has not said anything about it yet.
 *  - `agreed` — a `PARAM_VALUE` for this id arrived carrying the value that was
 *    written. This is the only outcome that means the write took.
 *  - `disagreed` — a `PARAM_VALUE` for this id arrived carrying a *different*
 *    value. The vehicle answered and the answer was no, whether it meant to or
 *    not; a read-only parameter on ArduPilot goes down exactly this path, since
 *    `handle_param_set` sends the old value back rather than an error.
 *  - `refused` — this app did not send it, and `detail` says why.
 */
export interface MavWrite {
  readonly id: string;
  readonly value: number;
  readonly type: number;
  readonly sentAtMs: number;
  /** What the vehicle held before, from the read that preceded the write. Null
   *  when no read happened, which is itself a fact worth showing. */
  readonly before: number | null;
  readonly outcome: 'pending' | 'agreed' | 'disagreed' | 'refused';
  readonly detail: string | null;
}

/** A caller waiting on the `PARAM_VALUE` that decides a write. */
interface MavWriteWaiter {
  readonly id: string;
  readonly settle: () => void;
}

export interface MavEvent {
  readonly atMs: number;
  readonly level: 'info' | 'warn' | 'error';
  readonly text: string;
}

/** A message the vehicle is streaming, whether or not this app can read it. */
export interface MavSeenMessage {
  readonly msgid: number;
  readonly name: string | null;
  readonly count: number;
}

/**
 * A stream-rate request, and what the vehicle said about it.
 *
 * A `COMMAND_ACK` is not agreement: it carries a `MAV_RESULT`, and a vehicle
 * that understands `COMMAND_LONG` and refuses the command inside it answers
 * `unsupported` with every appearance of having answered. So the request and
 * the answer are kept together, and `outcome` is the only place the two meet.
 *
 * The three ways a request can end are deliberately distinct:
 *
 *  - `pending` — sent, and nothing has come back yet.
 *  - a `MAV_RESULT` name — an ack arrived. `accepted` is the only one of these
 *    that means the vehicle agreed to change what it sends.
 *  - `unanswered` — a later request replaced this one and no ack ever arrived
 *    for it. That is not a refusal, and showing it as one would be a different
 *    lie from the one this replaces.
 */
export interface MavStreamRequest {
  readonly msgid: number;
  readonly hz: number;
  /** The command it was sent as. Always `MAV_CMD_SET_MESSAGE_INTERVAL`, since
   *  that is the only one this app can put on the wire. */
  readonly command: number;
  readonly sentAtMs: number;
  readonly outcome: string;
  /** The raw `MAV_RESULT` code, once one arrived. */
  readonly result: number | null;
}

export interface MavSnapshot {
  readonly phase: 'closed' | 'opening' | 'listening' | 'ready' | 'failed';
  readonly failure: string | null;
  readonly transport: TransportInfo;
  readonly identity: MavHeartbeat | null;
  /** From `AUTOPILOT_VERSION`, when the vehicle sends one. Absent is normal:
   *  not every autopilot streams it and none of them streams it unasked. */
  readonly firmware: MavAutopilotVersion | null;
  readonly live: MavLive;
  readonly parameters: readonly MavParameter[];
  readonly reading: { readonly done: number; readonly total: number } | null;
  readonly acks: readonly MavCommandAck[];
  readonly streamRequests: readonly MavStreamRequest[];
  /** Parameter writes, newest last. The read-back is the only thing that makes
   *  one of these `agreed`, so this is where the four-fact discipline lives on
   *  this family. */
  readonly writes: readonly MavWrite[];
  readonly events: readonly MavEvent[];
  readonly seen: readonly MavSeenMessage[];
  readonly counts: {
    readonly frames: number;
    readonly issues: number;
    readonly unread: number;
    readonly signed: number;
    readonly sent: number;
  };
}

/**
 * What this connection cannot establish, stated rather than implied.
 *
 * Same discipline as the other two workspaces. The first line is the one that
 * matters most, because MAVLink is the protocol where a configurator *could*
 * do almost anything.
 */
export const MAV_LIMITATIONS: readonly string[] = [
  'This app sends exactly three messages — a parameter-list request, a telemetry-rate request and a parameter write — and has no way to arm, change a flight mode, upload a mission or run an arbitrary command. MAVLink can do all four; this app does not.',
  '**A parameter write here is gated by this app and not by the vehicle.** Neither ArduPilot 4.7.1 nor PX4 1.17.0 refuses PARAM_SET while armed — checked in the pinned sources, and the sentence that used to stand here said the opposite. So the armed gate is this app\'s own rule, read from the heartbeat and refused while armed, while unknown and while stale; it is not the vehicle protecting itself.',
  'A parameter write is persisted by ArduPilot as it is set, so there is no separate save here and none is needed. The command that looks like one, MAV_CMD_PREFLIGHT_STORAGE with param1=2, does not save — it calls AP_Param::erase_all(). This app never sends it.',
  'A stream-rate request is a write to the vehicle. It changes what the vehicle reports, never how it flies.',
  'The armed state is the heartbeat\'s own word and goes stale after 2 s. A stale state is shown as unknown, never as disarmed.',
  // The count is derived rather than typed. It said "twelve" while the table
  // held fifteen — a number in a sentence that nothing checked, which is the
  // same rot the app's own `MAV_LIMITATIONS` was opened to stop. Derived, it
  // cannot disagree with the table it describes.
  `This app carries definitions for ${MAVLINK_MESSAGES.length} messages. Anything else the vehicle streams is counted and named as unread rather than guessed at — MAVLink's checksum needs a per-message constant that is not on the wire, so a message this app does not carry cannot be verified and will not be parsed.`,
  'Nothing here has been run against a physical vehicle. It is verified against the repository\'s own ArduPilot stand-in and against frames built by pymavlink, the reference implementation.',
];

export class MavBoard {
  private readonly client: MavlinkClient;
  private readonly listeners = new Set<() => void>();
  private state: MavSnapshot;
  private readonly clock: () => number;
  private readonly linkAlreadyOpen: boolean;
  private lastArmedAtMs: number | null = null;
  private status: MavStatusText[] = [];
  private acks: MavCommandAck[] = [];
  private streamRequests: MavStreamRequest[] = [];
  private writes: MavWrite[] = [];
  /** Callers waiting on a `PARAM_VALUE` that decides a write. Resolved by
   *  `onParamValue`, which is where the agreement test lives. */
  private writeWaiters: MavWriteWaiter[] = [];
  /** Parameters by name, so a second pass that answers out of order cannot
   *  duplicate a row. */
  private readonly byId = new Map<string, MavParameter>();
  private paramCount = 0;
  private reading = false;
  /** The system id this connection is following, fixed by the first heartbeat.
   *  A second vehicle on the same wire is reported, not merged. */
  private systemId: number | null = null;
  /** Issue kinds already reported, so a loose cable does not produce a thousand
   *  identical lines. */
  private readonly issuesSeen = new Set<MavIssue['kind']>();
  /** Message ids whose frames carry fields past this app's definition of them,
   *  reported once each for the same reason. */
  private readonly beyondSeen = new Set<number>();

  constructor(
    private readonly transport: Transport,
    options: {
      readonly now?: () => number;
      readonly heartbeatMs?: number;
      /** The link is already open — detection had to listen for the heartbeat
       *  before this class could be chosen. See `AerialKitSessionOptions`. */
      readonly linkAlreadyOpen?: boolean;
      /** Bytes detection already heard, fed through the same decoder rather
       *  than trusted as a summary. Without this the board waits up to a whole
       *  heartbeat period for the vehicle to come round again. */
      readonly replay?: readonly Uint8Array[];
    } = {},
  ) {
    this.clock = options.now ?? (() => Date.now());
    this.linkAlreadyOpen = options.linkAlreadyOpen ?? false;
    this.state = {
      phase: 'closed',
      failure: null,
      transport: transport.info,
      identity: null,
      firmware: null,
      live: {
        heartbeat: null, attitude: null, position: null, gps: null,
        sysStatus: null, vfrHud: null, rc: null, servos: null,
        status: [], armed: 'unknown', lastSeenMs: null, stale: true,
      },
      parameters: [],
      reading: null,
      acks: [],
      streamRequests: [],
      writes: [],
      events: [],
      seen: [],
      counts: { frames: 0, issues: 0, unread: 0, signed: 0, sent: 0 },
    };
    this.client = new MavlinkClient(transport, {
      heartbeatMs: options.heartbeatMs ?? 3000,
    });
    this.client.onFrame((frame) => this.onFrame(frame));
    // A refused frame is not a frame, so `onFrame` never sees it. Without this
    // the counters would sit still exactly when the link went bad.
    this.client.onIssue((issue) => this.onIssue(issue));
    if (options.replay !== undefined) this.client.replay(options.replay);
  }

  get snapshot(): MavSnapshot {
    return this.state;
  }

  subscribe(listener: () => void): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /**
   * Opens the link and waits to be spoken to.
   *
   * There is no probe and nothing is transmitted. A vehicle heartbeats unasked,
   * and until one arrives this app does not know the system id a request would
   * have to be addressed to — so the only correct way to start a MAVLink
   * conversation is to listen for it.
   */
  async open(): Promise<void> {
    this.patch({ phase: 'opening', failure: null });
    try {
      if (!this.linkAlreadyOpen) await this.transport.open();
      this.patch({ phase: 'listening' });
      const heartbeat = await this.client.waitForHeartbeat();
      this.onHeartbeat(heartbeat);
      this.patch({ phase: 'ready' });
      this.log(
        'info',
        `${heartbeat.autopilotName} on a ${heartbeat.typeName}, system ${heartbeat.systemId} — ` +
          `MAVLink v${heartbeat.framing}, ${heartbeat.armed ? 'ARMED' : 'disarmed'}`,
      );
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      this.patch({ phase: 'failed', failure: message });
      this.log('error', message);
    }
  }

  /**
   * Reads the parameter table.
   *
   * `PARAM_REQUEST_LIST` is answered one parameter at a time, and a vehicle
   * with six hundred of them answers six hundred times. So this resolves when
   * the count the vehicle itself reported has been reached, when nothing new
   * has arrived for a while, or when the deadline passes — and reports which of
   * those happened rather than claiming a complete table either way.
   */
  async readParameters(timeoutMs = 4000): Promise<void> {
    if (this.state.phase !== 'ready') return;
    this.byId.clear();
    this.paramCount = 0;
    this.reading = true;
    this.patch({ parameters: [], reading: { done: 0, total: 0 } });
    try {
      this.client.requestParameterList();
      this.patch({ counts: { ...this.counts(), sent: this.client.stats.sent } });
    } catch (error) {
      this.reading = false;
      this.patch({ reading: null });
      this.log('warn', error instanceof Error ? error.message : String(error));
      return;
    }

    const deadline = this.clock() + timeoutMs;
    let lastCount = 0;
    let quietSince = this.clock();
    while (this.clock() < deadline) {
      await new Promise((resolve) => setTimeout(resolve, 50));
      if (this.byId.size !== lastCount) {
        lastCount = this.byId.size;
        quietSince = this.clock();
        continue;
      }
      // The vehicle said how many there are, and it has now sent them all.
      if (this.paramCount > 0 && this.byId.size >= this.paramCount) break;
      // Or it has stopped answering. Half a table is worth showing and worth
      // labelling as half, which is what `reading` carries.
      if (this.byId.size > 0 && this.clock() - quietSince > 1000) break;
    }

    this.reading = false;
    this.patch({ reading: null });
    const done = this.byId.size;
    if (this.paramCount > 0 && done < this.paramCount) {
      this.log('warn', `the vehicle listed ${this.paramCount} parameters and sent ${done}`);
    } else {
      this.log('info', `read ${done} parameters`);
    }
  }

  /**
   * Asks the vehicle to stream one message at a rate. A write, and named one.
   *
   * The log line says the request was *sent*, not that it was granted, because
   * those are different facts and only the vehicle knows the second one. What
   * it says about that arrives as a `COMMAND_ACK` and is recorded against this
   * request in `streamRequests` — see `onCommandAck`.
   */
  requestStream(msgid: number, hz: number): void {
    try {
      this.client.requestMessageInterval(msgid, hz);
    } catch (error) {
      this.log('warn', error instanceof Error ? error.message : String(error));
      return;
    }
    // A second request supersedes the first: whatever the vehicle answers next
    // is an answer to this one. The earlier request is marked as never answered
    // rather than left looking as though it is still waiting, and rather than
    // being quietly deleted — an unanswered request is a fact about the link.
    this.streamRequests = this.streamRequests.map((request) =>
      request.outcome === 'pending' ? { ...request, outcome: 'unanswered' } : request,
    );
    this.streamRequests = [
      ...this.streamRequests,
      {
        msgid,
        hz,
        command: MAV_CMD_SET_MESSAGE_INTERVAL,
        sentAtMs: this.clock(),
        outcome: 'pending',
        result: null,
      },
    ].slice(-20);
    this.patch({
      counts: { ...this.counts(), sent: this.client.stats.sent },
      streamRequests: this.streamRequests,
    });
    this.log('info', `asked for message ${msgid} at ${hz} Hz`);
  }

  /**
   * Sets one parameter, if this app is willing to and the vehicle agrees.
   *
   * **The gate is here because nobody else has one.** The vehicle will take a
   * `PARAM_SET` while flying — see this file's header for the two source reads
   * that establish it — so this is not a defence in depth, it is the whole
   * defence. It refuses, before a frame is spent:
   *
   *  - while the vehicle says it is **armed**, from its own heartbeat;
   *  - while that heartbeat is **stale**, because a heartbeat from four seconds
   *    ago is not evidence about the aircraft now, and stale is not disarmed;
   *  - while the armed state is **unknown**, which is the state before the
   *    first heartbeat and after a link that has gone quiet. An app that
   *    treats "I have not heard" as "it is on the ground" is an app that will
   *    eventually be wrong about that in the worst possible way.
   *
   * It also refuses a name it has never read. This is not caution for its own
   * sake: the write carries the parameter's **type**, PX4 silently drops a set
   * whose type disagrees with the one it holds, and the only honest source for
   * that byte is the `PARAM_VALUE` the vehicle itself sent. So a write needs a
   * read first, and a caller that has not read gets a refusal naming that
   * rather than a frame that quietly does nothing.
   *
   * There is **no separate save**. ArduPilot persists on set
   * (`vp->save(force_save)` in `GCS_Param.cpp`), so `applied` here means both
   * "the vehicle took it" and "it will survive the battery coming out" —
   * which is a different pair of facts from the MSP family, where they are two
   * acts and the second one is a button.
   */
  async writeParameter(id: string, value: number, timeoutMs = 2000): Promise<void> {
    const refusal = (detail: string): void => {
      this.writes = [...this.writes, {
        id, value, type: -1, sentAtMs: this.clock(), before: this.byId.get(id)?.value ?? null,
        outcome: 'refused' as const, detail,
      }].slice(-20);
      this.patch({ writes: this.writes });
      this.log('warn', `refused to write ${id}: ${detail}`);
    };

    if (this.state.phase !== 'ready') return refusal('the link is not ready');
    if (this.state.live.armed === 'armed') return refusal('the vehicle is armed');
    if (this.state.live.stale || this.state.live.lastSeenMs === null) {
      return refusal('the armed state is stale, and stale is not disarmed');
    }
    if (this.state.live.armed !== 'disarmed') return refusal('the armed state is unknown');

    const known = this.byId.get(id);
    if (known === undefined) {
      return refusal(
        `nothing has been read for ${id}, and the write has to carry the type the vehicle ` +
          'itself reported — read it first',
      );
    }

    try {
      this.client.writeParameter(id, value, known.type);
    } catch (error) {
      return refusal(error instanceof Error ? error.message : String(error));
    }

    const before = known.value;
    this.writes = [...this.writes, {
      id, value, type: known.type, sentAtMs: this.clock(), before, outcome: 'pending' as const,
      detail: null,
    }].slice(-20);
    this.patch({ writes: this.writes, counts: { ...this.counts(), sent: this.client.stats.sent } });
    this.log('info', `asked the vehicle to set ${id} to ${value} (it held ${before})`);

    // The vehicle answers with an ordinary `PARAM_VALUE`, indistinguishable from
    // one it streams on its own. So the wait is for *a* frame naming this
    // parameter, and the outcome is decided by what that frame carries — not by
    // the fact that one arrived. A timeout is not a refusal and is not an
    // agreement: the write stays `pending` and the screen says so.
    await new Promise<void>((resolve) => {
      const entry: MavWriteWaiter = {
        id,
        settle: () => {
          clearTimeout(timer);
          this.writeWaiters = this.writeWaiters.filter((item) => item !== entry);
          resolve();
        },
      };
      const timer = setTimeout(() => {
        this.writeWaiters = this.writeWaiters.filter((item) => item !== entry);
        this.log('warn', `no answer from the vehicle about ${id}; the write stands unresolved`);
        resolve();
      }, timeoutMs);
      this.writeWaiters.push(entry);
    });
  }

  /**
   * The vehicle's answer to the one command this app sends.
   *
   * The ack is filed in `acks` either way, because a table of what the vehicle
   * said is worth having. But it is also *read*, which is the part that was
   * missing: `MAV_RESULT` 0 is the only result that means the vehicle agreed,
   * and anything else is the vehicle declining a request this app had already
   * written down as made. Leaving that unsaid is how a configurator reports a
   * telemetry rate that never changed.
   *
   * `in progress` is the one non-zero result that is not a refusal: the vehicle
   * has taken the command and has not finished with it, so the request stays
   * pending and a later ack decides it.
   */
  private onCommandAck(ack: MavCommandAck): void {
    this.acks = [...this.acks, ack].slice(-20);
    if (ack.command !== MAV_CMD_SET_MESSAGE_INTERVAL) {
      this.patch({ acks: this.acks });
      return;
    }

    // The newest request still waiting. Nothing correlates an ack to a request
    // on the wire, but the command id does, and requests for the same command
    // are answered in the order they were sent.
    let index = -1;
    for (let i = this.streamRequests.length - 1; i >= 0; i--) {
      if (this.streamRequests[i]!.outcome === 'pending') {
        index = i;
        break;
      }
    }
    if (index < 0) {
      this.patch({ acks: this.acks });
      return;
    }

    const request = this.streamRequests[index]!;
    const inProgress = ack.result === MavResult.IN_PROGRESS;
    const outcome = inProgress ? 'pending' : ack.resultName;
    this.streamRequests = this.streamRequests.map((item, at) =>
      at === index ? { ...item, outcome, result: ack.result } : item,
    );
    this.patch({ acks: this.acks, streamRequests: this.streamRequests });

    if (inProgress) return;
    if (outcome === 'accepted') {
      this.log('info', `the vehicle accepted the request for message ${request.msgid} at ${request.hz} Hz`);
    } else {
      this.log(
        'warn',
        `the vehicle refused the request for message ${request.msgid} at ${request.hz} Hz: ` +
          `${outcome} (MAV_RESULT ${ack.result})`,
      );
    }
  }

  /**
   * A `PARAM_VALUE`: the vehicle's word on one parameter, and the only thing
   * that can settle a write.
   *
   * The comparison is against `Math.fround`, and that is not a detail. The wire
   * carries a float32 and the value a caller typed is a float64, so `0.1`
   * written and `0.1` read back are *different doubles* — comparing them
   * directly would report every write of a value without an exact binary
   * representation as `disagreed`. The vehicle holds the float32, so the
   * float32 is what the question is about.
   *
   * The newest pending write for this id is the one this settles, for the same
   * reason `onCommandAck` takes the newest: nothing on the wire correlates a
   * `PARAM_VALUE` to a `PARAM_SET`, so a second write to the same parameter
   * answers the second one.
   */
  private onParamValue(parameter: MavParamValue): void {
    if (parameter.paramId === '') return;
    let index = -1;
    for (let i = this.writes.length - 1; i >= 0; i--) {
      const write = this.writes[i]!;
      if (write.id === parameter.paramId && write.outcome === 'pending') {
        index = i;
        break;
      }
    }
    if (index < 0) return;

    const write = this.writes[index]!;
    const agreed = parameter.paramValue === Math.fround(write.value);
    const outcome: MavWrite['outcome'] = agreed ? 'agreed' : 'disagreed';
    const detail = agreed
      ? null
      : `the vehicle answered with ${parameter.paramValue}, not ${Math.fround(write.value)}`;
    this.writes = this.writes.map((item, at) =>
      at === index ? { ...item, outcome, detail } : item,
    );
    this.patch({ writes: this.writes });

    if (agreed) {
      this.log('info', `the vehicle set ${write.id} to ${write.value}`);
    } else {
      // A read-only parameter takes exactly this path on ArduPilot: its
      // `handle_param_set` sends the *old* value back rather than an error, so
      // "the vehicle answered and the answer was no" is the only honest way to
      // describe what happened.
      this.log('warn', `the vehicle did not take ${write.id} = ${write.value}: ${detail}`);
    }
    for (const waiter of [...this.writeWaiters]) {
      if (waiter.id === write.id) waiter.settle();
    }
  }

  /** Ages the armed state against the clock, so "stale" is a fact about time
   *  rather than about when a frame happened to arrive. */
  age(): void {
    if (this.lastArmedAtMs === null) return;
    const elapsed = this.clock() - this.lastArmedAtMs;
    const stale = elapsed > STALE_MS;
    const armed: ArmedState = stale ? 'unknown' : this.state.live.armed;
    if (
      stale === this.state.live.stale &&
      armed === this.state.live.armed &&
      this.state.live.lastSeenMs !== null
    ) {
      this.patch({ live: { ...this.state.live, lastSeenMs: elapsed } });
      return;
    }
    this.patch({ live: { ...this.state.live, lastSeenMs: elapsed, stale, armed } });
  }

  async close(): Promise<void> {
    this.client.close();
    await this.transport.close();
  }

  private counts(): MavSnapshot['counts'] {
    const stats = this.client.stats;
    return {
      frames: stats.frames,
      issues: stats.issues,
      unread: stats.unreadMessages,
      signed: stats.signed,
      sent: stats.sent,
    };
  }

  /** Returns false when the heartbeat came from a system this connection is
   *  not following, so the caller can decline to act on it. */
  private onHeartbeat(heartbeat: MavHeartbeat): boolean {
    if (this.systemId === null) {
      this.systemId = heartbeat.systemId;
      this.patch({ identity: heartbeat });
      return true;
    }
    if (heartbeat.systemId !== this.systemId) {
      // Two vehicles on one link. The screen would otherwise average them.
      this.log(
        'warn',
        `ignoring a heartbeat from system ${heartbeat.systemId}: this connection is following ` +
          `system ${this.systemId}, and two vehicles on one link cannot be told apart`,
      );
      return false;
    }
    this.patch({ identity: heartbeat });
    return true;
  }

  private onFrame(frame: MavlinkFrame): void {
    const counts = this.counts();
    const at = this.clock();

    if (frame.msgid === 0) {
      const heartbeat = heartbeatOf(frame);
      // A heartbeat from another system is a second vehicle on the wire.
      // `onHeartbeat` reports it and says no; this board follows one aircraft.
      if (!this.onHeartbeat(heartbeat)) {
        this.patch({ counts, seen: this.seenList() });
        return;
      }
      this.lastArmedAtMs = at;
      const was = this.state.live.armed;
      const now: ArmedState = heartbeat.armed ? 'armed' : 'disarmed';
      // A change of armed state is the single most consequential thing this
      // screen shows, so it gets a line of its own. Not on the first
      // heartbeat, which `open()` already announced.
      if (was !== 'unknown' && was !== now) {
        this.log('info', `the vehicle is now ${now.toUpperCase()}`);
      }
      this.patch({
        live: {
          ...this.state.live,
          heartbeat,
          armed: now,
          lastSeenMs: 0,
          stale: false,
        },
        counts,
        seen: this.seenList(),
      });
      return;
    }

    // Everything else is data, and a frame from another system's stream is not
    // this aircraft's.
    if (this.systemId !== null && frame.systemId !== this.systemId) {
      this.patch({ counts, seen: this.seenList() });
      return;
    }

    this.reportBeyondTable(frame);

    try {
      switch (frame.msgid) {
        case 30:
          this.patch({ live: { ...this.state.live, attitude: attitudeOf(frame) } });
          break;
        case 33:
          this.patch({ live: { ...this.state.live, position: globalPositionOf(frame) } });
          break;
        case 24:
          this.patch({ live: { ...this.state.live, gps: gpsOf(frame) } });
          break;
        case 1:
          this.patch({ live: { ...this.state.live, sysStatus: sysStatusOf(frame) } });
          break;
        case 74:
          this.patch({ live: { ...this.state.live, vfrHud: vfrHudOf(frame) } });
          break;
        case 65:
          this.patch({ live: { ...this.state.live, rc: rcChannelsOf(frame) } });
          break;
        case 36:
          this.patch({ live: { ...this.state.live, servos: servoOutputOf(frame) } });
          break;
        case 22: {
          const parameter = paramValueOf(frame);
          // An empty name is not a parameter. A vehicle that has not yet loaded
          // its table answers with one, and a row called "" would be a lie about
          // what it is called.
          if (parameter.paramId !== '') {
            this.paramCount = parameter.paramCount;
            this.byId.set(parameter.paramId, {
              id: parameter.paramId,
              value: parameter.paramValue,
              type: parameter.paramType,
              index: parameter.paramIndex,
              atMs: at,
            });
            this.patch({
              parameters: [...this.byId.values()].sort((a, b) => a.index - b.index),
              reading: this.reading
                ? { done: this.byId.size, total: parameter.paramCount }
                : this.state.reading,
            });
          }
          this.onParamValue(parameter);
          break;
        }
        case 253: {
          const text = statusTextOf(frame);
          this.status = [...this.status, text].slice(-100);
          this.patch({ live: { ...this.state.live, status: this.status } });
          break;
        }
        case 77:
          this.onCommandAck(commandAckOf(frame));
          break;
        case 148:
          this.patch({ firmware: autopilotVersionOf(frame) });
          break;
        default:
          break;
      }
    } catch (error) {
      // A message this app carries a definition for but could not read. That is
      // a bug here rather than a fault in the vehicle, and it is worth a line
      // rather than a crash.
      if (error instanceof MavProtocolError) this.log('warn', error.message);
      else throw error;
    }
    this.patch({ counts, seen: this.seenList() });
  }

  /** A frame the decoder refused.
   *
   *  Said once per kind rather than once per frame: a cable that has come loose
   *  produces thousands of checksum failures, and a thousand identical lines
   *  would bury the one that mattered. The running count is on the screen.
   */
  private onIssue(issue: MavIssue): void {
    this.patch({ counts: this.counts(), seen: this.seenList() });
    if (this.issuesSeen.has(issue.kind)) return;
    this.issuesSeen.add(issue.kind);
    const what =
      issue.kind === 'unknown-message'
        ? `a message this app has no definition for (id ${issue.msgid}) — its checksum cannot be checked, so it will not be read`
        : issue.kind === 'checksum'
          ? `a frame whose checksum did not match (message ${issue.msgid}) — a cable problem or a different protocol on the wire`
          : 'a frame with a flag this app does not implement, which it cannot parse';
    this.log('warn', `the vehicle sent ${what}`);
  }

  /** A frame that carries more than this app's copy of the dialect describes.
   *
   *  Not a fault and not a warning: the vehicle is simply newer than the table
   *  this app was built against, which MAVLink is designed to allow - see
   *  `bytesBeyondTable`. The message decodes from the fields this app knows,
   *  and this line says so once per message id so that a screen quietly missing
   *  a field has an explanation on it rather than a silence. Said once and at
   *  `info` for the same reason `onIssue` says its kinds once: a vehicle
   *  streaming at 50 Hz would otherwise write this line fifty times a second.
   */
  private reportBeyondTable(frame: MavlinkFrame): void {
    const beyond = bytesBeyondTable(frame);
    if (beyond === 0 || this.beyondSeen.has(frame.msgid)) return;
    this.beyondSeen.add(frame.msgid);
    this.log(
      'info',
      `${frame.name} carries ${beyond} bytes past this app's definition of it - ` +
        `fields its dialect added after the version this app knows. It is read ` +
        `from the first ${frame.structLength} bytes, and this app will not show ` +
        `what is in the rest.`,
    );
  }

  private seenList(): MavSeenMessage[] {
    const out: MavSeenMessage[] = [];
    for (const [msgid, count] of this.client.seen) {
      out.push({ msgid, name: mavLayout(msgid)?.name ?? null, count });
    }
    return out.sort((a, b) => b.count - a.count);
  }

  private log(level: MavEvent['level'], text: string): void {
    this.patch({ events: [...this.state.events, { atMs: this.clock(), level, text }].slice(-100) });
  }

  private patch(change: Partial<MavSnapshot>): void {
    this.state = { ...this.state, ...change };
    for (const listener of this.listeners) listener();
  }
}
