# Protocol layer

`aerial_kit.comms` is the Python boundary between a program and the radios,
flight controllers and vehicles it talks to. It owns framing and protocol
semantics; command policies, estimators and airframe dynamics stay above this
layer.

## Layers

```text
application / CLI / mission script
              |
           clients                 typed operations and callbacks
              |
            codecs                 CRSF, AKP, MAVLink record framing
              |
           framing                 stream resynchronisation and reassembly
              |
          transports               USB serial, TCP, UDP, memory
```

Each layer has one job:

| layer | responsibility |
| --- | --- |
| transport | move byte arrays, report timeouts, reconnect after a serial failure |
| framing | find frame boundaries in a byte stream and reject bad lengths/checksums |
| codec | encode and decode protocol records without performing side effects |
| client | correlate requests and responses, expose telemetry callbacks, enforce write policy |

The dependency direction is downward only. A codec does not open a port, a
transport does not know a command number, and a high-level client does not
carry a second copy of a wire layout.

## Protocols

### CRSF / ELRS

CRSF is the control and telemetry protocol between an ELRS transmitter module, a
receiver and the flight controller. RC channel frames are fixed at 150 Hz by
default in `CrsfRadio`; telemetry is decoded incrementally. The 16 packed 11-bit
channels, telemetry frames, device information and parameter tree are validated
against ExpressLRS 4.1.0.

The host must be able to send sticks while receiving telemetry without blocking
either direction. A stalled host stops producing RC frames; the receiver or
flight controller then applies its own configured failsafe.

### Aerial Kit protocol (AKP)

AKP is the configuration and diagnostics protocol implemented by the flight
controller. Its frame is:

```text
AA 55  version  command  length  payload  crc16le
```

CRCs cover the version, command, length and payload. Replies set the top bit of
the command. Command `0x01` through `0x16` covers identity, parameters,
telemetry, logs, RC channels, sensors, outputs, preflight, calibration,
missions, performance and motor telemetry.

Typed clients surface refusals from the firmware instead of retrying them.
Writes require an explicit `allow_write=True`; construction of a client alone
never changes device state.

### MAVLink

MAVLink v2 is the wire protocol for PX4 and ArduPilot. The core codec needs no
external package. `pymavlink` is an optional dependency used for broader dialect
support and cross-checking vectors.

The dependency-free codec covers heartbeat, attitude, position and velocity,
GPS, battery/status, servo and RC telemetry, parameters, commands and the INT
mission-item exchange. It writes MAVLink v2 and reads both v2 and older v1
frames. `PymavlinkDialect` is the optional escape hatch for messages outside
that set; it imports pymavlink only when instantiated.

Vehicle commands, parameter writes, mission writes and setpoints are blocked by
default. A read-only client can heartbeat, identify the vehicle, request
telemetry and download parameters/missions. Mutating operations require both
`allow_write=True` and a success acknowledgement before they are reported as
applied.

### MSP

`aerial_kit.comms.msp` speaks Betaflight/INAV-style MSP over USB serial. `Msp`
remains the query-only compatibility client. `MspClient` adds typed
`set_setting`, `save` and `set_raw_rc` methods, each requiring
`allow_write=True` at the call site.

The `ak fc` command auto-detects AKP or Betaflight MSP on the same serial port
and lowers both to one status/config surface. Aerial Kit parameters have
indices and can be enumerated. MSP has no command that lists Betaflight
settings, so Betaflight values are addressed by exact name and a write's reply
is its read-back. `MSP_EEPROM_WRITE` is a separate save operation.

`MSP_STATUS` has no receiver-link-live field. The shared MSP state decoder
therefore reports `link_live=None`; a successful MSP response proves the flight
controller is reachable, not that its receiver is linked. `ak fc rc` takes a
fresh channel observation, while `ak fc preflight` decodes every Betaflight
arming-disable bit. The `failsafe` and `rx_failsafe` bits make preflight fail.

`MSP_SET_RAW_RC` is exposed as a low-level, opt-in operation because Betaflight
uses it only when MSP is the receiver input or when MSP override is enabled.
The protocol client cannot infer that configuration from a successful write,
so it makes no claim that raw RC controls an arbitrary Betaflight receiver
setup. The normal live-control path remains CRSF through `ak radio`.

## What runs over what

| route | transport | carried protocols |
| --- | --- | --- |
| host to ELRS transmitter module | USB CDC or USB-UART | CRSF |
| ELRS transmitter to receiver | RF, opaque to this layer | CRSF-compatible control/telemetry |
| receiver to flight controller | UART | CRSF |
| host to AK Firmware flight controller | USB serial | AKP |
| host to Betaflight/INAV flight controller | USB serial | MSP |
| host to simulator or bridge | TCP or UDP | AKP, MAVLink |
| host to PX4/ArduPilot companion link | serial, TCP or UDP | MAVLink |
| host to AK Firmware FC through ELRS | RF via CRSF envelopes | AKP tunnel plus RC |
| tests | memory/loopback | any supported protocol |

## Aerial Kit over the radio

ELRS remains the RF waveform. AKP is carried inside CRSF's MSP envelope:

| direction | CRSF type | nominal payload budget |
| --- | --- | --- |
| uplink request/write | `0x7A` / `0x7C` | 8 bytes |
| downlink response | `0x7B` | 58 bytes |

AKP frames are segmented because an AKP frame can be much larger than one CRSF
frame. The provisional tunnel header is:

```text
A1  session  seq_flags  total_length  chunk...
```

`seq_flags` uses the low six bits for sequence, bit 6 for first segment and bit
7 for last. `total_length` is a big-endian 16-bit length. The default tunnel
chunks are three AKP bytes uplink and 49 downlink, leaving the five-byte tunnel
header inside the nominal MSP payload. A receiver accepts one active session,
deduplicates identical sequence numbers, rejects conflicting duplicates and
metadata, and requires both the first and final segment. The radio scheduler
gives RC and attitude telemetry priority; AKP traffic is rate-limited and must
never starve either.

The pinned ExpressLRS 4.1.0 source forwards these CRSF frames as opaque
messages: the handset router sends unknown or flight-controller-addressed
frames to `TXOTAConnector`, and `DataUlReceiveComplete` hands received
uplink frames back to the receiver router. The source evidence is
`src/lib/Handset/CRSFHandset.cpp`, `src/lib/tx-crsf/TXOTAConnector.cpp`,
`src/src/rx_main.cpp`, and `src/lib/rx-crsf/RXOTAConnector.cpp`. This makes
simultaneous RC and MSP-envelope AKP viable; Airport serial passthrough remains
the fallback only if a future receiver configuration stops forwarding MSP.

## Safety rules

- No hardware access happens during import or client construction.
- Opening a transport does not transmit.
- Writes, calibration, output tests, flashing and vehicle commands are opt-in
  methods and covered by refusal tests.
- An armed-state refusal from AKP is returned as a typed error and is never
  retried.
- Betaflight setting and save operations are refused before transmission while
  the reported armed bit is set, are never retried, and require both the
  library's `allow_write=True` and the CLI's `--write`.
- MAVLink write methods require `allow_write=True`; acknowledgements are
  correlated by command and sequence.
- A timeout is not permission to repeat a mutation. Only read operations retry.
- CRSF RC generation must fail safe by stopping frames, not by manufacturing
  neutral sticks indefinitely.
- `ak radio teleop` starts with an armed-channel-low frame, requires both
  `--write` and `--confirm-arm`, waits for Enter and a low-throttle arm hold,
  and attempts a final disarmed frame on timeout, Ctrl-C, panic or transport
  failure. A sent arm request is not evidence that the flight controller armed.

## Verification boundary

Protocol vectors are generated from source definitions and checked without
hardware. Serial reconnect, TCP/UDP timeouts, packet loss, CRSF segmentation,
MAVLink request/response handling and AKP refusal paths are exercised with
memory transports or fake devices.

The MAVLink codec is cross-checked against `pymavlink==2.4.49` for every
supported message in both directions. The reference-built fake vehicle is run
over both memory and UDP, including identity, telemetry and the complete
parameter-list exchange.

Nothing in this layer claims a real radio link, flight controller or vehicle
has been tested. Hardware bench procedures remain a separate checklist and
must include a dummy load or antenna, lowest transmit power, props off, and
explicit operator approval before any RF or motor action.
