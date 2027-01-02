import { Button, Callout, Checkbox, FileInput, HTMLSelect, HTMLTable, ProgressBar } from '@blueprintjs/core';
import { useEffect, useMemo, useRef, useState } from 'react';
import { RELEASE, parseManifest, planDualRole, type DualRoleManifest, type DualRolePlan } from '../firmware/dual-role';
import {
  DUAL_ROLE_TARGET,
  FLASH_TARGETS,
  FlashInterrupted,
  flash,
  planFlash,
  type FlashPlan,
  type FlashProgress,
  type FlashTarget,
  type FlashTargetId,
  type ImageFile,
  type Loader,
} from '../firmware/flash';
import { Panel } from './panels';

const hexOffset = (n: number) => `0x${n.toString(16).padStart(5, '0')}`;
const bytesText = (n: number) => `${n.toLocaleString('en-US')} bytes`;
const errorText = (e: unknown) => (e instanceof Error ? e.message : String(e));

/** A chosen file's bytes (FileReader where `Blob.arrayBuffer` is missing). */
function readBytes(f: File): Promise<Uint8Array> {
  if (typeof f.arrayBuffer === 'function') return f.arrayBuffer().then((b) => new Uint8Array(b));
  return new Promise((resolve, reject) => {
    const r = new FileReader();
    r.onload = () => resolve(new Uint8Array(r.result as ArrayBuffer));
    r.onerror = () => reject(r.error ?? new Error(`could not read ${f.name}`));
    r.readAsArrayBuffer(f);
  });
}

type Choice = 'radio-dual' | FlashTargetId;

interface FlashAppProps {
  readonly serialAvailable: boolean;
  /** The ROM loader (esptool-js over Web Serial by default). */
  readonly makeLoader?: () => Promise<Loader>;
  /** Told while a write is running, so the page can keep it on screen. */
  readonly onBusyChange?: (busy: boolean) => void;
}

/**
 * Choose what to flash, check it, flash it. The Rev A3's normal image is one
 * file holding TX and RX; the diagnostic and single-role development images
 * are the build's own files (`.pio/build/<env>/`).
 */
export function FlashApp({ serialAvailable, makeLoader, onBusyChange }: FlashAppProps) {
  const [choice, setChoice] = useState<Choice>('radio-dual');
  const [busy, setBusy] = useState(false);

  useEffect(() => {
    onBusyChange?.(busy);
    if (!busy) return;
    const hold = (e: BeforeUnloadEvent) => {
      e.preventDefault();
      e.returnValue = '';
    };
    window.addEventListener('beforeunload', hold);
    return () => window.removeEventListener('beforeunload', hold);
  }, [busy, onBusyChange]);

  const target = FLASH_TARGETS.find((t) => t.id === choice);
  const common = { serialAvailable, makeLoader, busy, setBusy };

  return (
    <main className="page flash-page">
      <Panel title="Flash firmware" note="Aerial Kit ELRS USB TX Rev A3, over Web Serial">
        <div className="flash-row">
          <label htmlFor="flash-target">Firmware</label>
          <HTMLSelect id="flash-target" value={choice} disabled={busy}
            onChange={(e) => setChoice(e.currentTarget.value as Choice)}>
            <option value="radio-dual">TX + RX, one image (normal)</option>
            <option value="radio-diagnostic">Board diagnostic (RF off)</option>
            <optgroup label="Advanced: single-role development images">
              <option value="radio-tx">Transmitter (TX) only</option>
              <option value="radio-rx">Receiver (RX) only</option>
            </optgroup>
          </HTMLSelect>
        </div>
        <p className="bp5-text-muted small" style={{ margin: '8px 0 0' }}>
          This page flashes the ELRS USB TX Rev A3 radio module (ESP32-S3) only. Flight controllers
          (<code>FEATHER_F405</code>, <code>AERIALKIT_F405</code>, <code>AERIALKIT_GHF435</code> and{' '}
          <code>ESP32*</code>) are flashed with <code>dfu-util</code> or <code>idf.py</code>.
        </p>
      </Panel>
      {target === undefined
        ? <DualRoleFlash {...common} />
        : <BuildFilesFlash key={target.id} target={target} {...common} />}
    </main>
  );
}

interface StepProps {
  readonly serialAvailable: boolean;
  readonly makeLoader: FlashAppProps['makeLoader'];
  readonly busy: boolean;
  readonly setBusy: (busy: boolean) => void;
}

function DualRoleFlash(props: StepProps) {
  const { busy } = props;
  const [custom, setCustom] = useState<{ name: string; manifest: DualRoleManifest } | null>(null);
  const [manifestError, setManifestError] = useState<string | null>(null);
  const [file, setFile] = useState<ImageFile | null>(null);
  const [plan, setPlan] = useState<DualRolePlan | null>(null);
  const [checkError, setCheckError] = useState<string | null>(null);
  const manifest = custom?.manifest ?? RELEASE.manifest;
  const released = manifest.sha256 === RELEASE.manifest.sha256;

  useEffect(() => {
    setPlan(null);
    setCheckError(null);
    // A bad manifest must not leave the file checked against another one.
    if (file === null || manifestError !== null) return;
    let current = true;
    planDualRole(manifest, file).then(
      (p) => { if (current) setPlan(p); },
      (e) => { if (current) setCheckError(errorText(e)); });
    return () => { current = false; };
  }, [file, manifest, manifestError]);

  const pickImage = async (list: FileList | null) => {
    const f = list?.[0];
    if (f === undefined) return;
    setCheckError(null);
    setPlan(null);
    try {
      setFile({ name: f.name, bytes: await readBytes(f) });
    } catch (e) {
      setFile(null);
      setCheckError(`Could not read ${f.name}: ${errorText(e)}`);
    }
  };
  const pickManifest = async (list: FileList | null) => {
    const f = list?.[0];
    if (f === undefined) return;
    setManifestError(null);
    setCustom(null);
    try {
      setCustom({ name: f.name, manifest: parseManifest(new TextDecoder().decode(await readBytes(f))) });
    } catch (e) {
      setManifestError(errorText(e));
    }
  };

  return (
    <>
      <Panel title="One image, both roles" note={released ? `release ${RELEASE.id}` : 'not the released build'}>
        <p>
          This file puts both the transmitter and the receiver on the board. The <strong>SW2</strong> switch
          picks which one starts: move it, then unplug the board and plug it in again. The switch is only read at
          power-up, and changing role needs no reflash.
        </p>
        <p>
          The light tells you which one is running: <strong>TX is blue</strong> and blinks once at start,{' '}
          <strong>RX is green</strong> and blinks twice. The board marks the switch only “TX/RX”, not which position
          is which, so go by the light.
        </p>
        <dl className="flash-facts">
          <dt>Version</dt>
          <dd>{released ? `${RELEASE.name}, ${RELEASE.upstream}` : `from ${custom!.name}`}</dd>
          <dt>File</dt>
          <dd><code>{manifest.artifact}</code></dd>
          <dt>Size</dt>
          <dd>{bytesText(manifest.imageSize)}, written once at <code>0x0</code></dd>
          <dt>SHA-256</dt>
          <dd><code>{manifest.sha256}</code></dd>
        </dl>
        <details>
          <summary>Offsets and part hashes</summary>
          <div className="flash-scroll" tabIndex={0} role="region" aria-label="Image layout">
            <HTMLTable compact striped aria-label="Image layout" className="flash-layout">
              <thead><tr><th scope="col">part</th><th scope="col">offset</th><th scope="col">size</th></tr></thead>
              <tbody>
                {manifest.partitions.map((p) => (
                  <tr key={p.name}><th scope="row">{p.name}</th><td><code>{hexOffset(p.offset)}</code></td><td>{bytesText(p.size)}</td></tr>
                ))}
              </tbody>
            </HTMLTable>
          </div>
          <dl className="flash-facts">
            <dt>Bootloader</dt><dd><code>{manifest.bootloader.sha256}</code></dd>
            <dt>TX application</dt><dd><code>{manifest.applications.tx.sha256}</code></dd>
            <dt>RX application</dt><dd><code>{manifest.applications.rx.sha256}</code></dd>
          </dl>
        </details>
        <p>
          The image is not included in this page. Build it with{' '}
          <code>firmware/elrs-usb-tx-rev-a3/scripts/build.sh</code> (it appears in <code>dist/</code>) or use a
          copy you were given. Either way it is checked here before anything is written. A fresh build
          usually hashes differently from the release: give its manifest below too.
        </p>
        <FileInput fill disabled={busy} text={file?.name ?? 'Choose the .bin file…'}
          inputProps={{ accept: '.bin', 'aria-label': 'Dual-role image file' }}
          onInputChange={(e) => void pickImage((e.target as HTMLInputElement).files)} />
        <details>
          <summary>Advanced: check against your own build’s manifest</summary>
          <p>
            The hash then only shows the file matches that manifest, not that the build was ever tested.
          </p>
          <FileInput fill disabled={busy} text={custom?.name ?? 'Choose the .json manifest…'}
            inputProps={{ accept: '.json,application/json', 'aria-label': 'Manifest file' }}
            onInputChange={(e) => void pickManifest((e.target as HTMLInputElement).files)} />
          {(custom !== null || manifestError !== null) && (
            <Button small disabled={busy} onClick={() => { setCustom(null); setManifestError(null); }}>
              Use the released manifest
            </Button>
          )}
        </details>
        {manifestError !== null && <Callout intent="danger" role="alert">{manifestError}</Callout>}
        {checkError !== null && <Callout intent="danger" role="alert">{checkError}</Callout>}
      </Panel>

      {file !== null && manifestError === null && checkError === null && (
        <WritePanel {...props} target={DUAL_ROLE_TARGET} plan={plan} key={plan?.fileSha256 ?? 'checking'}
          acknowledge="I understand this erases binding and saved settings, and a 2.4 GHz antenna or 50 Ω load is fitted"
          done="TX and RX written and verified; the board was reset. If the light does not come on, unplug it and plug it in again."
          warning={(
            <>
              <p><strong>This replaces almost the whole 8 MB chip.</strong> It erases:</p>
              <ul>
                <li>binding (the UID or binding phrase) for both TX and RX</li>
                <li>saved radio settings and Wi-Fi details</li>
                <li>any firmware updates installed over Wi-Fi</li>
              </ul>
              <p>Note your binding phrase first; you will need to set it again. Only the last 56 KiB (crash dumps) is left alone.</p>
              <p>Fit the antenna before powering up in TX: a transmitter without a load can damage its amplifier.</p>
              <p>On a new board, flash the board diagnostic first.</p>
            </>
          )}>
          {plan !== null && plan.problems.length === 0 && (
            <p role="status">
              <strong>File verified:</strong> size and SHA-256 match {released ? `release ${RELEASE.id}` : custom!.name}.
            </p>
          )}
        </WritePanel>
      )}
    </>
  );
}

/** The diagnostic and single-role images: the files a PlatformIO build writes. */
function BuildFilesFlash({ target, ...props }: StepProps & { target: FlashTarget }) {
  const { busy } = props;
  const [files, setFiles] = useState<ImageFile[]>([]);
  const [readError, setReadError] = useState<string | null>(null);
  const plan = useMemo(() => (files.length > 0 ? planFlash(files) : null), [files]);
  const picks = useRef(0);

  const pick = async (list: FileList | null) => {
    if (list === null || list.length === 0) return;
    picks.current++;
    setReadError(null);
    try {
      setFiles(await Promise.all([...list].map(async (f) => ({ name: f.name, bytes: await readBytes(f) }))));
    } catch (e) {
      setFiles([]);
      setReadError(`Could not read the selected image files: ${errorText(e)}`);
    }
  };

  return (
    <>
      <Panel title={target.label} note={`build ${target.buildEnv}`}>
        {target.id !== 'radio-diagnostic' && (
          <Callout intent="warning" title="For development only">
            A single-role image replaces the two-role layout: SW2 no longer switches between TX and RX. Flash
            the normal TX and RX image to get that back.
          </Callout>
        )}
        <p>
          Give the files the build wrote (<code>.pio/build/&lt;env&gt;/</code>: bootloader.bin, partitions.bin,
          boot_app0.bin, firmware.bin). Each file is checked and placed where its partition table says before
          anything is written.
        </p>
        <FileInput fill disabled={busy} inputProps={{ multiple: true, accept: '.bin', 'aria-label': 'Image files' }}
          text={files.length > 0 ? files.map((f) => f.name).join(', ') : 'Choose the image files…'}
          onInputChange={(e) => void pick((e.target as HTMLInputElement).files)} />
        {readError !== null && <Callout intent="danger" role="alert">{readError}</Callout>}
      </Panel>
      {plan !== null && (
        <WritePanel {...props} target={target} plan={plan} key={picks.current}
          acknowledge="I have read this and the board is ready"
          done={`${target.label} written and verified; the board was reset.`}
          warning={(
            <>
              <p>{target.note}</p>
              <p>
                This writes only the parts listed above. Binding and settings already on the board may not be
                readable by the new firmware, so note your binding phrase first.
              </p>
            </>
          )} />
      )}
    </>
  );
}

/** What can be done when a write stops partway. The ROM bootloader is read-only, so it is always there. */
function Recovery() {
  return (
    <>
      <p>
        The board now holds a partial image and may not start. It is not bricked: the ESP32-S3’s built-in
        bootloader cannot be overwritten.
      </p>
      <ol>
        <li>Unplug the board.</li>
        <li>Hold <strong>BOOT</strong> (SW1), plug the USB cable in, then let go.</li>
        <li>Press the flash button again and choose the board in the browser’s port list.</li>
      </ol>
      <p>If it stops again, use a different data cable or USB port and close other serial programs.</p>
    </>
  );
}

function WritePanel({ target, plan, acknowledge, warning, done, children, serialAvailable, makeLoader, busy, setBusy }:
StepProps & {
  target: Pick<FlashTarget, 'label' | 'chip'>;
  /** Null while the file is still being checked. */
  plan: FlashPlan | null;
  acknowledge: string;
  warning: React.ReactNode;
  done: string;
  children?: React.ReactNode;
}) {
  const [acknowledged, setAcknowledged] = useState(false);
  const [progress, setProgress] = useState<FlashProgress | null>(null);
  const [result, setResult] = useState<{ ok: boolean; title: string; text: string; partial: boolean } | null>(null);
  const noSerial = !serialAvailable && makeLoader === undefined;

  if (plan === null) return <Panel title="Checking the file"><p role="status">Checking size and SHA-256…</p></Panel>;
  const refused = plan.problems.length > 0;

  const run = async () => {
    setBusy(true);
    setResult(null);
    try {
      const loader = await (makeLoader ?? (async () => (await import('../firmware/esptool')).esptoolLoader()))();
      await flash(target, plan, loader, setProgress);
      setResult({ ok: true, title: 'Done', text: done, partial: false });
    } catch (e) {
      const partial = e instanceof FlashInterrupted;
      setResult({ ok: false, title: partial ? 'Flashing failed partway' : 'Flashing did not complete',
        text: errorText(e), partial });
    } finally {
      setBusy(false);
      setProgress(null);
    }
  };

  return (
    <Panel title="What will be written" note={refused ? 'refused' : 'checked'}>
      {refused && (
        <Callout intent="danger" title="Not flashing" role="alert">
          <ul>{plan.problems.map((p) => <li key={p}>{p}</li>)}</ul>
        </Callout>
      )}
      {children}
      {!refused && (
        <>
          <div className="flash-scroll" tabIndex={0} role="region" aria-label="Flash plan">
            <HTMLTable compact striped aria-label="Flash plan">
              <thead><tr><th scope="col">file</th><th scope="col">offset</th><th scope="col">size</th></tr></thead>
              <tbody>
                {plan.segments.map((s) => (
                  <tr key={s.role}><td>{s.name}</td><td><code>{hexOffset(s.offset)}</code></td><td>{bytesText(s.bytes.length)}</td></tr>
                ))}
              </tbody>
            </HTMLTable>
          </div>
          <Callout intent="warning" title="Before you flash">{warning}</Callout>
        </>
      )}
      <Checkbox checked={acknowledged} disabled={busy || refused} label={acknowledge}
        title={refused ? 'Resolve the file check errors above before acknowledging' : undefined}
        onChange={(e) => setAcknowledged(e.currentTarget.checked)} />
      {noSerial && (
        <Callout intent="danger" role="status">This browser has no Web Serial. Chrome, Edge and Opera on a desktop have it.</Callout>
      )}
      <Button intent="primary" icon="flash" disabled={refused || !acknowledged || busy || noSerial}
        title={
          refused
            ? 'File check failed — fix the errors listed above before flashing'
            : noSerial
              ? 'Web Serial is not available in this browser'
              : !acknowledged
                ? 'Tick the acknowledgement box above before flashing'
                : undefined
        }
        loading={busy} onClick={() => void run()}>
        Flash {target.label}
      </Button>
      {busy && (
        <div className="flash-progress" role="status">
          <span>
            {progress === null ? 'Connecting…' : `Writing ${progress.name}: ${Math.round(progress.fraction * 100)}%`}
            {' '}Keep the board plugged in and this page open.
          </span>
          <ProgressBar value={progress?.fraction} />
        </div>
      )}
      {result !== null && (
        <Callout intent={result.ok ? 'success' : 'danger'} title={result.title} role={result.ok ? 'status' : 'alert'}>
          <p>{result.text}</p>
          {result.partial && <Recovery />}
        </Callout>
      )}
      <p className="bp5-text-muted">
        If the board does not connect, unplug it, hold <strong>BOOT</strong> while plugging it in, and try again.
        This page has been tested with a simulated device only, not yet with a real board.
      </p>
    </Panel>
  );
}
