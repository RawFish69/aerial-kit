/**
 * The Rev A3 radio's one factory image: a boot selector and two slots each for
 * the TX and RX applications, written at 0x0 over the ROM loader. GPIO4 (SW2),
 * sampled at boot, picks the role.
 *
 * Its manifest (`aerialkit-rev-a3-elrs-dual-role.json`, written by
 * `firmware/elrs-usb-tx-rev-a3/tools/assemble_dual_role.py`) says how big the
 * file is, what it hashes to and where everything sits. `rev-a3-release.json`
 * is a copy of the released manifest; a test keeps the two identical. The image
 * itself is not shipped with this page: the person gives the file.
 */
import {
  CHIP_ID,
  FlashRefused,
  checkImage,
  type FlashPlan,
  type ImageFile,
} from './flash';
import released from './rev-a3-release.json';

export const DUAL_ROLE_ARTIFACT = 'aerialkit-rev-a3-elrs-dual-role.bin';

export interface ManifestPartition {
  readonly name: string;
  readonly offset: number;
  readonly size: number;
}

export interface ManifestPiece {
  readonly offset: number;
  readonly size: number;
  readonly sha256: string;
}

export interface DualRoleManifest {
  readonly artifact: string;
  readonly flashSize: number;
  readonly imageSize: number;
  readonly sha256: string;
  readonly partitions: readonly ManifestPartition[];
  readonly bootloader: ManifestPiece;
  readonly applications: { readonly tx: ManifestPiece; readonly rx: ManifestPiece };
}

type Json = Record<string, unknown>;

function fail(what: string): never {
  throw new FlashRefused(`this manifest cannot be used: ${what}`);
}

function object(value: unknown, name: string): Json {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) fail(`${name} is missing`);
  return value as Json;
}

function count(value: unknown, name: string): number {
  const n = typeof value === 'string' && /^0x[0-9a-f]+$/i.test(value) ? Number(value) : value;
  if (typeof n !== 'number' || !Number.isSafeInteger(n) || n < 0) fail(`${name} is not a whole number`);
  return n;
}

function hash(value: unknown, name: string): string {
  if (typeof value !== 'string' || !/^[0-9a-f]{64}$/i.test(value)) fail(`${name} is not a SHA-256`);
  return value.toLowerCase();
}

/** Check a manifest (text or parsed JSON) and give it a typed shape. Throws `FlashRefused`. */
export function parseManifest(input: unknown): DualRoleManifest {
  let raw = input;
  if (typeof input === 'string') {
    try {
      raw = JSON.parse(input);
    } catch {
      fail('it is not JSON');
    }
  }
  const m = object(raw, 'the manifest');
  if (m.artifact !== DUAL_ROLE_ARTIFACT) fail(`its artifact is not ${DUAL_ROLE_ARTIFACT}`);
  if (count(m.flash_offset, 'flash_offset') !== 0) fail('the dual-role image must be written at 0x0');
  const roles = object(m.roles, 'roles');
  if (roles.gpio4_high !== 'tx' || roles.gpio4_low !== 'rx') {
    fail('this page expects GPIO4 high for TX and low for RX; early test builds were the other way round');
  }
  const flashSize = count(m.flash_size, 'flash_size');
  if (flashSize !== 8 * 1024 * 1024) fail('flash_size is not the Rev A3 board’s 8 MB');
  const imageSize = count(m.image_size, 'image_size');
  if (imageSize === 0 || imageSize > flashSize) fail('image_size does not fit the flash');

  const partitions = Object.entries(object(m.partitions, 'partitions')).map(([name, value]) => {
    const p = object(value, `partitions.${name}`);
    return { name, offset: count(p.offset, `${name} offset`), size: count(p.size, `${name} size`) };
  }).sort((a, b) => a.offset - b.offset);
  for (const name of ['tx_0', 'tx_1', 'rx_0', 'rx_1', 'role_state']) {
    if (!partitions.some((p) => p.name === name)) fail(`it has no ${name} partition`);
  }
  partitions.forEach((p, i) => {
    const next = partitions[i + 1];
    if (p.offset + p.size > flashSize || (next !== undefined && p.offset + p.size > next.offset)) {
      fail(`the ${p.name} partition overlaps another or runs past the flash`);
    }
  });

  const apps = object(m.applications, 'applications');
  const application = (role: 'tx' | 'rx'): ManifestPiece => {
    const a = object(apps[role], `applications.${role}`);
    const slot = partitions.find((p) => p.name === a.slot);
    if (slot === undefined || a.slot !== `${role}_0`) fail(`the ${role.toUpperCase()} application is not in ${role}_0`);
    const size = count(a.size, `${role} application size`);
    if (size > slot.size || slot.offset + size > imageSize) fail(`the ${role.toUpperCase()} application does not fit ${slot.name}`);
    return { offset: slot.offset, size, sha256: hash(a.sha256, `${role} application sha256`) };
  };
  const boot = object(m.bootloader, 'bootloader');
  return {
    artifact: DUAL_ROLE_ARTIFACT,
    flashSize,
    imageSize,
    sha256: hash(m.sha256, 'sha256'),
    partitions,
    bootloader: { offset: 0, size: count(boot.size, 'bootloader size'), sha256: hash(boot.sha256, 'bootloader sha256') },
    applications: { tx: application('tx'), rx: application('rx') },
  };
}

/**
 * The released image this page knows. The manifest has no version field; the
 * name and upstream version are from the release's README beside it.
 */
export const RELEASE = {
  id: '9b48f01f',
  name: 'AK USB ELRS Rev A3',
  upstream: 'ExpressLRS 4.1.0',
  manifest: parseManifest(released),
} as const;

export async function sha256Hex(bytes: Uint8Array): Promise<string> {
  const subtle = globalThis.crypto?.subtle;
  if (subtle === undefined) {
    throw new FlashRefused('this page cannot check file hashes here: open it over https or from localhost');
  }
  const digest = await subtle.digest('SHA-256', bytes as Uint8Array<ArrayBuffer>);
  return [...new Uint8Array(digest)].map((b) => b.toString(16).padStart(2, '0')).join('');
}

export interface DualRolePlan extends FlashPlan {
  /** The hash of the file that was given, whether or not it matched. */
  readonly fileSha256: string;
}

/**
 * Check the file against the manifest: size, SHA-256, that its parts are
 * ESP32-S3 images and that they hash as listed. The plan is one write at 0x0,
 * and has no segments at all if anything is wrong.
 */
export async function planDualRole(manifest: DualRoleManifest, file: ImageFile): Promise<DualRolePlan> {
  const problems: string[] = [];
  const fileSha256 = await sha256Hex(file.bytes);
  if (file.bytes.length !== manifest.imageSize) {
    problems.push(`${file.name} is ${file.bytes.length.toLocaleString('en-US')} bytes; `
      + `the manifest says ${manifest.imageSize.toLocaleString('en-US')}`);
  } else if (fileSha256 !== manifest.sha256) {
    problems.push(`${file.name} has SHA-256 ${fileSha256}, which does not match the manifest`);
  }
  if (problems.length === 0) {
    const pieces = [
      ['bootloader', manifest.bootloader],
      ['TX application', manifest.applications.tx],
      ['RX application', manifest.applications.rx],
    ] as const;
    for (const [name, piece] of pieces) {
      const bytes = file.bytes.subarray(piece.offset, piece.offset + piece.size);
      const wrong = checkImage(`the ${name}`, bytes, CHIP_ID.ESP32_S3);
      if (wrong !== null) problems.push(wrong);
      else if (await sha256Hex(bytes) !== piece.sha256) {
        problems.push(`the ${name} inside the file does not match its hash in the manifest`);
      }
    }
  }
  return {
    segments: problems.length === 0 ? [{ role: 'factory', name: file.name, offset: 0, bytes: file.bytes }] : [],
    partitions: [],
    problems,
    requiredFlashBytes: manifest.flashSize,
    fileSha256,
  };
}
