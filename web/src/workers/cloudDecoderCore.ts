import { CLOUD_HEIGHT_MAX, CLOUD_HEIGHT_MIN, writeCloudHeightColor } from '../services/cloudHeightColor.ts'

const MAGIC = 0x44_4c_43_50 // "PCLD" as a little-endian uint32
export const LTQ1_MAGIC = 0x31_51_54_4c // "LTQ1" as a little-endian uint32
export const LTQ1_HEADER_SIZE = 40
export const LTQ1_FLAG_PREVIEW = 0x01
export const LTQ1_FLAG_STATIC = 0x02
const LTQ1_KNOWN_LOW_FLAGS = LTQ1_FLAG_PREVIEW | LTQ1_FLAG_STATIC
const FLAG_HAS_COLOR = 0x01
const KNOWN_FLAGS = FLAG_HAS_COLOR
const V1_HEADER_SIZE = 28
const V2_HEADER_BASE_SIZE = 48
const MAX_POINT_COUNT = 1_000_000
const UTF8_DECODER = new TextDecoder('utf-8', { fatal: true })
const U8_TO_F32 = Float32Array.from({ length: 256 }, (_, value) => value / 255)

export type CloudStreamKind = 'cloud' | 'map' | 'scan' | 'reset'
export type CloudEndpointKind = 'cloud' | 'scan'

export interface CloudFrameIdentity {
  frameId: string | null
  epoch: number | null
}

export interface CloudFrameMetadata extends CloudFrameIdentity {
  protocolVersion: 1 | 2 | null
  stampS: number | null
  sequence: number | null
  streamKind: CloudStreamKind | null
}

export interface DecodedCloudFrame extends CloudFrameMetadata {
  positions: Float32Array
  colors: Float32Array
  count: number
  isProgressivePreview?: boolean
  isStaticCloud?: boolean
}

export interface CloudSequenceCursor {
  epoch: number | null
  sequence: number | null
}

export interface CloudFrameContract extends CloudFrameMetadata {
  count: number
}

const STREAM_KINDS: Readonly<Record<number, CloudStreamKind>> = {
  0: 'cloud',
  1: 'map',
  2: 'scan',
  3: 'reset',
}

function nullableString(value: unknown): string | null {
  if (typeof value !== 'string') return null
  const normalized = value.trim()
  return normalized.length > 0 ? normalized : null
}

function nullableProtocolVersion(value: unknown): 1 | 2 | null {
  return value === 1 || value === 2 ? value : null
}

function nullableUint32(value: unknown): number | null {
  return typeof value === 'number'
    && Number.isInteger(value)
    && value >= 0
    && value <= 0xffff_ffff
    ? value
    : null
}

function nullableFiniteTimestamp(value: unknown): number | null {
  return typeof value === 'number' && Number.isFinite(value) && value >= 0
    ? value
    : null
}

function nullableStreamKind(value: unknown): CloudStreamKind | null {
  return value === 'cloud' || value === 'map' || value === 'scan' || value === 'reset'
    ? value
    : null
}

export function parseHttpCloudMetadata(
  payload: Record<string, unknown>,
): CloudFrameMetadata {
  return {
    protocolVersion: nullableProtocolVersion(payload.protocol_version),
    frameId: nullableString(payload.frame_id),
    epoch: nullableUint32(payload.epoch),
    stampS: nullableFiniteTimestamp(payload.stamp_s ?? payload.ts),
    sequence: nullableUint32(payload.sequence ?? payload.seq),
    streamKind: nullableStreamKind(payload.stream_kind),
  }
}

export class PointCloudDecodeError extends Error {
  constructor(message: string) {
    super(message)
    this.name = 'PointCloudDecodeError'
  }
}

function decodeError(message: string): never {
  throw new PointCloudDecodeError(message)
}


function containsControlCharacter(value: string): boolean {
  for (let index = 0; index < value.length; index++) {
    const code = value.charCodeAt(index)
    if (code < 0x20 || code === 0x7f) return true
  }
  return false
}

function decodeFrameId(buf: ArrayBuffer, offset: number, length: number): string | null {
  if (length === 0) return null
  let frameId: string
  try {
    frameId = UTF8_DECODER.decode(new Uint8Array(buf, offset, length))
  } catch {
    decodeError('PCLD v2 frame_id is not valid UTF-8')
  }
  if (
    frameId.length === 0
    || frameId.trim() !== frameId
    || containsControlCharacter(frameId)
  ) {
    decodeError('PCLD v2 frame_id is invalid')
  }
  return frameId
}

function int16PayloadView(
  buf: ArrayBuffer,
  offset: number,
  elementCount: number,
): Int16Array {
  const byteLength = elementCount * Int16Array.BYTES_PER_ELEMENT
  if (offset % Int16Array.BYTES_PER_ELEMENT === 0) {
    return new Int16Array(buf, offset, elementCount)
  }
  // frame_id is variable length, so an odd-length identifier leaves the v2
  // int16 payload unaligned. Copy only that compact wire slice in this case.
  return new Int16Array(buf.slice(offset, offset + byteLength))
}

export function cloudFramesShareCoordinateEpoch(
  accumulated: CloudFrameIdentity,
  scan: CloudFrameIdentity,
): boolean {
  return accumulated.frameId !== null
    && scan.frameId !== null
    && accumulated.epoch !== null
    && scan.epoch !== null
    && accumulated.frameId === scan.frameId
    && accumulated.epoch === scan.epoch
}

export function cloudFrameSharesSavedMapFrame(
  live: CloudFrameIdentity,
  savedMapFrameId: string | null | undefined,
  savedMapEpoch: number | null | undefined,
): boolean {
  const normalizeFrameId = (value: string | null | undefined): string | null => {
    if (typeof value !== 'string') return null
    const normalized = value.trim().replace(/^\/+/, '')
    return normalized.length > 0 ? normalized : null
  }
  const liveFrameId = normalizeFrameId(live.frameId)
  const savedFrameId = normalizeFrameId(savedMapFrameId)
  if (liveFrameId === null || savedFrameId === null || liveFrameId !== savedFrameId) {
    return false
  }
  if (live.epoch === null || savedMapEpoch == null) {
    return live.epoch === null && savedMapEpoch == null
  }
  return live.epoch === savedMapEpoch
}

export function savedMapNeedsSceneRebind(
  live: CloudFrameIdentity,
  saved: CloudFrameIdentity,
): boolean {
  return live.frameId !== null
    && saved.frameId !== null
    && live.frameId === saved.frameId
    && live.epoch !== null
    && saved.epoch !== null
    && live.epoch !== saved.epoch
}

export function validateCloudFrameContract(
  frame: CloudFrameContract,
  endpoint: CloudEndpointKind,
  cursor: CloudSequenceCursor,
): CloudSequenceCursor {
  if (
    frame.protocolVersion === 2
    && (
      frame.frameId === null
      || frame.epoch === null
      || frame.stampS === null
      || frame.sequence === null
      || frame.streamKind === null
    )
  ) {
    decodeError('PCLD v2 frame is missing required alignment metadata')
  }

  // PCLD v1 has no stream metadata. Keep legacy accumulated-cloud support;
  // frame/epoch overlay gating still prevents an unproven v1 scan alignment.
  if (frame.streamKind === null) return cursor

  const expectedKind: CloudStreamKind = endpoint === 'cloud' ? 'map' : 'scan'
  if (frame.streamKind !== expectedKind && frame.streamKind !== 'reset') {
    decodeError(
      `unexpected PCLD stream kind for /ws/${endpoint}: ${frame.streamKind}`,
    )
  }
  if (frame.streamKind === 'reset' && frame.count !== 0) {
    decodeError('PCLD reset frame must be empty')
  }

  if (frame.epoch === null || frame.sequence === null) return cursor
  if (cursor.epoch === null) {
    return { epoch: frame.epoch, sequence: frame.sequence }
  }
  if (frame.epoch < cursor.epoch) {
    decodeError(`PCLD epoch regressed: ${frame.epoch} < ${cursor.epoch}`)
  }
  if (
    frame.epoch === cursor.epoch
    && cursor.sequence !== null
    && frame.sequence <= cursor.sequence
  ) {
    decodeError(
      `PCLD sequence did not increase: ${frame.sequence} <= ${cursor.sequence}`,
    )
  }
  return { epoch: frame.epoch, sequence: frame.sequence }
}

function decodeLtq1Frame(buf: ArrayBuffer, view: DataView): DecodedCloudFrame {
  if (buf.byteLength < LTQ1_HEADER_SIZE) {
    decodeError('LTQ1 header is truncated')
  }
  const version = view.getUint32(4, true)
  if (version !== 1) {
    decodeError(`unsupported LTQ1 version: ${version}`)
  }
  const count = view.getUint32(8, true)
  if (count > MAX_POINT_COUNT) {
    decodeError(`LTQ1 point count exceeds browser limit: ${count}`)
  }
  const rawFlags = view.getUint32(12, true)
  const lowFlags = rawFlags & 0xffff
  if ((lowFlags & ~LTQ1_KNOWN_LOW_FLAGS) !== 0) {
    decodeError('LTQ1 flags contain unknown bits')
  }
  const isProgressivePreview = (lowFlags & LTQ1_FLAG_PREVIEW) !== 0
  const isStaticCloud = (lowFlags & LTQ1_FLAG_STATIC) !== 0
  // Upper 16 bits optionally carry scene epoch for scan overlay alignment.
  const epochField = (rawFlags >>> 16) & 0xffff
  const epoch = epochField > 0 ? epochField : null

  const minX = view.getFloat32(16, true)
  const minY = view.getFloat32(20, true)
  const minZ = view.getFloat32(24, true)
  const scaleX = view.getFloat32(28, true)
  const scaleY = view.getFloat32(32, true)
  const scaleZ = view.getFloat32(36, true)
  if (!Number.isFinite(minX) || !Number.isFinite(minY) || !Number.isFinite(minZ)) {
    decodeError('LTQ1 origin must be finite')
  }
  if (
    !Number.isFinite(scaleX) || scaleX < 0
    || !Number.isFinite(scaleY) || scaleY < 0
    || !Number.isFinite(scaleZ) || scaleZ < 0
  ) {
    decodeError('LTQ1 scale must be finite and non-negative')
  }

  const expectedByteLength = LTQ1_HEADER_SIZE + count * 3 * Uint16Array.BYTES_PER_ELEMENT
  if (buf.byteLength !== expectedByteLength) {
    decodeError(`LTQ1 length mismatch: expected ${expectedByteLength}, received ${buf.byteLength}`)
  }

  const metadata: CloudFrameMetadata = {
    protocolVersion: 1,
    frameId: 'map',
    epoch,
    stampS: null,
    sequence: null,
    streamKind: null,
  }
  if (count === 0) {
    return {
      ...metadata,
      positions: new Float32Array(0),
      colors: new Float32Array(0),
      count: 0,
      isProgressivePreview,
      isStaticCloud,
    }
  }

  if (
    !Number.isFinite(minX + 65535 * scaleX)
    || !Number.isFinite(minY + 65535 * scaleY)
    || !Number.isFinite(minZ + 65535 * scaleZ)
  ) {
    decodeError('LTQ1 point range expands to a non-finite coordinate')
  }

  const totalFloats = count * 3
  const xyz = new Uint16Array(buf, LTQ1_HEADER_SIZE, totalFloats)
  const positions = new Float32Array(totalFloats)
  const colors = new Float32Array(totalFloats)
  for (let off = 0; off < totalFloats; off += 3) {
    const wx = minX + xyz[off] * scaleX
    const wy = minY + xyz[off + 1] * scaleY
    const wz = minZ + xyz[off + 2] * scaleZ
    positions[off] = wx
    positions[off + 1] = wz
    positions[off + 2] = 0 - wy
    writeCloudHeightColor(wz, colors, off, CLOUD_HEIGHT_MIN, CLOUD_HEIGHT_MAX)
  }

  return {
    ...metadata,
    positions,
    colors,
    count,
    isProgressivePreview,
    isStaticCloud,
  }
}

export function decodePointCloudFrame(buf: ArrayBuffer): DecodedCloudFrame {
  if (buf.byteLength < 4) decodeError('PCLD buffer is too small')
  const view = new DataView(buf)
  const magic = view.getUint32(0, true)
  if (magic === LTQ1_MAGIC) {
    return decodeLtq1Frame(buf, view)
  }
  if (buf.byteLength < 5) decodeError('PCLD buffer is too small')
  if (magic !== MAGIC) decodeError('PCLD magic mismatch')

  const version = view.getUint8(4)
  if (version !== 1 && version !== 2) {
    decodeError(`unsupported PCLD version: ${version}`)
  }
  const minimumHeaderSize = version === 1 ? V1_HEADER_SIZE : V2_HEADER_BASE_SIZE
  if (buf.byteLength < minimumHeaderSize) {
    decodeError(`PCLD v${version} header is truncated`)
  }

  const flags = view.getUint8(5)
  if ((flags & ~KNOWN_FLAGS) !== 0) decodeError('PCLD flags contain unknown bits')
  const headerField = view.getUint16(6, true)
  if (version === 1 && headerField !== 0) {
    decodeError('PCLD v1 reserved header field is non-zero')
  }

  const count = view.getUint32(8, true)
  if (count > MAX_POINT_COUNT) {
    decodeError(`PCLD point count exceeds browser limit: ${count}`)
  }
  const scale = view.getFloat32(12, true)
  const ox = view.getFloat32(16, true)
  const oy = view.getFloat32(20, true)
  const oz = view.getFloat32(24, true)
  if (!Number.isFinite(scale) || scale <= 0) decodeError('PCLD scale must be finite and positive')
  if (!Number.isFinite(ox) || !Number.isFinite(oy) || !Number.isFinite(oz)) decodeError('PCLD origin must be finite')

  let payloadOffset = V1_HEADER_SIZE
  let metadata: CloudFrameMetadata = {
    protocolVersion: 1,
    frameId: null,
    epoch: null,
    stampS: null,
    sequence: null,
    streamKind: null,
  }

  if (version === 2) {
    const headerSize = headerField
    if (headerSize < V2_HEADER_BASE_SIZE || headerSize > buf.byteLength) {
      decodeError(`invalid PCLD v2 header size: ${headerSize}`)
    }
    const epoch = view.getUint32(28, true)
    const sequence = view.getUint32(32, true)
    const stampS = view.getFloat64(36, true)
    const streamKindCode = view.getUint8(44)
    const frameIdLength = view.getUint8(45)
    if (view.getUint16(46, true) !== 0) {
      decodeError('PCLD v2 reserved header field is non-zero')
    }
    if (!Number.isFinite(stampS)) {
      decodeError('PCLD v2 stamp must be finite')
    }
    const streamKind = STREAM_KINDS[streamKindCode]
    if (streamKind === undefined) {
      decodeError(`unknown PCLD v2 stream kind: ${streamKindCode}`)
    }
    const frameIdEnd = V2_HEADER_BASE_SIZE + frameIdLength
    if (frameIdEnd > headerSize) decodeError('PCLD v2 frame_id is truncated')
    const padding = new Uint8Array(buf, frameIdEnd, headerSize - frameIdEnd)
    if (padding.some(byte => byte !== 0)) decodeError('PCLD v2 header padding is non-zero')
    payloadOffset = headerSize
    metadata = {
      protocolVersion: 2,
      frameId: decodeFrameId(buf, V2_HEADER_BASE_SIZE, frameIdLength),
      epoch,
      stampS,
      sequence,
      streamKind,
    }
  }

  if (metadata.streamKind === 'reset' && count !== 0) {
    decodeError('PCLD reset frame must be empty')
  }

  const positionBytes = count * 3 * Int16Array.BYTES_PER_ELEMENT
  const colorBytes = (flags & FLAG_HAS_COLOR) !== 0 ? count * 3 : 0
  const expectedByteLength = payloadOffset + positionBytes + colorBytes
  if (buf.byteLength !== expectedByteLength) {
    decodeError(
      `PCLD length mismatch: expected ${expectedByteLength}, received ${buf.byteLength}`,
    )
  }

  if (count === 0) {
    return {
      ...metadata,
      positions: new Float32Array(0),
      colors: new Float32Array(0),
      count: 0,
    }
  }

  const totalFloats = count * 3
  const xyz = int16PayloadView(buf, payloadOffset, totalFloats)
  const rgb = colorBytes > 0
    ? new Uint8Array(buf, payloadOffset + positionBytes, totalFloats)
    : null
  const positions = new Float32Array(totalFloats)
  const colors = new Float32Array(totalFloats)

  // Int16 payloads have |xyz| <= 32768, so one bound check proves every point is finite.
  const maxAbs = 32768 * scale
  if (
    !Number.isFinite(maxAbs + Math.abs(ox))
    || !Number.isFinite(maxAbs + Math.abs(oy))
    || !Number.isFinite(maxAbs + Math.abs(oz))
  ) {
    for (let off = 0; off < totalFloats; off += 3) {
      if (
        !Number.isFinite(xyz[off] * scale + ox)
        || !Number.isFinite(xyz[off + 1] * scale + oy)
        || !Number.isFinite(xyz[off + 2] * scale + oz)
      ) {
        decodeError('PCLD point expands to a non-finite coordinate')
      }
    }
  }

  if (rgb) {
    for (let off = 0; off < totalFloats; off += 3) {
      const wx = xyz[off] * scale + ox
      const wy = xyz[off + 1] * scale + oy
      const wz = xyz[off + 2] * scale + oz
      // Inline LingTu (x, y, z) -> Three.js (x, z, -y); 0 - wy yields +0 for both ±0 without branching.
      positions[off] = wx
      positions[off + 1] = wz
      positions[off + 2] = 0 - wy
      colors[off] = U8_TO_F32[rgb[off]]
      colors[off + 1] = U8_TO_F32[rgb[off + 1]]
      colors[off + 2] = U8_TO_F32[rgb[off + 2]]
    }
  } else {
    for (let off = 0; off < totalFloats; off += 3) {
      const wx = xyz[off] * scale + ox
      const wy = xyz[off + 1] * scale + oy
      const wz = xyz[off + 2] * scale + oz
      positions[off] = wx
      positions[off + 1] = wz
      positions[off + 2] = 0 - wy
      writeCloudHeightColor(wz, colors, off, CLOUD_HEIGHT_MIN, CLOUD_HEIGHT_MAX)
    }
  }

  return {
    ...metadata,
    positions,
    colors,
    count,
  }
}
