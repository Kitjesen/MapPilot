import { lingtuQuaternionToThree, lingtuToThree } from '../services/coordinateFrame.ts'

export const KFC1_MAGIC = 0x3143464b // "KFC1" LE
export const PGT1_MAGIC = 0x31544750 // "PGT1" LE
export const KFC1_HEADER_BYTES = 52
export const PGT1_HEADER_BYTES = 32
export const PGT1_ENTRY_BYTES = 32

export interface Pose7 {
  x: number
  y: number
  z: number
  qx: number
  qy: number
  qz: number
  qw: number
}

export interface KeyframeChunkFrame {
  kind: 'chunk'
  sessionEpoch: number
  kfId: number
  pointCount: number
  scaleM: number
  pose: Pose7
  /** Body-frame vertices converted once into Three.js basis (x, z, -y). */
  localPositionsThree: Float32Array
}

export interface PoseTableEntry {
  kfId: number
  x: number
  y: number
  z: number
  qx: number
  qy: number
  qz: number
  qw: number
}

export interface PoseGraphTableFrame {
  kind: 'pose_table'
  sessionEpoch: number
  graphRevision: number
  loops: number
  optimizations: number
  entries: PoseTableEntry[]
}

export type KeyframeMapFrame = KeyframeChunkFrame | PoseGraphTableFrame

function readU64LE(view: DataView, offset: number): number {
  const lo = view.getUint32(offset, true)
  const hi = view.getUint32(offset + 4, true)
  return hi * 4294967296 + lo
}

/** Converts a LingTu ROS map-frame pose to Three.js (position, quaternion) matching `B * M * B^T`. */
export function rosPoseToThree(pose: Pose7): {
  position: [number, number, number]
  quaternion: [number, number, number, number]
} {
  return {
    position: lingtuToThree([pose.x, pose.y, pose.z]),
    quaternion: lingtuQuaternionToThree([pose.qx, pose.qy, pose.qz, pose.qw]),
  }
}

export function decodeKeyframeChunk(buf: ArrayBuffer): KeyframeChunkFrame | null {
  if (buf.byteLength < KFC1_HEADER_BYTES) return null
  const view = new DataView(buf)
  if (view.getUint32(0, true) !== KFC1_MAGIC) return null
  const sessionEpoch = readU64LE(view, 4)
  const kfId = view.getUint32(12, true)
  const pointCount = view.getUint32(16, true)
  const scaleM = view.getFloat32(20, true)
  if (!Number.isFinite(scaleM) || scaleM <= 0) return null
  if (buf.byteLength !== KFC1_HEADER_BYTES + pointCount * 6) return null

  const pose: Pose7 = {
    x: view.getFloat32(24, true),
    y: view.getFloat32(28, true),
    z: view.getFloat32(32, true),
    qx: view.getFloat32(36, true),
    qy: view.getFloat32(40, true),
    qz: view.getFloat32(44, true),
    qw: view.getFloat32(48, true),
  }
  const rawI16 = new Int16Array(buf, KFC1_HEADER_BYTES, pointCount * 3)
  const localPositionsThree = new Float32Array(pointCount * 3)
  for (let i = 0; i < pointCount; i++) {
    const o = i * 3
    const bx = rawI16[o] * scaleM
    const by = rawI16[o + 1] * scaleM
    const bz = rawI16[o + 2] * scaleM
    localPositionsThree[o] = bx
    localPositionsThree[o + 1] = bz
    localPositionsThree[o + 2] = by === 0 ? 0 : -by
  }
  return {
    kind: 'chunk',
    sessionEpoch,
    kfId,
    pointCount,
    scaleM,
    pose,
    localPositionsThree,
  }
}

export function decodePoseGraphTable(buf: ArrayBuffer): PoseGraphTableFrame | null {
  if (buf.byteLength < PGT1_HEADER_BYTES) return null
  const view = new DataView(buf)
  if (view.getUint32(0, true) !== PGT1_MAGIC) return null
  const sessionEpoch = readU64LE(view, 4)
  const graphRevision = readU64LE(view, 12)
  const loops = view.getUint32(20, true)
  const optimizations = view.getUint32(24, true)
  const count = view.getUint32(28, true)
  if (buf.byteLength !== PGT1_HEADER_BYTES + count * PGT1_ENTRY_BYTES) return null

  const entries: PoseTableEntry[] = new Array(count)
  for (let i = 0; i < count; i++) {
    const o = PGT1_HEADER_BYTES + i * PGT1_ENTRY_BYTES
    entries[i] = {
      kfId: view.getUint32(o, true),
      x: view.getFloat32(o + 4, true),
      y: view.getFloat32(o + 8, true),
      z: view.getFloat32(o + 12, true),
      qx: view.getFloat32(o + 16, true),
      qy: view.getFloat32(o + 20, true),
      qz: view.getFloat32(o + 24, true),
      qw: view.getFloat32(o + 28, true),
    }
  }
  return {
    kind: 'pose_table',
    sessionEpoch,
    graphRevision,
    loops,
    optimizations,
    entries,
  }
}

export function decodeKeyframeMapFrame(buf: ArrayBuffer): KeyframeMapFrame | null {
  if (buf.byteLength < 4) return null
  const magic = new DataView(buf).getUint32(0, true)
  if (magic === KFC1_MAGIC) return decodeKeyframeChunk(buf)
  if (magic === PGT1_MAGIC) return decodePoseGraphTable(buf)
  return null
}
