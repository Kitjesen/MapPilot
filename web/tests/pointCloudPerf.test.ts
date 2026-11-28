import assert from 'node:assert/strict'
import test from 'node:test'
import * as THREE from 'three'

import {
  CLOUD_HEIGHT_MAX,
  CLOUD_HEIGHT_MIN,
  HEIGHT_COLORS,
  cloudColorRange,
  cloudColorRangeAt,
  selectHeightQuantiles,
  writeCloudHeightColor,
} from '../src/services/cloudHeightColor.ts'
import { lingtuToThree } from '../src/services/coordinateFrame.ts'
import { CHUNK_POINT_BYTES, decodeBinaryMapChunks } from '../src/services/mapPreview.ts'
import {
  PCD_POINT_SIZE_CSS,
  pickVisiblePcdPoint,
  projectPcdPoint,
  type PointCloudPick,
} from '../src/services/pcdPicking.ts'
import { decodePointCloudFrame } from '../src/workers/cloudDecoderCore.ts'
import {
  SAVED_MAP_Z_CEIL,
  SAVED_MAP_Z_FLOOR,
  createSavedMapLayer,
  createSavedMapLayerFromChunks,
} from '../src/components/scene3d/layers/savedMapLayer.ts'
import type { MapSceneEvent } from '../src/types/index.ts'

function makeRng(seed: number): () => number {
  let state = seed >>> 0
  return () => {
    state = (state + 0x6d2b79f5) | 0
    let t = Math.imul(state ^ (state >>> 15), 1 | state)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

function refColorRangeAt(
  points: ArrayLike<number>,
  stride: number,
  zOffset: number,
): { min: number; max: number } | null {
  const heights: number[] = []
  const step = Math.max(1, Math.ceil(points.length / stride / 65536)) * stride
  for (let i = zOffset; i < points.length; i += step) {
    if (Number.isFinite(points[i])) heights.push(points[i])
  }
  if (!heights.length) return null
  heights.sort((a, b) => a - b)
  return {
    min: heights[Math.floor((heights.length - 1) * 0.02)],
    max: heights[Math.ceil((heights.length - 1) * 0.98)],
  }
}

function refWriteHeightColor(
  z: number,
  out: Float32Array,
  offset: number,
  min = CLOUD_HEIGHT_MIN,
  max = CLOUD_HEIGHT_MAX,
): void {
  const t = max > min ? Math.max(0, Math.min(1, (z - min) / (max - min))) : 0.5
  const scaled = t * (HEIGHT_COLORS.length - 1)
  const index = Math.min(HEIGHT_COLORS.length - 2, Math.floor(scaled))
  const fraction = scaled - index
  for (let channel = 0; channel < 3; channel++) {
    out[offset + channel] = HEIGHT_COLORS[index][channel]
      + (HEIGHT_COLORS[index + 1][channel] - HEIGHT_COLORS[index][channel]) * fraction
  }
}

function refPickVisiblePcdPoint(
  points: Float32Array,
  mvp: Float32Array,
  width: number,
  height: number,
  clickX: number,
  clickY: number,
  pickRadius: number,
  pointSize: number,
  maxZ = Infinity,
): PointCloudPick | null {
  const left = Math.max(0, Math.ceil(clickX - pickRadius - 0.5))
  const right = Math.min(width - 1, Math.floor(clickX + pickRadius - 0.5))
  const top = Math.max(0, Math.ceil(clickY - pickRadius - 0.5))
  const bottom = Math.min(height - 1, Math.floor(clickY + pickRadius - 0.5))
  if (left > right || top > bottom) return null
  const columns = right - left + 1
  const count = columns * (bottom - top + 1)
  const depths = new Float64Array(count).fill(1)
  const hits = new Int32Array(count).fill(-1)
  const radius = pointSize / 2
  const radiusSquared = radius * radius

  for (let i = 0; i < points.length; i += 3) {
    if (points[i + 2] > maxZ) continue
    const [x, y, z] = lingtuToThree([points[i], points[i + 1], points[i + 2]])
    const cx = mvp[0] * x + mvp[4] * y + mvp[8] * z + mvp[12]
    const cy = mvp[1] * x + mvp[5] * y + mvp[9] * z + mvp[13]
    const cz = mvp[2] * x + mvp[6] * y + mvp[10] * z + mvp[14]
    const cw = mvp[3] * x + mvp[7] * y + mvp[11] * z + mvp[15]
    if (!Number.isFinite(cw) || cw <= 0) continue
    const nx = cx / cw, ny = cy / cw, nz = cz / cw
    if (!Number.isFinite(nx) || !Number.isFinite(ny) || !Number.isFinite(nz)
      || nx < -1 || nx > 1 || ny < -1 || ny > 1 || nz < -1 || nz > 1) continue
    const px = (nx * 0.5 + 0.5) * width
    const py = (0.5 - ny * 0.5) * height
    const x0 = Math.max(left, Math.ceil(px - radius - 0.5))
    const x1 = Math.min(right, Math.floor(px + radius - 0.5))
    const y0 = Math.max(top, Math.ceil(py - radius - 0.5))
    const y1 = Math.min(bottom, Math.floor(py + radius - 0.5))
    for (let ry = y0; ry <= y1; ry++) {
      for (let rx = x0; rx <= x1; rx++) {
        const dx = rx + 0.5 - px, dy = ry + 0.5 - py
        if (dx * dx + dy * dy > radiusSquared) continue
        const cell = (ry - top) * columns + rx - left
        if (nz < depths[cell]) {
          depths[cell] = nz
          hits[cell] = i
        }
      }
    }
  }

  let bestIndex = -1
  let bestDistance = pickRadius * pickRadius
  let bestDepth = Infinity
  for (let y = top; y <= bottom; y++) {
    for (let x = left; x <= right; x++) {
      const cell = (y - top) * columns + x - left
      if (hits[cell] < 0) continue
      const dx = x + 0.5 - clickX, dy = y + 0.5 - clickY
      const distance = dx * dx + dy * dy
      if (distance < bestDistance || (distance === bestDistance && depths[cell] < bestDepth)) {
        bestIndex = hits[cell]
        bestDistance = distance
        bestDepth = depths[cell]
      }
    }
  }
  return bestIndex < 0 ? null : { x: points[bestIndex], y: points[bestIndex + 1], z: points[bestIndex + 2] }
}

function makePcldV2(
  quantized: Int16Array,
  scale: number,
  origin: [number, number, number],
  rgb?: Uint8Array,
  frameId = 'map',
): ArrayBuffer {
  const count = quantized.length / 3
  const frameBytes = new TextEncoder().encode(frameId)
  const headerSize = 48 + frameBytes.length + (frameBytes.length % 2)
  const posBytes = count * 3 * 2
  const colBytes = rgb ? count * 3 : 0
  const buf = new ArrayBuffer(headerSize + posBytes + colBytes)
  const view = new DataView(buf)
  view.setUint32(0, 0x44_4c_43_50, true)
  view.setUint8(4, 2)
  view.setUint8(5, rgb ? 1 : 0)
  view.setUint16(6, headerSize, true)
  view.setUint32(8, count, true)
  view.setFloat32(12, scale, true)
  view.setFloat32(16, origin[0], true)
  view.setFloat32(20, origin[1], true)
  view.setFloat32(24, origin[2], true)
  view.setUint32(28, 3, true)
  view.setUint32(32, 10, true)
  view.setFloat64(36, 42.5, true)
  view.setUint8(44, 1)
  view.setUint8(45, frameBytes.length)
  view.setUint16(46, 0, true)
  new Uint8Array(buf, 48, frameBytes.length).set(frameBytes)
  new Int16Array(buf, headerSize, quantized.length).set(quantized)
  if (rgb) new Uint8Array(buf, headerSize + posBytes, colBytes).set(rgb)
  return buf
}

function assertBitExactFloat32(actual: Float32Array, expected: Float32Array, label: string): void {
  assert.equal(actual.length, expected.length, `${label}: length mismatch`)
  for (let i = 0; i < actual.length; i++) {
    if (!Object.is(actual[i], expected[i])) {
      assert.fail(`${label}[${i}]: expected ${Object.is(expected[i], -0) ? '-0' : expected[i]}, got ${Object.is(actual[i], -0) ? '-0' : actual[i]}`)
    }
  }
}

test('cloudColorRange and selectHeightQuantiles match reference sort across sizes, types, and skewed distributions', () => {
  assert.equal(cloudColorRange([]), null)
  assert.equal(cloudColorRange(new Float32Array([1, 2])), null)
  assert.equal(cloudColorRange([0, 0, Number.NaN, 1, 2, Infinity, 3, 4, -Infinity]), null)
  assert.equal(selectHeightQuantiles(new Float32Array(0), 0), null)

  const rng = makeRng(2026)
  for (const n of [1, 2, 3, 49, 50, 51, 100, 1024, 1025, 5000, 65536, 65537, 131072]) {
    const f32 = new Float32Array(n * 3)
    for (let i = 0; i < n; i++) {
      f32[i * 3] = i
      f32[i * 3 + 1] = -i
      const r = rng()
      f32[i * 3 + 2] = r < 0.005 ? Number.NaN : r < 0.02 ? -25 + rng() * 5 : r > 0.98 ? 15 + rng() * 8 : -1 + rng() * 4
    }
    const copy = f32.slice()
    assert.deepEqual(cloudColorRange(f32), refColorRangeAt(f32, 3, 2), `Float32Array n=${n}`)
    assert.deepEqual(cloudColorRangeAt(f32, 3, 1), refColorRangeAt(f32, 3, 1), `zOffset=1 n=${n}`)
    assertBitExactFloat32(f32, copy, `non-mutation n=${n}`)
  }

  // Plain JS number[] keeps full float64 precision.
  const jsPoints = Array.from({ length: 4096 * 3 }, (_, i) => i % 3 === 2 ? (rng() * 10) + 0.000000123456789 : 0)
  assert.deepEqual(cloudColorRange(jsPoints), refColorRangeAt(jsPoints, 3, 2))

  // Stride=4 parity.
  const stride4 = new Float32Array(2048 * 4)
  for (let i = 0; i < 2048; i++) stride4[i * 4 + 2] = (rng() - 0.5) * 30
  assert.deepEqual(cloudColorRange(stride4, 4), refColorRangeAt(stride4, 4, 2))

  // Flat map (all identical Z).
  const flat = new Float32Array(65536 * 3)
  for (let i = 2; i < flat.length; i += 3) flat[i] = 1.25
  assert.deepEqual(cloudColorRange(flat), { min: 1.25, max: 1.25 })

  // Quantized indoor floor + ceiling with heavy ties at exact pivots.
  const quantized = new Float32Array(65536 * 3)
  for (let i = 0; i < 65536; i++) {
    const r = rng()
    quantized[i * 3 + 2] = r < 0.01 ? -1.5 : r < 0.45 ? 0.0 : r < 0.55 ? rng() * 2.5 : r < 0.99 ? 2.5 : 8.0
  }
  assert.deepEqual(cloudColorRange(quantized), refColorRangeAt(quantized, 3, 2))

  // Sorted ascending, descending, and adversarial cluster that forces full-array fallback.
  const asc = new Float32Array(65536 * 3)
  const desc = new Float32Array(65536 * 3)
  const adversarial = new Float32Array(65536 * 3)
  for (let i = 0; i < 65536; i++) {
    asc[i * 3 + 2] = i * 0.001
    desc[i * 3 + 2] = (65535 - i) * 0.001
    // Every 256th element (the sample stride) sits at 0.5 while other elements span [-100, 100].
    adversarial[i * 3 + 2] = i % 256 === 0 ? 0.5 : (rng() - 0.5) * 200
  }
  assert.deepEqual(cloudColorRange(asc), refColorRangeAt(asc, 3, 2))
  assert.deepEqual(cloudColorRange(desc), refColorRangeAt(desc, 3, 2))
  assert.deepEqual(cloudColorRange(adversarial), refColorRangeAt(adversarial, 3, 2))
})

test('writeCloudHeightColor matches reference interpolation bit-for-bit across all segments and clamps', () => {
  const ranges: Array<[number, number]> = [
    [CLOUD_HEIGHT_MIN, CLOUD_HEIGHT_MAX],
    [-10, 30],
    [5, 5],
    [10, 2],
  ]
  for (const [min, max] of ranges) {
    const samples = 512
    const actual = new Float32Array(samples * 3)
    const expected = new Float32Array(samples * 3)
    for (let i = 0; i < samples; i++) {
      const z = min - 2 + ((max - min + 4) * i) / (samples - 1)
      writeCloudHeightColor(z, actual, i * 3, min, max)
      refWriteHeightColor(z, expected, i * 3, min, max)
    }
    assertBitExactFloat32(actual, expected, `range [${min}, ${max}]`)
  }
})

test('decodePointCloudFrame matches reference swizzle and colors bit-for-bit on 65k height and RGB frames', () => {
  const count = 65536
  const rng = makeRng(77)
  const quantized = new Int16Array(count * 3)
  const rgb = new Uint8Array(count * 3)
  // Include explicit zero, negative zero boundary, and int16 extrema.
  quantized[0] = 0; quantized[1] = 0; quantized[2] = 0
  quantized[3] = -32768; quantized[4] = 32767; quantized[5] = -32768
  for (let i = 6; i < quantized.length; i++) quantized[i] = Math.floor((rng() - 0.5) * 65534)
  for (let i = 0; i < rgb.length; i++) rgb[i] = (rng() * 256) | 0

  const scale = Math.fround(0.005)
  const origin: [number, number, number] = [0.5, 0, -0.25]

  const expectedPositions = new Float32Array(count * 3)
  const expectedHeightColors = new Float32Array(count * 3)
  const expectedRgbColors = new Float32Array(count * 3)
  for (let i = 0; i < count; i++) {
    const off = i * 3
    const wx = quantized[off] * scale + origin[0]
    const wy = quantized[off + 1] * scale + origin[1]
    const wz = quantized[off + 2] * scale + origin[2]
    const [tx, ty, tz] = lingtuToThree([wx, wy, wz])
    expectedPositions[off] = tx
    expectedPositions[off + 1] = ty
    expectedPositions[off + 2] = tz
    refWriteHeightColor(wz, expectedHeightColors, off)
    expectedRgbColors[off] = rgb[off] / 255
    expectedRgbColors[off + 1] = rgb[off + 1] / 255
    expectedRgbColors[off + 2] = rgb[off + 2] / 255
  }

  const decodedHeight = decodePointCloudFrame(makePcldV2(quantized, scale, origin))
  assert.equal(decodedHeight.count, count)
  assertBitExactFloat32(decodedHeight.positions, expectedPositions, 'PCLD height positions')
  assertBitExactFloat32(decodedHeight.colors, expectedHeightColors, 'PCLD height colors')

  const decodedRgb = decodePointCloudFrame(makePcldV2(quantized, scale, origin, rgb, 'odom'))
  assert.equal(decodedRgb.count, count)
  assert.equal(decodedRgb.frameId, 'odom')
  assertBitExactFloat32(decodedRgb.positions, expectedPositions, 'PCLD rgb positions')
  assertBitExactFloat32(decodedRgb.colors, expectedRgbColors, 'PCLD rgb colors')
})

test('decodeBinaryMapChunks matches DataView reference on 60k-pt chunks with NaNs and optional bounds', () => {
  const total = 60_000
  const rng = makeRng(303)
  const buf = new ArrayBuffer(total * CHUNK_POINT_BYTES + 7)
  const view = new DataView(buf)
  const refPos = new Float32Array(total * 3)
  let out = 0
  let minX = Infinity, minY = Infinity, minZ = Infinity
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity

  for (let i = 0; i < total; i++) {
    const off = i * CHUNK_POINT_BYTES
    const bad = i % 997 === 0
    const x = bad ? Number.NaN : (rng() - 0.5) * 80
    const y = i % 1009 === 0 ? Infinity : (rng() - 0.5) * 80
    const z = -2 + rng() * 6
    view.setFloat32(off, x, true)
    view.setFloat32(off + 4, y, true)
    view.setFloat32(off + 8, z, true)
    view.setFloat32(off + 12, rng() * 100, true)

    const fx = view.getFloat32(off, true)
    const fy = view.getFloat32(off + 4, true)
    const fz = view.getFloat32(off + 8, true)
    if (Number.isFinite(fx) && Number.isFinite(fy) && Number.isFinite(fz)) {
      refPos[out++] = fx
      refPos[out++] = fy
      refPos[out++] = fz
      if (fx < minX) minX = fx
      if (fx > maxX) maxX = fx
      if (fy < minY) minY = fy
      if (fy > maxY) maxY = fy
      if (fz < minZ) minZ = fz
      if (fz > maxZ) maxZ = fz
    }
  }
  const refPacked = refPos.subarray(0, out)
  const refRange = refColorRangeAt(refPacked, 3, 2)!

  const decodedNoMeta = decodeBinaryMapChunks(buf)
  assertBitExactFloat32(decodedNoMeta.positions, refPacked, 'chunks no-meta positions')
  assert.deepEqual(decodedNoMeta.bounds, { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] })
  assert.deepEqual(decodedNoMeta.colorRange, refRange)
  assert.equal(decodedNoMeta.sourceCount, out / 3)

  const metaBounds = { min: [-50, -50, -5] as [number, number, number], max: [50, 50, 10] as [number, number, number] }
  const decodedWithMeta = decodeBinaryMapChunks(buf, { bounds: metaBounds, total_map_points: 500_000, count: total })
  assertBitExactFloat32(decodedWithMeta.positions, refPacked, 'chunks with-meta positions')
  assert.deepEqual(decodedWithMeta.bounds, metaBounds)
  assert.deepEqual(decodedWithMeta.colorRange, refRange)
  assert.equal(decodedWithMeta.sourceCount, 500_000)

  const empty = decodeBinaryMapChunks(new ArrayBuffer(0))
  assert.equal(empty.positions.length, 0)
  assert.deepEqual(empty.bounds, { min: [0, 0, 0], max: [0, 0, 0] })
  assert.deepEqual(empty.colorRange, { min: 0, max: 0 })
})

test('createSavedMapLayer and createSavedMapLayerFromChunks match reference geometry and colors on 65k clouds', () => {
  const count = 65536
  const rng = makeRng(505)
  const flat = new Float32Array(count * 3)
  const chunkBuf = new ArrayBuffer(count * CHUNK_POINT_BYTES)
  const view = new DataView(chunkBuf)
  const labels = new Array<number>(count)

  for (let i = 0; i < count; i++) {
    const x = (rng() - 0.5) * 40
    const y = i % 17 === 0 ? 0 : (rng() - 0.5) * 40
    const z = i % 1000 === 0 ? Number.NaN : -1.5 + rng() * 5.0
    flat[i * 3] = x
    flat[i * 3 + 1] = y
    flat[i * 3 + 2] = z
    view.setFloat32(i * CHUNK_POINT_BYTES, x, true)
    view.setFloat32(i * CHUNK_POINT_BYTES + 4, y, true)
    view.setFloat32(i * CHUNK_POINT_BYTES + 8, z, true)
    view.setFloat32(i * CHUNK_POINT_BYTES + 12, 1.0, true)
    labels[i] = i % 5
  }

  // Height mode with Z clipping: color range comes from full unfiltered flat array.
  const zFloor = -0.5
  const zCeil = 2.5
  const range = refColorRangeAt(flat, 3, 2)!
  const layer = createSavedMapLayer(flat, zFloor, zCeil)!
  const posAttr = layer.geometry.getAttribute('position') as THREE.BufferAttribute
  const colAttr = layer.geometry.getAttribute('color') as THREE.BufferAttribute

  const refPos = new Float32Array(count * 3)
  const refCol = new Float32Array(count * 3)
  let out = 0
  for (let i = 0; i < count; i++) {
    const wx = flat[i * 3], wy = flat[i * 3 + 1], wz = flat[i * 3 + 2]
    if (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz)) continue
    if (wz < zFloor || wz > zCeil) continue
    const [tx, ty, tz] = lingtuToThree([wx, wy, wz])
    refPos[out] = tx
    refPos[out + 1] = ty
    refPos[out + 2] = tz
    refWriteHeightColor(wz, refCol, out, range.min, range.max)
    out += 3
  }
  assertBitExactFloat32(posAttr.array as Float32Array, refPos.subarray(0, out), 'savedMap height positions')
  assertBitExactFloat32(colAttr.array as Float32Array, refCol.subarray(0, out), 'savedMap height colors')
  layer.geometry.dispose()
  ;(layer.material as THREE.Material).dispose()

  // Semantic mode parity with palette + fallback label colors.
  const mapScene = {
    layers: [{
      type: 'pointcloud',
      labels,
      palette: {
        '0': { color: '#ff0080' },
        '2': { color: '00ff40' },
        '3': { color: 'invalid' },
      },
    }],
  } as unknown as MapSceneEvent
  const semLayer = createSavedMapLayer(flat, SAVED_MAP_Z_FLOOR, SAVED_MAP_Z_CEIL, mapScene, undefined, 'semantic')!
  const semCol = semLayer.geometry.getAttribute('color').array as Float32Array
  // Point 0 has NaN z so it is skipped; verify full semantic buffer parity across all kept points.
  const refSemCol = new Float32Array(count * 3)
  let semOut = 0
  for (let i = 0; i < count; i++) {
    const wx = flat[i * 3], wy = flat[i * 3 + 1], wz = flat[i * 3 + 2]
    if (!Number.isFinite(wx) || !Number.isFinite(wy) || !Number.isFinite(wz)) continue
    const label = labels[i]
    if (label === 0) {
      refSemCol[semOut] = 1; refSemCol[semOut + 1] = 0; refSemCol[semOut + 2] = 128 / 255
    } else if (label === 2) {
      refSemCol[semOut] = 0; refSemCol[semOut + 1] = 1; refSemCol[semOut + 2] = 64 / 255
    } else {
      const hue = ((label * 47) % 360) / 360
      const x = (1 - Math.abs((hue * 6) % 2 - 1)) * 0.75
      const rgb = hue < 1 / 6 ? [0.75, x, 0.18]
        : hue < 2 / 6 ? [x, 0.75, 0.18]
          : hue < 3 / 6 ? [0.18, 0.75, x]
            : hue < 4 / 6 ? [0.18, x, 0.75]
              : hue < 5 / 6 ? [x, 0.18, 0.75]
                : [0.75, 0.18, x]
      refSemCol[semOut] = rgb[0]; refSemCol[semOut + 1] = rgb[1]; refSemCol[semOut + 2] = rgb[2]
    }
    semOut += 3
  }
  assertBitExactFloat32(semCol, refSemCol.subarray(0, semOut), 'savedMap semantic colors')
  semLayer.geometry.dispose()
  ;(semLayer.material as THREE.Material).dispose()

  // Chunk layer parity: quantile range is computed over the kept points.
  const chunkLayer = createSavedMapLayerFromChunks(chunkBuf, zFloor, zCeil)!
  const chunkPos = chunkLayer.geometry.getAttribute('position').array as Float32Array
  const chunkCol = chunkLayer.geometry.getAttribute('color').array as Float32Array
  const keptRange = refColorRangeAt(refPos.subarray(0, out), 3, 1)!
  const refChunkCol = new Float32Array(out)
  for (let off = 0; off < out; off += 3) {
    refWriteHeightColor(refPos[off + 1], refChunkCol, off, keptRange.min, keptRange.max)
  }
  assertBitExactFloat32(chunkPos, refPos.subarray(0, out), 'chunkLayer positions')
  assertBitExactFloat32(chunkCol, refChunkCol, 'chunkLayer colors')
  chunkLayer.geometry.dispose()
  ;(chunkLayer.material as THREE.Material).dispose()
})

test('pickVisiblePcdPoint and projectPcdPoint match reference exactly across 100k points and multiple clicks', () => {
  const count = 100_000
  const rng = makeRng(909)
  const points = new Float32Array(count * 3)
  for (let i = 0; i < count; i++) {
    points[i * 3] = (rng() - 0.5) * 40
    points[i * 3 + 1] = i % 23 === 0 ? 0 : (rng() - 0.5) * 40
    points[i * 3 + 2] = i % 5000 === 0 ? Number.NaN : -2 + rng() * 6
  }

  // Perspective camera viewing the scene from (0, -25, 12) looking at origin.
  const camera = new THREE.PerspectiveCamera(50, 1280 / 720, 0.2, 200)
  camera.position.set(0, 12, 25)
  camera.lookAt(0, 0, 0)
  camera.updateMatrixWorld()
  camera.updateProjectionMatrix()
  const mvpMat = new THREE.Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse)
  const mvp = new Float32Array(mvpMat.elements)

  // Verify projectPcdPoint parity on a sample including boundary & invalid points.
  for (let i = 0; i < 1000; i++) {
    const p = { x: points[i * 3], y: points[i * 3 + 1], z: points[i * 3 + 2] }
    const actual = projectPcdPoint(mvp, p, 1280, 720)
    const [tx, ty, tz] = lingtuToThree([p.x, p.y, p.z])
    const cx = mvp[0] * tx + mvp[4] * ty + mvp[8] * tz + mvp[12]
    const cy = mvp[1] * tx + mvp[5] * ty + mvp[9] * tz + mvp[13]
    const cz = mvp[2] * tx + mvp[6] * ty + mvp[10] * tz + mvp[14]
    const cw = mvp[3] * tx + mvp[7] * ty + mvp[11] * tz + mvp[15]
    const nx = cx / cw, ny = cy / cw, nz = cz / cw
    const valid = Number.isFinite(cw) && cw > 0
      && Number.isFinite(nx) && Number.isFinite(ny) && Number.isFinite(nz)
      && nx >= -1 && nx <= 1 && ny >= -1 && ny <= 1 && nz >= -1 && nz <= 1
    const expected = valid ? { x: (nx * 0.5 + 0.5) * 1280, y: (0.5 - ny * 0.5) * 720, depth: nz } : null
    assert.deepEqual(actual, expected)
  }

  // Verify pickVisiblePcdPoint parity across a 5x5 grid of clicks across the viewport.
  const clicks: Array<[number, number, number]> = []
  for (let gx = 0; gx < 5; gx++) {
    for (let gy = 0; gy < 5; gy++) {
      clicks.push([120 + gx * 260, 80 + gy * 140, gy % 2 === 0 ? Infinity : 1.5])
    }
  }
  for (const [cx, cy, maxZ] of clicks) {
    const actual = pickVisiblePcdPoint(points, mvp, 1280, 720, cx, cy, 18, PCD_POINT_SIZE_CSS * 2, maxZ)
    const expected = refPickVisiblePcdPoint(points, mvp, 1280, 720, cx, cy, 18, PCD_POINT_SIZE_CSS * 2, maxZ)
    assert.deepEqual(actual, expected, `click (${cx}, ${cy}) maxZ=${maxZ}`)
  }
})
