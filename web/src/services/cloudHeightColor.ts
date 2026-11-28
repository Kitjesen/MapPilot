// A fixed map-height scale keeps a stationary surface the same color as scans arrive.
export const CLOUD_HEIGHT_MIN = -1
export const CLOUD_HEIGHT_MAX = 2.5
export const HEIGHT_COLORS = [
  [0.02, 0.16, 1.0],
  [0.0, 0.85, 1.0],
  [0.12, 0.95, 0.22],
  [1.0, 0.85, 0.02],
  [1.0, 0.16, 0.02],
] as const

export const CLOUD_HEIGHT_GRADIENT = `linear-gradient(to right, ${HEIGHT_COLORS.map(
  color => `rgb(${color.map(channel => Math.round(channel * 255)).join(' ')})`,
).join(', ')})`

export const CLOUD_HEIGHT_GLSL = `vec3 cloudHeightColor(float ratio) {
  float t = clamp(ratio, 0.0, 1.0) * ${(HEIGHT_COLORS.length - 1).toFixed(1)};
  ${HEIGHT_COLORS.map((rgb, i) => `vec3 h${i} = vec3(${rgb.map(v => v.toFixed(2)).join(', ')});`).join('\n  ')}
  ${HEIGHT_COLORS.slice(0, -1).map((_, i) =>
    `if (t <= ${(i + 1).toFixed(1)}) return mix(h${i}, h${i + 1}, t - ${i.toFixed(1)});`).join('\n  ')}
  return h${HEIGHT_COLORS.length - 1};
}`

// Restrained architectural palette for dark theme: quiet slate floor -> cool cyan-steel -> bright silver walls.
export const STRUCTURE_HEIGHT_COLORS = [
  [0.19, 0.24, 0.31],
  [0.27, 0.43, 0.54],
  [0.44, 0.65, 0.76],
  [0.72, 0.81, 0.88],
  [0.91, 0.94, 0.97],
] as const

// Architectural CAD palette for light theme: quiet mist floor -> slate-blue -> crisp ink-navy walls.
export const STRUCTURE_HEIGHT_COLORS_LIGHT = [
  [0.78, 0.82, 0.86],
  [0.54, 0.64, 0.74],
  [0.32, 0.46, 0.59],
  [0.19, 0.30, 0.42],
  [0.11, 0.17, 0.26],
] as const

export const CLOUD_STRUCTURE_GRADIENT = `linear-gradient(to right, ${STRUCTURE_HEIGHT_COLORS.map(
  color => `rgb(${color.map(channel => Math.round(channel * 255)).join(' ')})`,
).join(', ')})`

export const CLOUD_STRUCTURE_GLSL = `vec3 cloudStructureColor(float ratio) {
  float t = clamp(ratio, 0.0, 1.0) * ${(STRUCTURE_HEIGHT_COLORS.length - 1).toFixed(1)};
  ${STRUCTURE_HEIGHT_COLORS.map((rgb, i) => `vec3 s${i} = vec3(${rgb.map(v => v.toFixed(2)).join(', ')});`).join('\n  ')}
  ${STRUCTURE_HEIGHT_COLORS.slice(0, -1).map((_, i) =>
    `if (t <= ${(i + 1).toFixed(1)}) return mix(s${i}, s${i + 1}, t - ${i.toFixed(1)});`).join('\n  ')}
  return s${STRUCTURE_HEIGHT_COLORS.length - 1};
}`

export const CLOUD_STRUCTURE_LIGHT_GLSL = `vec3 cloudStructureLightColor(float ratio) {
  float t = clamp(ratio, 0.0, 1.0) * ${(STRUCTURE_HEIGHT_COLORS_LIGHT.length - 1).toFixed(1)};
  ${STRUCTURE_HEIGHT_COLORS_LIGHT.map((rgb, i) => `vec3 l${i} = vec3(${rgb.map(v => v.toFixed(2)).join(', ')});`).join('\n  ')}
  ${STRUCTURE_HEIGHT_COLORS_LIGHT.slice(0, -1).map((_, i) =>
    `if (t <= ${(i + 1).toFixed(1)}) return mix(l${i}, l${i + 1}, t - ${i.toFixed(1)});`).join('\n  ')}
  return l${STRUCTURE_HEIGHT_COLORS_LIGHT.length - 1};
}`

// Packed [r, dr, g, dg, b, db] per color segment for branchless single-table interpolation.
const HEIGHT_SEGMENTS = HEIGHT_COLORS.length - 1
const HEIGHT_MAX_INDEX = HEIGHT_SEGMENTS - 1
const HEIGHT_LUT = new Float64Array(HEIGHT_SEGMENTS * 6)
for (let i = 0; i < HEIGHT_SEGMENTS; i++) {
  const base = i * 6
  HEIGHT_LUT[base] = HEIGHT_COLORS[i][0]
  HEIGHT_LUT[base + 1] = HEIGHT_COLORS[i + 1][0] - HEIGHT_COLORS[i][0]
  HEIGHT_LUT[base + 2] = HEIGHT_COLORS[i][1]
  HEIGHT_LUT[base + 3] = HEIGHT_COLORS[i + 1][1] - HEIGHT_COLORS[i][1]
  HEIGHT_LUT[base + 4] = HEIGHT_COLORS[i][2]
  HEIGHT_LUT[base + 5] = HEIGHT_COLORS[i + 1][2] - HEIGHT_COLORS[i][2]
}

const QUANTILE_SAMPLE_LIMIT = 65536
const TAIL_SAMPLE_COUNT = 256
const TAIL_BUCKET_CAP = 8192
const tailSampleBuf = new Float64Array(TAIL_SAMPLE_COUNT)
let quantileScratchF32: Float32Array | null = null
let quantileScratchF64: Float64Array | null = null
let tailLoF32: Float32Array | null = null
let tailHiF32: Float32Array | null = null
let tailLoF64: Float64Array | null = null
let tailHiF64: Float64Array | null = null

function getScratchF32(size: number): Float32Array {
  if (size <= QUANTILE_SAMPLE_LIMIT) {
    if (!quantileScratchF32) quantileScratchF32 = new Float32Array(QUANTILE_SAMPLE_LIMIT)
    return quantileScratchF32
  }
  return new Float32Array(size)
}

function getScratchF64(size: number): Float64Array {
  if (size <= QUANTILE_SAMPLE_LIMIT) {
    if (!quantileScratchF64) quantileScratchF64 = new Float64Array(QUANTILE_SAMPLE_LIMIT)
    return quantileScratchF64
  }
  return new Float64Array(size)
}

function getTailBuffersF32(): [Float32Array, Float32Array] {
  if (!tailLoF32) tailLoF32 = new Float32Array(TAIL_BUCKET_CAP)
  if (!tailHiF32) tailHiF32 = new Float32Array(TAIL_BUCKET_CAP)
  return [tailLoF32, tailHiF32]
}

function getTailBuffersF64(): [Float64Array, Float64Array] {
  if (!tailLoF64) tailLoF64 = new Float64Array(TAIL_BUCKET_CAP)
  if (!tailHiF64) tailHiF64 = new Float64Array(TAIL_BUCKET_CAP)
  return [tailLoF64, tailHiF64]
}

function quickselect(values: Float32Array | Float64Array, target: number, lo: number, hi: number): void {
  while (lo < hi) {
    const mid = (lo + hi) >>> 1
    const a = values[lo]
    const b = values[mid]
    const c = values[hi]
    const pivot = a < b
      ? (b < c ? b : a < c ? c : a)
      : (a < c ? a : b < c ? c : b)

    let i = lo
    let j = hi
    while (i <= j) {
      while (values[i] < pivot) i++
      while (values[j] > pivot) j--
      if (i <= j) {
        const tmp = values[i]
        values[i] = values[j]
        values[j] = tmp
        i++
        j--
      }
    }

    if (target <= j) {
      hi = j
    } else if (target >= i) {
      lo = i
    } else {
      return
    }
  }
}

/** In-place O(N) selection of exact p2/p98 height quantiles over finite values[0..count-1]. */
export function selectHeightQuantiles(
  values: Float32Array | Float64Array,
  count: number,
): { min: number; max: number } | null {
  if (count <= 0) return null
  const loIdx = Math.floor((count - 1) * 0.02)
  const hiIdx = Math.ceil((count - 1) * 0.98)
  if (loIdx === 0 && hiIdx === count - 1) {
    let min = values[0]
    let max = min
    for (let i = 1; i < count; i++) {
      const v = values[i]
      if (v < min) min = v
      if (v > max) max = v
    }
    return { min, max }
  }
  quickselect(values, loIdx, 0, count - 1)
  const min = values[loIdx]
  if (hiIdx > loIdx) quickselect(values, hiIdx, loIdx + 1, count - 1)
  return { min, max: values[hiIdx] }
}

export function cloudHeightRange(points: ArrayLike<number>): { min: number; max: number } | null {
  let min = Infinity, max = -Infinity
  const len = points.length
  for (let i = 0; i + 2 < len; i += 3) {
    const x = points[i]
    const y = points[i + 1]
    const z = points[i + 2]
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue
    if (z < min) min = z
    if (z > max) max = z
  }
  return Number.isFinite(min) ? { min, max } : null
}

/** Exact p2/p98 quantile range at any strided offset (zOffset=2 for LingTu XYZ, zOffset=1 for Three.js XZY). */
export function cloudColorRangeAt(
  points: ArrayLike<number>,
  stride: number,
  zOffset: number,
): { min: number; max: number } | null {
  const len = points.length
  if (len <= zOffset) return null
  const step = Math.max(1, Math.ceil(len / stride / QUANTILE_SAMPLE_LIMIT)) * stride
  const maxSamples = Math.floor((len - 1 - zOffset) / step) + 1
  const isF32 = points instanceof Float32Array

  // For large clouds, estimate conservative tail pivots from 256 samples so only
  // the ~5% tails are written into L1-resident scratch buffers; fall back to full
  // quickselect if either quantile lands outside the tail buckets.
  if (maxSamples > 1024) {
    const sampleStride = Math.max(1, Math.floor(maxSamples / TAIL_SAMPLE_COUNT)) * step
    let sCount = 0
    for (let i = zOffset; i < len && sCount < TAIL_SAMPLE_COUNT; i += sampleStride) {
      const z = points[i]
      if (Number.isFinite(z)) tailSampleBuf[sCount++] = z
    }
    if (sCount >= 64) {
      tailSampleBuf.subarray(0, sCount).sort()
      const pivotLo = tailSampleBuf[Math.min(sCount - 1, Math.ceil(sCount * 0.055))]
      const pivotHi = tailSampleBuf[Math.max(0, Math.floor(sCount * 0.945))]
      const [loBuf, hiBuf] = isF32 ? getTailBuffersF32() : getTailBuffersF64()
      let count = 0
      let nL = 0
      let nEqLo = 0
      let nH = 0
      let nEqHi = 0
      if (isF32) {
        const src = points
        for (let i = zOffset; i < len; i += step) {
          const z = src[i]
          if (!Number.isFinite(z)) continue
          count++
          if (z <= pivotLo) {
            if (z < pivotLo) {
              if (nL < TAIL_BUCKET_CAP) loBuf[nL] = z
              nL++
            } else {
              nEqLo++
            }
          }
          if (z >= pivotHi) {
            if (z > pivotHi) {
              if (nH < TAIL_BUCKET_CAP) hiBuf[nH] = z
              nH++
            } else {
              nEqHi++
            }
          }
        }
      } else {
        for (let i = zOffset; i < len; i += step) {
          const z = points[i]
          if (!Number.isFinite(z)) continue
          count++
          if (z <= pivotLo) {
            if (z < pivotLo) {
              if (nL < TAIL_BUCKET_CAP) loBuf[nL] = z
              nL++
            } else {
              nEqLo++
            }
          }
          if (z >= pivotHi) {
            if (z > pivotHi) {
              if (nH < TAIL_BUCKET_CAP) hiBuf[nH] = z
              nH++
            } else {
              nEqHi++
            }
          }
        }
      }
      if (count === 0) return null
      const loIdx = Math.floor((count - 1) * 0.02)
      const hiIdx = Math.ceil((count - 1) * 0.98)
      let loVal = Number.NaN
      if (loIdx < nL && nL <= TAIL_BUCKET_CAP) {
        quickselect(loBuf, loIdx, 0, nL - 1)
        loVal = loBuf[loIdx]
      } else if (loIdx >= nL && loIdx < nL + nEqLo) {
        loVal = pivotLo
      }
      let hiVal = Number.NaN
      const hiStart = count - nH
      if (hiIdx >= hiStart && nH <= TAIL_BUCKET_CAP) {
        const relHi = hiIdx - hiStart
        quickselect(hiBuf, relHi, 0, nH - 1)
        hiVal = hiBuf[relHi]
      } else if (hiIdx >= hiStart - nEqHi && hiIdx < hiStart) {
        hiVal = pivotHi
      }
      if (Number.isFinite(loVal) && Number.isFinite(hiVal)) {
        return { min: loVal, max: hiVal }
      }
    }
  }

  // Use Float32Array for Float32Array inputs and Float64Array for JS arrays to keep bit-exact parity.
  const scratch = isF32 ? getScratchF32(maxSamples) : getScratchF64(maxSamples)
  let count = 0
  for (let i = zOffset; i < len; i += step) {
    const z = points[i]
    if (Number.isFinite(z)) scratch[count++] = z
  }
  return selectHeightQuantiles(scratch, count)
}

/** Display scale only: isolated extreme heights must not flatten the main scene's colors. */
export function cloudColorRange(points: ArrayLike<number>, stride = 3): { min: number; max: number } | null {
  return cloudColorRangeAt(points, stride, 2)
}

export function writeCloudHeightColor(
  z: number, out: Float32Array, offset: number,
  min = CLOUD_HEIGHT_MIN, max = CLOUD_HEIGHT_MAX,
): void {
  const span = max - min
  let t = span > 0 ? (z - min) / span : 0.5
  if (t < 0) t = 0
  else if (t > 1) t = 1
  const scaled = t * HEIGHT_SEGMENTS
  const index = scaled >= HEIGHT_MAX_INDEX ? HEIGHT_MAX_INDEX : scaled | 0
  const fraction = scaled - index
  const base = index * 6
  out[offset] = HEIGHT_LUT[base] + HEIGHT_LUT[base + 1] * fraction
  out[offset + 1] = HEIGHT_LUT[base + 2] + HEIGHT_LUT[base + 3] * fraction
  out[offset + 2] = HEIGHT_LUT[base + 4] + HEIGHT_LUT[base + 5] * fraction
}
