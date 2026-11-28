export interface PointCloudPick { x: number; y: number; z: number }

export const PCD_POINT_SIZE_CSS = 2.2

export function projectPcdPoint(m: Float32Array, p: PointCloudPick, width: number, height: number) {
  // Inline LingTu (x, y, z) -> Three.js (x, z, -y) to avoid per-call tuple allocation.
  const x = p.x
  const y = p.z
  const z = 0 - p.y
  const cx = m[0]*x + m[4]*y + m[8]*z + m[12]
  const cy = m[1]*x + m[5]*y + m[9]*z + m[13]
  const cz = m[2]*x + m[6]*y + m[10]*z + m[14]
  const cw = m[3]*x + m[7]*y + m[11]*z + m[15]
  if (!(cw > 0 && cw < Infinity)) return null
  const nx = cx / cw, ny = cy / cw, nz = cz / cw
  if (!(nx >= -1 && nx <= 1 && ny >= -1 && ny <= 1 && nz >= -1 && nz <= 1)) return null
  return { x: (nx * 0.5 + 0.5) * width, y: (0.5 - ny * 0.5) * height, depth: nz }
}

export function pickVisiblePcdPoint(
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
  // Only keep depth for pixel centers in the click neighborhood, not the full canvas.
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

  // Hoist matrix elements and clip-space bounds of the click neighborhood so
  // points outside the click frustum are rejected before division or rasterization.
  // Pre-negate column 2 (m8..m11) to fold LingTu Y -> Three.js -Z without per-point negation.
  const m0 = mvp[0], m1 = mvp[1], m2 = mvp[2], m3 = mvp[3]
  const m4 = mvp[4], m5 = mvp[5], m6 = mvp[6], m7 = mvp[7]
  const nm8 = -mvp[8], nm9 = -mvp[9], nm10 = -mvp[10], nm11 = -mvp[11]
  const m12 = mvp[12], m13 = mvp[13], m14 = mvp[14], m15 = mvp[15]

  const eps = 1e-6
  const nxMin = Math.max(-1, ((left + 0.5 - radius) / width - 0.5) * 2) - eps
  const nxMax = Math.min(1, ((right + 0.5 + radius) / width - 0.5) * 2) + eps
  const nyMin = Math.max(-1, (0.5 - (bottom + 0.5 + radius) / height) * 2) - eps
  const nyMax = Math.min(1, (0.5 - (top + 0.5 - radius) / height) * 2) + eps

  const limit = points.length - 2
  for (let i = 0; i < limit; i += 3) {
    const pz = points[i + 2]
    if (pz > maxZ) continue
    const px = points[i]
    const py = points[i + 1]

    const cw = m3 * px + m7 * pz + nm11 * py + m15
    if (!(cw > 0 && cw < Infinity)) continue
    const cx = m0 * px + m4 * pz + nm8 * py + m12
    if (!(cx >= nxMin * cw && cx <= nxMax * cw)) continue
    const cy = m1 * px + m5 * pz + nm9 * py + m13
    if (!(cy >= nyMin * cw && cy <= nyMax * cw)) continue
    const cz = m2 * px + m6 * pz + nm10 * py + m14

    const nx = cx / cw
    const ny = cy / cw
    const nz = cz / cw
    if (!(nx >= -1 && nx <= 1 && ny >= -1 && ny <= 1 && nz >= -1 && nz <= 1)) continue

    const sx = (nx * 0.5 + 0.5) * width
    const sy = (0.5 - ny * 0.5) * height
    const x0 = Math.max(left, Math.ceil(sx - radius - 0.5))
    const x1 = Math.min(right, Math.floor(sx + radius - 0.5))
    if (x0 > x1) continue
    const y0 = Math.max(top, Math.ceil(sy - radius - 0.5))
    const y1 = Math.min(bottom, Math.floor(sy + radius - 0.5))
    if (y0 > y1) continue

    let rowOffset = (y0 - top) * columns - left
    for (let y = y0; y <= y1; y++) {
      const dy = y + 0.5 - sy
      const dy2 = dy * dy
      for (let x = x0; x <= x1; x++) {
        const dx = x + 0.5 - sx
        // Match the fragment shader's circular gl_PointCoord cutout and GL_LESS.
        if (dx * dx + dy2 > radiusSquared) continue
        const cell = rowOffset + x
        if (nz < depths[cell]) {
          depths[cell] = nz
          hits[cell] = i
        }
      }
      rowOffset += columns
    }
  }

  let bestIndex = -1
  let bestDistance = pickRadius * pickRadius
  let bestDepth = Infinity
  for (let y = top; y <= bottom; y++) {
    const dy = y + 0.5 - clickY
    const dy2 = dy * dy
    const rowOffset = (y - top) * columns - left
    for (let x = left; x <= right; x++) {
      const cell = rowOffset + x
      if (hits[cell] < 0) continue
      const dx = x + 0.5 - clickX
      const distance = dx * dx + dy2
      if (distance < bestDistance || (distance === bestDistance && depths[cell] < bestDepth)) {
        bestIndex = hits[cell]
        bestDistance = distance
        bestDepth = depths[cell]
      }
    }
  }
  return bestIndex < 0 ? null : { x: points[bestIndex], y: points[bestIndex + 1], z: points[bestIndex + 2] }
}
