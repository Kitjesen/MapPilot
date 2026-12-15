import * as THREE from 'three'
import { lingtuToThree } from '../../../services/coordinateFrame.ts'
import type { MapFloorLevel } from '../goalPicking.ts'
import { computeFloorExplodeOffset } from './floorExplode.ts'

export interface RulerPoint3D {
  x: number
  y: number
  z: number
}

export interface SpatialRulerMetrics {
  directDistanceM: number
  horizontalDistanceM: number
  deltaZM: number
  slopeDeg: number
}

export function computeSpatialRulerMetrics(a: RulerPoint3D, b: RulerPoint3D): SpatialRulerMetrics {
  const dx = b.x - a.x
  const dy = b.y - a.y
  const dz = b.z - a.z
  const horizontalDistanceM = Math.hypot(dx, dy)
  const directDistanceM = Math.hypot(horizontalDistanceM, dz)
  const slopeDeg = horizontalDistanceM > 1e-4
    ? (Math.atan2(Math.abs(dz), horizontalDistanceM) * 180) / Math.PI
    : (Math.abs(dz) > 1e-4 ? 90 : 0)
  return { directDistanceM, horizontalDistanceM, deltaZM: dz, slopeDeg }
}

function createRulerLabelTexture(text: string, darkTheme: boolean): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null
  const canvas = document.createElement('canvas')
  canvas.width = 512
  canvas.height = 80
  const ctx = canvas.getContext('2d')
  if (!ctx) return null

  ctx.clearRect(0, 0, canvas.width, canvas.height)
  ctx.font = '600 24px ui-monospace, SFMono-Regular, Menlo, monospace'
  const textWidth = Math.min(480, ctx.measureText(text).width + 38)
  const x0 = (canvas.width - textWidth) * 0.5
  ctx.fillStyle = darkTheme ? 'rgba(12, 20, 32, 0.92)' : 'rgba(255, 255, 255, 0.95)'
  ctx.strokeStyle = darkTheme ? 'rgba(56, 189, 248, 0.78)' : 'rgba(2, 132, 199, 0.65)'
  ctx.lineWidth = 3
  ctx.beginPath()
  ctx.roundRect(x0, 12, textWidth, 56, 28)
  ctx.fill()
  ctx.stroke()

  ctx.fillStyle = darkTheme ? '#e0f2fe' : '#0f172a'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, canvas.width * 0.5, 41)

  const texture = new THREE.CanvasTexture(canvas)
  texture.minFilter = THREE.LinearFilter
  return texture
}

/** Build a 3D laser ruler with endpoint beacons, elevation ΔZ triangle, and floating dimension pill. */
export function createSpatialRulerLayer(
  points: readonly RulerPoint3D[],
  options: {
    floors?: readonly MapFloorLevel[]
    explodeGap?: number
    darkTheme?: boolean
  } = {},
): { group: THREE.Group; textures: THREE.CanvasTexture[] } | null {
  if (points.length === 0) return null
  const group = new THREE.Group()
  group.name = 'spatial-ruler-3d'
  const textures: THREE.CanvasTexture[] = []
  const darkTheme = options.darkTheme ?? true
  const accentHex = darkTheme ? 0x38bdf8 : 0x0284c7
  const auxHex = darkTheme ? 0x94a3b8 : 0x475569

  const threePts = points.slice(0, 2).map(p => {
    const shift = computeFloorExplodeOffset(p.z, options.floors, options.explodeGap ?? 0)
    const [tx, ty, tz] = lingtuToThree([p.x, p.y, p.z + shift + 0.03])
    return new THREE.Vector3(tx, ty, tz)
  })

  for (const pt of threePts) {
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(0.065, 16, 12),
      new THREE.MeshBasicMaterial({ color: accentHex, depthTest: false, depthWrite: false }),
    )
    dot.position.copy(pt)
    dot.renderOrder = 55
    group.add(dot)

    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.10, 0.145, 28),
      new THREE.MeshBasicMaterial({
        color: accentHex,
        transparent: true,
        opacity: 0.72,
        side: THREE.DoubleSide,
        depthTest: false,
        depthWrite: false,
      }),
    )
    ring.rotation.x = -Math.PI / 2
    ring.position.set(pt.x, pt.y + 0.004, pt.z)
    ring.renderOrder = 54
    group.add(ring)
  }

  if (threePts.length === 2) {
    const [a, b] = threePts
    const metrics = computeSpatialRulerMetrics(points[0], points[1])

    const directLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([a, b]),
      new THREE.LineBasicMaterial({ color: accentHex, depthTest: false, depthWrite: false }),
    )
    directLine.renderOrder = 54
    group.add(directLine)

    // Draw right-triangle horizontal + ΔZ elevation helper when points span different heights.
    if (Math.abs(metrics.deltaZM) > 0.08) {
      const corner = new THREE.Vector3(b.x, a.y, b.z)
      const triGeo = new THREE.BufferGeometry().setFromPoints([a, corner, b])
      const triLine = new THREE.Line(
        triGeo,
        new THREE.LineDashedMaterial({
          color: auxHex,
          dashSize: 0.12,
          gapSize: 0.08,
          transparent: true,
          opacity: 0.75,
          depthTest: false,
          depthWrite: false,
        }),
      )
      triLine.computeLineDistances()
      triLine.renderOrder = 53
      group.add(triLine)
    }

    const labelText = Math.abs(metrics.deltaZM) > 0.08
      ? `${metrics.directDistanceM.toFixed(2)}m · ΔZ ${metrics.deltaZM >= 0 ? '+' : ''}${metrics.deltaZM.toFixed(2)}m · ${metrics.slopeDeg.toFixed(1)}°`
      : `${metrics.directDistanceM.toFixed(2)}m`
    const tex = createRulerLabelTexture(labelText, darkTheme)
    if (tex) {
      textures.push(tex)
      const sprite = new THREE.Sprite(new THREE.SpriteMaterial({
        map: tex,
        transparent: true,
        depthTest: false,
        depthWrite: false,
      }))
      sprite.position.set(
        0.5 * (a.x + b.x),
        Math.max(a.y, b.y) + 0.34,
        0.5 * (a.z + b.z),
      )
      sprite.scale.set(2.35, 0.37, 1)
      sprite.renderOrder = 56
      group.add(sprite)
    }
  }

  return { group, textures }
}
