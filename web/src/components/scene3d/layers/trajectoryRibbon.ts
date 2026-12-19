import * as THREE from 'three'
import { lingtuToThree } from '../../../services/coordinateFrame.ts'
import { GO2_URDF } from '../robot/go2UrdfSpec.ts'
import { THUNDER_V4_DISPLAY_SCALE, THUNDER_V4_PHYSICAL_SIZE_M } from '../robot/thunderV4ModelSpec.ts'
import type { SafetyEnvelope } from './safetyEnvelope.ts'
import type { DisplayPathPoint } from './pathDisplay.ts'
import type { MapFloorLevel } from '../goalPicking.ts'
import { FLOOR_EXPLODE_GLSL, MAX_EXPLODE_FLOORS, packFloorElevations } from './floorExplode.ts'

export type TrajectoryRibbonKind = 'global' | 'local' | 'preview' | 'agent'
export type TrajectoryRibbonTone = 'default' | 'ready' | 'pending' | 'blocked' | 'error'

function go2PhysicalWidthM(): number {
  const hipY = Math.abs(GO2_URDF.joints.find(j => j.name === 'FL_hip_joint')?.origin.xyz[1] ?? 0.0465)
  const thighY = Math.abs(GO2_URDF.joints.find(j => j.name === 'FL_thigh_joint')?.origin.xyz[1] ?? 0.0955)
  // Foot-to-foot lateral span plus outer leg housing (~0.036 m each side) ≈ 0.36 m.
  return (hipY + thighY) * 2 + 0.072
}

export const DEFAULT_GO2_WIDTH_M = go2PhysicalWidthM()

/** Resolve the displayed robot's real body width so the trajectory matches its physical footprint. */
export function resolveRobotCorridorWidth(
  robotModel: 'go2' | 'thunder_v4' | undefined,
  safetyEnvelope?: SafetyEnvelope | null,
): number {
  if (safetyEnvelope && Number.isFinite(safetyEnvelope.radius) && safetyEnvelope.radius > 0) {
    return Math.max(0.32, Math.min(0.9, safetyEnvelope.radius * 2))
  }
  if (robotModel === 'thunder_v4') {
    return THUNDER_V4_PHYSICAL_SIZE_M.width * THUNDER_V4_DISPLAY_SCALE
  }
  return DEFAULT_GO2_WIDTH_M
}

// Visible full-width plateau spans |vSide| <= BODY_EDGE_RATIO; outer band (0.72..1.0) is soft feathering.
const BODY_EDGE_RATIO = 0.72

interface RibbonPalette {
  outer: number
  core: number
  pulse: number
  opacity: number
}

interface SmoothedVertex {
  x: number
  y: number
  z: number
  dist: number
  progress: number
  turn: number
  slope: number
}

const DARK_PALETTES: Record<TrajectoryRibbonKind, RibbonPalette> = {
  global: { outer: 0x2563eb, core: 0x60a5fa, pulse: 0xe0f2fe, opacity: 0.72 },
  local: { outer: 0x059669, core: 0x10b981, pulse: 0xa7f3d0, opacity: 1.05 },
  preview: { outer: 0x2563eb, core: 0x7dd3fc, pulse: 0xf0f9ff, opacity: 0.78 },
  agent: { outer: 0x0ea5e9, core: 0x7dd3fc, pulse: 0xf0f9ff, opacity: 0.76 },
}

const LIGHT_PALETTES: Record<TrajectoryRibbonKind, RibbonPalette> = {
  global: { outer: 0x1d4ed8, core: 0x3b82f6, pulse: 0xeff6ff, opacity: 0.62 },
  local: { outer: 0x047857, core: 0x10b981, pulse: 0x6ee7b7, opacity: 1.02 },
  preview: { outer: 0x2563eb, core: 0x0284c7, pulse: 0xf0f9ff, opacity: 0.68 },
  agent: { outer: 0x0284c7, core: 0x38bdf8, pulse: 0xf0f9ff, opacity: 0.64 },
}

const TONE_OVERRIDES_DARK: Partial<Record<TrajectoryRibbonTone, RibbonPalette>> = {
  ready: { outer: 0x2563eb, core: 0x60a5fa, pulse: 0xf0f7ff, opacity: 0.78 },
  pending: { outer: 0x3b82f6, core: 0x93c5fd, pulse: 0xf8fafc, opacity: 0.56 },
  blocked: { outer: 0xb45309, core: 0xf59e0b, pulse: 0xfef3c7, opacity: 0.72 },
  error: { outer: 0xb91c1c, core: 0xf87171, pulse: 0xfee2e2, opacity: 0.66 },
}

const TONE_OVERRIDES_LIGHT: Partial<Record<TrajectoryRibbonTone, RibbonPalette>> = {
  ready: { outer: 0x1d4ed8, core: 0x3b82f6, pulse: 0xffffff, opacity: 0.66 },
  pending: { outer: 0x2563eb, core: 0x60a5fa, pulse: 0xf8fafc, opacity: 0.48 },
  blocked: { outer: 0xb45309, core: 0xd97706, pulse: 0xfffbeb, opacity: 0.64 },
  error: { outer: 0xb91c1c, core: 0xdc2626, pulse: 0xfef2f2, opacity: 0.6 },
}

const RIBBON_CONFIG: Record<TrajectoryRibbonKind, {
  widthScale: number
  zBias: number
  renderOrder: number
  baseFlowRate: number
  waveSpatialFreq: number
  startFadeM: number
}> = {
  global: { widthScale: 0.44, zBias: 0.052, renderOrder: 44, baseFlowRate: 0.85, waveSpatialFreq: 1.0, startFadeM: 0.22 },
  local: { widthScale: 0.36, zBias: 0.074, renderOrder: 49, baseFlowRate: 1.35, waveSpatialFreq: 1.45, startFadeM: 0.05 },
  preview: { widthScale: 0.46, zBias: 0.060, renderOrder: 46, baseFlowRate: 0.95, waveSpatialFreq: 1.1, startFadeM: 0.18 },
  agent: { widthScale: 0.44, zBias: 0.064, renderOrder: 47, baseFlowRate: 0.9, waveSpatialFreq: 1.05, startFadeM: 0.18 },
}

const VERTEX_SHADER = /* glsl */ `
attribute float aSide;
attribute float aDist;
attribute float aProgress;
attribute float aTurn;
attribute float aSlope;

uniform vec4 uFloorExplode;
uniform float uFloorZs[${MAX_EXPLODE_FLOORS}];
${FLOOR_EXPLODE_GLSL}

varying float vSide;
varying float vDist;
varying float vProgress;
varying float vTurn;
varying float vSlope;

void main() {
  vSide = aSide;
  vDist = aDist;
  vProgress = aProgress;
  vTurn = aTurn;
  vSlope = aSlope;
  vec3 pos = position;
  int floorCount = int(uFloorExplode.y + 0.5);
  pos.y += computeFloorExplodeOffset(pos.y, uFloorZs, floorCount, uFloorExplode.x);
  gl_Position = projectionMatrix * modelViewMatrix * vec4(pos, 1.0);
}
`

const FRAGMENT_SHADER = /* glsl */ `
uniform float uPhase;
uniform float uTotalLength;
uniform float uOpacity;
uniform float uSpatialFreq;
uniform float uStartFadeM;
uniform vec3 uColorOuter;
uniform vec3 uColorCore;
uniform vec3 uColorPulse;
uniform vec3 uColorClimb;

varying float vSide;
varying float vDist;
varying float vProgress;
varying float vTurn;
varying float vSlope;

void main() {
  float side = abs(vSide);

  // Full-width silky floor band matching the robot body (|side| <= 0.72), feathering smoothly to zero at 1.0 (zero wireframe).
  float edgeMask = smoothstep(1.0, 0.72, side);
  float bodyBand = 1.0 - smoothstep(0.44, 0.76, side);
  float outerAura = exp(-pow(max(0.0, side - 0.48), 2.0) * 18.0) * edgeMask;
  float centerSpine = exp(-side * side * 14.0) * edgeMask;

  // Parabolic crescent light wave sweeping across the full robot-width ribbon (organic fluid motion).
  float curvedCoord = vDist - side * side * 0.34;
  float waveRaw = 0.5 + 0.5 * sin(curvedCoord * uSpatialFreq * 6.2831853 - uPhase * 6.2831853);
  float wave = pow(waveRaw, 2.25);
  float secondary = 0.5 + 0.5 * sin(vDist * 0.52 * 6.2831853 - uPhase * 0.45 * 6.2831853);
  float flow = mix(0.74, 1.0, wave) * mix(0.90, 1.0, secondary);

  // Crisp directional chevron highlight on stairs/ramps so multi-floor climbs read immediately.
  float chevronCoord = vDist - side * 0.48;
  float chevron = pow(0.5 + 0.5 * sin(chevronCoord * 3.2 * 6.2831853 - uPhase * 1.4 * 6.2831853), 4.0);
  float climbMix = smoothstep(0.18, 0.65, vSlope);

  // Emerge softly from beneath the robot paws without eating short MPPI local corridors.
  float startFade = smoothstep(0.0, min(uStartFadeM, max(0.04, uTotalLength * 0.18)), vDist);
  float endFade = smoothstep(1.0, 0.95, vProgress);
  float distToEnd = (1.0 - vProgress) * max(uTotalLength, 0.6);
  float tipBloom = exp(-distToEnd * distToEnd * 14.0) * bodyBand * 0.44;

  float turnBoost = clamp(vTurn, 0.0, 1.0) * 0.22;
  vec3 baseColor = mix(uColorOuter, uColorCore, clamp(bodyBand * 0.65 + centerSpine * 0.40 + turnBoost, 0.0, 1.0));
  baseColor = mix(baseColor, uColorClimb, climbMix * 0.52);
  vec3 finalColor = mix(baseColor, uColorPulse, clamp((centerSpine * 0.42 + bodyBand * 0.28) * wave + climbMix * chevron * 0.45 + tipBloom * 0.65, 0.0, 1.0));

  float alpha = (outerAura * 0.12 + bodyBand * 0.28 * flow + centerSpine * 0.56 * (0.72 + 0.35 * wave) + climbMix * chevron * 0.18 * bodyBand + tipBloom * 0.75)
    * startFade * endFade * uOpacity;

  if (alpha < 0.004) discard;
  gl_FragColor = vec4(finalColor, clamp(alpha, 0.0, 0.94));
}
`

function trajectoryFingerprint(points: readonly DisplayPathPoint[], zShift: number, bodyWidthM: number): string {
  const len = points.length
  if (len === 0) return '0'
  const first = points[0]
  const mid = points[len >> 1]
  const last = points[len - 1]
  let sum = 0
  const stride = Math.max(1, Math.floor(len / 16))
  for (let i = 0; i < len; i += stride) {
    const p = points[i]
    sum += p.x * 13.37 + p.y * 7.19 + (p.z ?? 0) * 3.11
  }
  return `${len}|${zShift.toFixed(3)}|${bodyWidthM.toFixed(3)}|${first.x.toFixed(3)},${first.y.toFixed(3)},${(first.z ?? 0).toFixed(3)}|${mid.x.toFixed(3)},${mid.y.toFixed(3)}|${last.x.toFixed(3)},${last.y.toFixed(3)},${(last.z ?? 0).toFixed(3)}|${sum.toFixed(3)}`
}

/**
 * Prepare a 3D polyline for wide-ribbon rendering while staying strictly faithful
 * to the planner's actual geometry (no invented shortcuts or corner cutting).
 */
export function smoothTrajectoryPoints(
  points: readonly DisplayPathPoint[],
  zShift = 0,
): SmoothedVertex[] {
  const deduped: Array<{ x: number; y: number; z: number }> = []
  for (let i = 0; i < points.length; i++) {
    const p = points[i]
    const z = (p.z ?? 0) + zShift
    if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || !Number.isFinite(z)) return []
    const [tx, ty, tz] = lingtuToThree([p.x, p.y, z])
    const prev = deduped[deduped.length - 1]
    if (!prev || Math.hypot(tx - prev.x, ty - prev.y, tz - prev.z) > 0.015) {
      deduped.push({ x: tx, y: ty, z: tz })
    }
  }
  if (deduped.length < 2) return []

  // Step 0: Collapse only strictly collinear redundant vertices (< 3 mm deviation)
  // so dense straight runs stay exact without shrinking real corner transitions.
  const cleaned: Array<{ x: number; y: number; z: number }> = [deduped[0]]
  for (let i = 1; i < deduped.length - 1; i++) {
    const a = cleaned[cleaned.length - 1]
    const b = deduped[i]
    const c = deduped[i + 1]
    const abx = c.x - a.x, aby = c.y - a.y, abz = c.z - a.z
    const abLenSq = abx * abx + aby * aby + abz * abz
    if (abLenSq > 1e-8) {
      const t = Math.max(0, Math.min(1, ((b.x - a.x) * abx + (b.y - a.y) * aby + (b.z - a.z) * abz) / abLenSq))
      const dx = b.x - (a.x + abx * t)
      const dy = b.y - (a.y + aby * t)
      const dz = b.z - (a.z + abz * t)
      if (dx * dx + dy * dy + dz * dz < 9e-6) continue
    }
    cleaned.push(b)
  }
  cleaned.push(deduped[deduped.length - 1])

  // Step 1: Micro-fillet sharp polyline corners (max 0.08 m radius, <= 2.3 cm vertex offset)
  // to preserve exact planned geometry while giving the ribbon clean tangent continuity.
  const filleted: Array<{ x: number; y: number; z: number }> = [cleaned[0]]
  for (let i = 1; i < cleaned.length - 1; i++) {
    const a = cleaned[i - 1]
    const b = cleaned[i]
    const c = cleaned[i + 1]
    const vx1 = b.x - a.x, vy1 = b.y - a.y, vz1 = b.z - a.z
    const vx2 = c.x - b.x, vy2 = c.y - b.y, vz2 = c.z - b.z
    const len1 = Math.hypot(vx1, vy1, vz1)
    const len2 = Math.hypot(vx2, vy2, vz2)
    if (len1 < 1e-4 || len2 < 1e-4) continue
    const ux1 = vx1 / len1, uy1 = vy1 / len1, uz1 = vz1 / len1
    const ux2 = vx2 / len2, uy2 = vy2 / len2, uz2 = vz2 / len2
    const dot = Math.max(-1, Math.min(1, ux1 * ux2 + uy1 * uy2 + uz1 * uz2))
    const radius = Math.min(0.08, len1 * 0.35, len2 * 0.35)
    if (dot > 0.996 || radius < 0.015) {
      filleted.push(b)
      continue
    }
    const pIn = { x: b.x - ux1 * radius, y: b.y - uy1 * radius, z: b.z - uz1 * radius }
    const pOut = { x: b.x + ux2 * radius, y: b.y + uy2 * radius, z: b.z + uz2 * radius }
    const angle = Math.acos(dot)
    const steps = Math.max(3, Math.min(8, Math.ceil((angle * radius) / 0.025)))
    for (let s = 0; s <= steps; s++) {
      const t = s / steps
      const inv = 1 - t
      filleted.push({
        x: inv * inv * pIn.x + 2 * inv * t * b.x + t * t * pOut.x,
        y: inv * inv * pIn.y + 2 * inv * t * b.y + t * t * pOut.y,
        z: inv * inv * pIn.z + 2 * inv * t * b.z + t * t * pOut.z,
      })
    }
  }
  filleted.push(cleaned[cleaned.length - 1])

  // Step 2: Subdivide long straight spans so lateral tapering and shading interpolate cleanly.
  const dense: Array<{ x: number; y: number; z: number }> = [filleted[0]]
  const maxStepM = 0.14
  for (let i = 1; i < filleted.length; i++) {
    const prev = dense[dense.length - 1]
    const next = filleted[i]
    const segLen = Math.hypot(next.x - prev.x, next.y - prev.y, next.z - prev.z)
    if (segLen < 0.01) continue
    const subs = Math.max(1, Math.ceil(segLen / maxStepM))
    for (let s = 1; s <= subs; s++) {
      const t = s / subs
      dense.push({
        x: prev.x + (next.x - prev.x) * t,
        y: prev.y + (next.y - prev.y) * t,
        z: prev.z + (next.z - prev.z) * t,
      })
    }
  }
  if (dense.length < 2) return []

  // Step 3: Arc length and smoothed local curvature intensity (0..1).
  const dists = new Float32Array(dense.length)
  for (let i = 1; i < dense.length; i++) {
    const a = dense[i - 1], b = dense[i]
    dists[i] = dists[i - 1] + Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z)
  }
  const totalLength = dists[dense.length - 1]
  if (totalLength < 1e-4) return []

  const rawTurn = new Float32Array(dense.length)
  for (let i = 1; i < dense.length - 1; i++) {
    const a = dense[i - 1], b = dense[i], c = dense[i + 1]
    const dx1 = b.x - a.x, dz1 = b.z - a.z
    const dx2 = c.x - b.x, dz2 = c.z - b.z
    const l1 = Math.hypot(dx1, dz1), l2 = Math.hypot(dx2, dz2)
    if (l1 > 1e-4 && l2 > 1e-4) {
      const dot = Math.max(-1, Math.min(1, (dx1 * dx2 + dz1 * dz2) / (l1 * l2)))
      const curvature = Math.acos(dot) / Math.max(0.05, 0.5 * (l1 + l2))
      rawTurn[i] = Math.min(1, curvature / 2.4)
    }
  }

  const out: SmoothedVertex[] = new Array(dense.length)
  for (let i = 0; i < dense.length; i++) {
    const prevTurn = rawTurn[Math.max(0, i - 1)]
    const nextTurn = rawTurn[Math.min(dense.length - 1, i + 1)]
    const smoothTurn = (prevTurn + rawTurn[i] * 2 + nextTurn) * 0.25
    const prevPt = dense[Math.max(0, i - 1)]
    const nextPt = dense[Math.min(dense.length - 1, i + 1)]
    const horizSpan = Math.hypot(nextPt.x - prevPt.x, nextPt.z - prevPt.z)
    const slope = horizSpan > 0.02 ? Math.min(1, Math.abs(nextPt.y - prevPt.y) / horizSpan * 1.4) : 0
    out[i] = {
      x: dense[i].x,
      y: dense[i].y,
      z: dense[i].z,
      dist: dists[i],
      progress: dists[i] / totalLength,
      turn: smoothTurn,
      slope,
    }
  }
  return out
}

function resolvePalette(kind: TrajectoryRibbonKind, darkTheme: boolean, tone: TrajectoryRibbonTone): RibbonPalette {
  if (tone !== 'default') {
    const override = (darkTheme ? TONE_OVERRIDES_DARK : TONE_OVERRIDES_LIGHT)[tone]
    if (override) return override
  }
  return (darkTheme ? DARK_PALETTES : LIGHT_PALETTES)[kind]
}

/**
 * Reusable GPU-pooled frameless 3D volumetric trajectory ribbon.
 * Zero outer wireframes, zero per-frame allocations, theme-aware and velocity-coupled.
 */
export class TrajectoryRibbonPool {
  readonly group: THREE.Group
  readonly mesh: THREE.Mesh
  private readonly kind: TrajectoryRibbonKind
  private geometry!: THREE.BufferGeometry
  private readonly material: THREE.ShaderMaterial
  private capacitySamples = 0
  private positions = new Float32Array(0)
  private sides = new Float32Array(0)
  private dists = new Float32Array(0)
  private progresses = new Float32Array(0)
  private turns = new Float32Array(0)
  private slopes = new Float32Array(0)
  private indices = new Uint32Array(0)
  private readonly floorZs = new Float32Array(MAX_EXPLODE_FLOORS).fill(1e6)
  private lastSignature = ''
  private lastTickMs = 0
  private darkTheme = true
  private tone: TrajectoryRibbonTone = 'default'
  private opacityScale = 1
  private totalLength = 0

  constructor(kind: TrajectoryRibbonKind, initialSamples = 96) {
    this.kind = kind
    const cfg = RIBBON_CONFIG[kind]
    const palette = resolvePalette(kind, this.darkTheme, this.tone)

    this.group = new THREE.Group()
    this.group.name = `trajectory-ribbon-${kind}`
    this.group.visible = false

    this.allocate(Math.max(32, initialSamples))

    this.material = new THREE.ShaderMaterial({
      vertexShader: VERTEX_SHADER,
      fragmentShader: FRAGMENT_SHADER,
      uniforms: {
        uPhase: { value: 0 },
        uTotalLength: { value: 1 },
        uOpacity: { value: palette.opacity },
        uSpatialFreq: { value: cfg.waveSpatialFreq },
        uStartFadeM: { value: cfg.startFadeM },
        uColorOuter: { value: new THREE.Color(palette.outer) },
        uColorCore: { value: new THREE.Color(palette.core) },
        uColorPulse: { value: new THREE.Color(palette.pulse) },
        uColorClimb: { value: new THREE.Color(0xf59e0b) },
        uFloorExplode: { value: new THREE.Vector4(0, 0, 0, 0) },
        uFloorZs: { value: this.floorZs },
      },
      transparent: true,
      depthTest: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -2,
    })

    this.mesh = new THREE.Mesh(this.geometry, this.material)
    this.mesh.renderOrder = cfg.renderOrder
    this.mesh.frustumCulled = false
    this.group.add(this.mesh)
  }

  private allocate(samples: number) {
    this.capacitySamples = samples
    const vertexCount = samples * 2
    const indexCount = (samples - 1) * 6
    this.positions = new Float32Array(vertexCount * 3)
    this.sides = new Float32Array(vertexCount)
    this.dists = new Float32Array(vertexCount)
    this.progresses = new Float32Array(vertexCount)
    this.turns = new Float32Array(vertexCount)
    this.slopes = new Float32Array(vertexCount)
    this.indices = new Uint32Array(indexCount)
    for (let i = 0; i < samples - 1; i++) {
      const v = i * 2
      const idx = i * 6
      this.indices[idx] = v
      this.indices[idx + 1] = v + 1
      this.indices[idx + 2] = v + 2
      this.indices[idx + 3] = v + 1
      this.indices[idx + 4] = v + 3
      this.indices[idx + 5] = v + 2
    }
    const nextGeometry = new THREE.BufferGeometry()
    nextGeometry.setAttribute('position', new THREE.BufferAttribute(this.positions, 3))
    nextGeometry.setAttribute('aSide', new THREE.BufferAttribute(this.sides, 1))
    nextGeometry.setAttribute('aDist', new THREE.BufferAttribute(this.dists, 1))
    nextGeometry.setAttribute('aProgress', new THREE.BufferAttribute(this.progresses, 1))
    nextGeometry.setAttribute('aTurn', new THREE.BufferAttribute(this.turns, 1))
    nextGeometry.setAttribute('aSlope', new THREE.BufferAttribute(this.slopes, 1))
    nextGeometry.setIndex(new THREE.BufferAttribute(this.indices, 1))
    nextGeometry.setDrawRange(0, 0)
    const oldGeometry = this.geometry
    this.geometry = nextGeometry
    if (this.mesh) {
      this.mesh.geometry = nextGeometry
    }
    oldGeometry?.dispose()
  }

  private syncUniformColors() {
    const palette = resolvePalette(this.kind, this.darkTheme, this.tone)
    this.material.uniforms.uColorOuter.value.setHex(palette.outer)
    this.material.uniforms.uColorCore.value.setHex(palette.core)
    this.material.uniforms.uColorPulse.value.setHex(palette.pulse)
    this.material.uniforms.uOpacity.value = palette.opacity * this.opacityScale
  }

  setTheme(darkTheme: boolean) {
    if (this.darkTheme === darkTheme) return
    this.darkTheme = darkTheme
    this.syncUniformColors()
  }

  setTone(tone: TrajectoryRibbonTone) {
    if (this.tone === tone) return
    this.tone = tone
    this.syncUniformColors()
  }

  setOpacityScale(scale: number) {
    const clamped = Math.max(0, Math.min(1.25, scale))
    if (Math.abs(this.opacityScale - clamped) < 1e-3) return
    this.opacityScale = clamped
    this.syncUniformColors()
  }

  setFloorExplode(floors: readonly MapFloorLevel[] | undefined, explodeGap: number) {
    const count = packFloorElevations(floors, this.floorZs)
    const u = this.material.uniforms.uFloorExplode.value as THREE.Vector4
    u.set(count >= 2 && Number.isFinite(explodeGap) && explodeGap > 0 ? explodeGap : 0, count, 0, 0)
  }

  /** Advance travelling light phase smoothly without phase jumps when velocity changes. */
  tick(nowMs: number, robotSpeedMps = 0) {
    if (!this.group.visible) {
      this.lastTickMs = nowMs
      return
    }
    const dt = this.lastTickMs > 0 ? Math.min(0.05, Math.max(0, (nowMs - this.lastTickMs) * 0.001)) : 0
    this.lastTickMs = nowMs
    const cfg = RIBBON_CONFIG[this.kind]
    const speedFactor = Math.max(0, Math.min(2.5, Number.isFinite(robotSpeedMps) ? robotSpeedMps : 0))
    const flowRate = cfg.baseFlowRate + speedFactor * 0.65
    this.material.uniforms.uPhase.value = (this.material.uniforms.uPhase.value + dt * flowRate) % 1000
  }

  /** Update ribbon vertices from LingTu world coordinates. Returns true when GPU buffers changed. */
  update(points: readonly DisplayPathPoint[], visible: boolean, zShift = 0, bodyWidthM = DEFAULT_GO2_WIDTH_M): boolean {
    if (!visible || points.length < 2) {
      const changed = this.group.visible || this.lastSignature !== ''
      this.group.visible = false
      this.geometry.setDrawRange(0, 0)
      this.lastSignature = ''
      this.totalLength = 0
      return changed
    }

    const cfg = RIBBON_CONFIG[this.kind]
    const effectiveShift = zShift + cfg.zBias
    const safeWidth = Number.isFinite(bodyWidthM) && bodyWidthM > 0.1 ? bodyWidthM : DEFAULT_GO2_WIDTH_M
    const signature = trajectoryFingerprint(points, effectiveShift, safeWidth)
    if (signature === this.lastSignature && this.group.visible) return false

    const samples = smoothTrajectoryPoints(points, effectiveShift)
    if (samples.length < 2) {
      const changed = this.group.visible || this.lastSignature !== ''
      this.group.visible = false
      this.geometry.setDrawRange(0, 0)
      this.lastSignature = ''
      this.totalLength = 0
      return changed
    }

    if (samples.length > this.capacitySamples) {
      let next = this.capacitySamples
      while (next < samples.length) next *= 2
      this.allocate(next)
    }

    const n = samples.length
    this.totalLength = samples[n - 1].dist
    this.material.uniforms.uTotalLength.value = Math.max(0.2, this.totalLength)
    // Extrude mesh slightly wider than body width so the optical plateau (|side| <= BODY_EDGE_RATIO) equals exact robot width.
    const meshHalfWidth = (safeWidth * 0.5 * cfg.widthScale) / BODY_EDGE_RATIO

    let lastSideX = 1
    let lastSideZ = 0
    let prevLeftX = 0
    let prevLeftZ = 0
    let prevRightX = 0
    let prevRightZ = 0
    for (let i = 0; i < n; i++) {
      const cur = samples[i]
      const prev = samples[Math.max(0, i - 1)]
      const next = samples[Math.min(n - 1, i + 1)]
      const dx1 = cur.x - prev.x
      const dz1 = cur.z - prev.z
      const l1 = Math.hypot(dx1, dz1)
      const dx2 = next.x - cur.x
      const dz2 = next.z - cur.z
      const l2 = Math.hypot(dx2, dz2)

      let sx = lastSideX
      let sz = lastSideZ
      let miterScale = 1
      if (l1 > 1e-5 && l2 > 1e-5) {
        // Bisector normal with bounded miter preserves robot width around gentle bends.
        const n1x = dz1 / l1
        const n1z = -dx1 / l1
        const n2x = dz2 / l2
        const n2z = -dx2 / l2
        const bx = n1x + n2x
        const bz = n1z + n2z
        const bLen = Math.hypot(bx, bz)
        if (bLen > 1e-5) {
          sx = bx / bLen
          sz = bz / bLen
          miterScale = Math.min(this.kind === 'local' ? 1.15 : 1.33, 1 / Math.max(0.75, sx * n1x + sz * n1z))
        } else {
          sx = n2x
          sz = n2z
        }
        lastSideX = sx
        lastSideZ = sz
      } else if (l2 > 1e-5) {
        sx = dz2 / l2
        sz = -dx2 / l2
        lastSideX = sx
        lastSideZ = sz
      } else if (l1 > 1e-5) {
        sx = dz1 / l1
        sz = -dx1 / l1
        lastSideX = sx
        lastSideZ = sz
      }

      // Stay full robot width on straights, subtly widening on turns to show true swept body envelope.
      const endTaper = cur.progress > 0.93 ? 1 - 0.10 * ((cur.progress - 0.93) / 0.07) : 1
      const sweptGain = this.kind === 'local' ? 1 : 1 + cur.turn * 0.22
      const hw = meshHalfWidth * endTaper * miterScale * sweptGain

      let lx = cur.x - sx * hw
      let lz = cur.z - sz * hw
      let rx = cur.x + sx * hw
      let rz = cur.z + sz * hw

      // Hinge inner edge on tight turns so a wide corridor ribbon never self-folds,
      // but never pin to a distant vertex (which stretches sharp bends into a solid fan).
      if (i > 0 && l1 > 1e-5) {
        const ux = dx1 / l1
        const uz = dz1 / l1
        const maxHingeSq = (hw * 1.45) * (hw * 1.45)
        if ((lx - prevLeftX) * ux + (lz - prevLeftZ) * uz < 0) {
          const dSq = (prevLeftX - cur.x) ** 2 + (prevLeftZ - cur.z) ** 2
          if (dSq <= maxHingeSq) {
            lx = prevLeftX
            lz = prevLeftZ
          } else {
            lx = cur.x
            lz = cur.z
          }
        }
        if ((rx - prevRightX) * ux + (rz - prevRightZ) * uz < 0) {
          const dSq = (prevRightX - cur.x) ** 2 + (prevRightZ - cur.z) ** 2
          if (dSq <= maxHingeSq) {
            rx = prevRightX
            rz = prevRightZ
          } else {
            rx = cur.x
            rz = cur.z
          }
        }
      }
      prevLeftX = lx
      prevLeftZ = lz
      prevRightX = rx
      prevRightZ = rz

      const vLeft = i * 2
      const vRight = vLeft + 1

      this.positions[vLeft * 3] = lx
      this.positions[vLeft * 3 + 1] = cur.y
      this.positions[vLeft * 3 + 2] = lz

      this.positions[vRight * 3] = rx
      this.positions[vRight * 3 + 1] = cur.y
      this.positions[vRight * 3 + 2] = rz

      this.sides[vLeft] = -1
      this.sides[vRight] = 1
      this.dists[vLeft] = cur.dist
      this.dists[vRight] = cur.dist
      this.progresses[vLeft] = cur.progress
      this.progresses[vRight] = cur.progress
      this.turns[vLeft] = cur.turn
      this.turns[vRight] = cur.turn
      this.slopes[vLeft] = cur.slope
      this.slopes[vRight] = cur.slope
    }

    const activeVertices = n * 2
    const posAttr = this.geometry.getAttribute('position') as THREE.BufferAttribute
    const sideAttr = this.geometry.getAttribute('aSide') as THREE.BufferAttribute
    const distAttr = this.geometry.getAttribute('aDist') as THREE.BufferAttribute
    const progAttr = this.geometry.getAttribute('aProgress') as THREE.BufferAttribute
    const turnAttr = this.geometry.getAttribute('aTurn') as THREE.BufferAttribute
    const slopeAttr = this.geometry.getAttribute('aSlope') as THREE.BufferAttribute
    if (typeof posAttr.clearUpdateRanges === 'function') {
      posAttr.clearUpdateRanges()
      posAttr.addUpdateRange(0, activeVertices * 3)
      for (const attr of [sideAttr, distAttr, progAttr, turnAttr, slopeAttr]) {
        attr.clearUpdateRanges()
        attr.addUpdateRange(0, activeVertices)
      }
    }
    posAttr.needsUpdate = true
    sideAttr.needsUpdate = true
    distAttr.needsUpdate = true
    progAttr.needsUpdate = true
    turnAttr.needsUpdate = true
    slopeAttr.needsUpdate = true
    this.geometry.setDrawRange(0, (n - 1) * 6)

    this.group.visible = true
    this.lastSignature = signature
    return true
  }

  getLength(): number {
    return this.totalLength
  }

  dispose() {
    this.geometry.dispose()
    this.material.dispose()
  }
}
