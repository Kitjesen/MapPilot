import * as THREE from 'three'

export type GoalMarkerStatus = 'pending' | 'ready' | 'blocked' | 'error'

export interface GoalBeaconVisual {
  root: THREE.Group
  beacon: THREE.Group
  pulseRing: THREE.Mesh | null
  pulsePeriodMs: number
  basePulseOpacity: number
  worldPosition: THREE.Vector3
}

export interface HoverGoalReticle {
  root: THREE.Group
  surfaceGroup: THREE.Group
  toleranceRing: THREE.LineLoop
  toleranceFill: THREE.Mesh
  dropLine: THREE.Line
  groundCross: THREE.LineSegments
}

const RETICLE_UP = new THREE.Vector3(0, 1, 0)

export const GOAL_MARKER_COLORS: Record<GoalMarkerStatus, number> = {
  pending: 0x2563eb,
  ready: 0x059669,
  blocked: 0xd97706,
  error: 0xdc2626,
}

const DEFAULT_TOLERANCE_RADIUS = 0.45
const DROP_LINE_THRESHOLD_M = 0.12

function buildDashedCircle(radius: number, color: number, opacity: number, renderOrder: number, segments = 64): THREE.LineLoop {
  const points: THREE.Vector3[] = []
  for (let i = 0; i < segments; i++) {
    const angle = (i / segments) * Math.PI * 2
    points.push(new THREE.Vector3(Math.cos(angle) * radius, 0, Math.sin(angle) * radius))
  }
  const geometry = new THREE.BufferGeometry().setFromPoints(points)
  const material = new THREE.LineDashedMaterial({
    color,
    dashSize: Math.max(0.08, radius * 0.2),
    gapSize: Math.max(0.05, radius * 0.13),
    transparent: true,
    opacity,
    depthTest: false,
    depthWrite: false,
  })
  const loop = new THREE.LineLoop(geometry, material)
  loop.computeLineDistances()
  loop.renderOrder = renderOrder
  return loop
}

function buildGroundCross(size: number, color: number, opacity: number, renderOrder: number): THREE.LineSegments {
  const geometry = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-size, 0, 0), new THREE.Vector3(size, 0, 0),
    new THREE.Vector3(0, 0, -size), new THREE.Vector3(0, 0, size),
  ])
  const cross = new THREE.LineSegments(
    geometry,
    new THREE.LineBasicMaterial({ color, transparent: true, opacity, depthTest: false, depthWrite: false }),
  )
  cross.renderOrder = renderOrder
  return cross
}

function buildCoreBeacon(color: number, renderOrderBase: number): THREE.Group {
  const beacon = new THREE.Group()
  beacon.name = 'goal-beacon'

  const outerRing = new THREE.Mesh(
    new THREE.RingGeometry(0.135, 0.185, 32),
    new THREE.MeshBasicMaterial({
      color,
      opacity: 0.45,
      transparent: true,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  outerRing.rotation.x = -Math.PI / 2
  outerRing.position.y = 0.006
  outerRing.renderOrder = renderOrderBase
  beacon.add(outerRing)

  const center = new THREE.Mesh(
    new THREE.CircleGeometry(0.082, 24),
    new THREE.MeshBasicMaterial({
      color,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  center.rotation.x = -Math.PI / 2
  center.position.y = 0.008
  center.renderOrder = renderOrderBase + 1
  beacon.add(center)

  const bullseye = new THREE.Mesh(
    new THREE.CircleGeometry(0.03, 20),
    new THREE.MeshBasicMaterial({
      color: 0xffffff,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  bullseye.rotation.x = -Math.PI / 2
  bullseye.position.y = 0.01
  bullseye.renderOrder = renderOrderBase + 2
  beacon.add(bullseye)

  // Slender vertical pin stem keeps the target readable over dense point clouds.
  const stem = new THREE.Mesh(
    new THREE.CylinderGeometry(0.009, 0.009, 0.4, 8),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.88,
      depthTest: false,
      depthWrite: false,
    }),
  )
  stem.position.y = 0.21
  stem.renderOrder = renderOrderBase + 1
  beacon.add(stem)

  const pinHead = new THREE.Mesh(
    new THREE.SphereGeometry(0.064, 18, 14),
    new THREE.MeshBasicMaterial({
      color,
      depthTest: false,
      depthWrite: false,
    }),
  )
  pinHead.position.y = 0.43
  pinHead.renderOrder = renderOrderBase + 2
  beacon.add(pinHead)

  const headHalo = new THREE.Mesh(
    new THREE.RingGeometry(0.082, 0.106, 24),
    new THREE.MeshBasicMaterial({
      color: 0xffffff,
      opacity: 0.85,
      transparent: true,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  headHalo.rotation.x = -Math.PI / 2
  headHalo.position.y = 0.43
  headHalo.renderOrder = renderOrderBase + 2
  beacon.add(headHalo)

  return beacon
}

export function attachOrbitGoalMarker(
  marker: THREE.Group,
  options: {
    status: GoalMarkerStatus
    toleranceRadius?: number
    elevationDelta?: number
  },
): { arrow: THREE.ArrowHelper; visual: GoalBeaconVisual } {
  const color = GOAL_MARKER_COLORS[options.status]
  const radius = Math.max(0.15, options.toleranceRadius ?? DEFAULT_TOLERANCE_RADIUS)
  const shouldPulse = options.status === 'pending' || options.status === 'ready'

  // True physical arrival tolerance footprint stays at real world scale.
  const toleranceFill = new THREE.Mesh(
    new THREE.CircleGeometry(radius, 40),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: options.status === 'error' ? 0.11 : 0.08,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  toleranceFill.name = 'goal-tolerance-fill'
  toleranceFill.rotation.x = -Math.PI / 2
  toleranceFill.position.y = 0.002
  toleranceFill.renderOrder = 48
  marker.add(toleranceFill)

  const toleranceRing = buildDashedCircle(radius, color, options.status === 'ready' ? 0.72 : 0.62, 49)
  toleranceRing.name = 'goal-tolerance-ring'
  toleranceRing.position.y = 0.003
  marker.add(toleranceRing)

  let pulseRing: THREE.Mesh | null = null
  if (shouldPulse) {
    pulseRing = new THREE.Mesh(
      new THREE.RingGeometry(0.14, 0.205, 36),
      new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity: 0.5,
        side: THREE.DoubleSide,
        depthTest: false,
        depthWrite: false,
      }),
    )
    pulseRing.name = 'goal-pulse-ring'
    pulseRing.rotation.x = -Math.PI / 2
    pulseRing.position.y = 0.005
    pulseRing.renderOrder = 49
    marker.add(pulseRing)
  }

  const beacon = buildCoreBeacon(color, 50)
  marker.add(beacon)

  const elevationDelta = options.elevationDelta ?? 0
  if (Math.abs(elevationDelta) > DROP_LINE_THRESHOLD_M) {
    const dropGeometry = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, -elevationDelta, 0),
    ])
    const dropLine = new THREE.Line(
      dropGeometry,
      new THREE.LineDashedMaterial({
        color,
        dashSize: 0.09,
        gapSize: 0.06,
        transparent: true,
        opacity: 0.62,
        depthTest: false,
        depthWrite: false,
      }),
    )
    dropLine.name = 'goal-drop-line'
    dropLine.computeLineDistances()
    dropLine.renderOrder = 48
    marker.add(dropLine)

    const groundCross = buildGroundCross(0.16, color, 0.65, 48)
    groundCross.name = 'goal-ground-projection'
    groundCross.position.y = -elevationDelta + 0.004
    marker.add(groundCross)
  }

  const arrow = new THREE.ArrowHelper(
    new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0, 0.025, 0),
    Math.max(0.45, radius * 1.05),
    color,
    0.11,
    0.07,
  )
  for (const part of [arrow.line, arrow.cone]) {
    const materials = Array.isArray(part.material) ? part.material : [part.material]
    materials.forEach(material => {
      material.depthTest = false
      material.depthWrite = false
    })
  }
  arrow.line.renderOrder = 51
  arrow.cone.renderOrder = 51
  arrow.visible = false
  marker.add(arrow)

  return {
    arrow,
    visual: {
      root: marker,
      beacon,
      pulseRing,
      pulsePeriodMs: options.status === 'pending' ? 1250 : 1850,
      basePulseOpacity: options.status === 'pending' ? 0.56 : 0.44,
      worldPosition: new THREE.Vector3(),
    },
  }
}

export function createActiveGoalMarker(toleranceRadius = DEFAULT_TOLERANCE_RADIUS): GoalBeaconVisual {
  const root = new THREE.Group()
  root.name = 'active-goal-marker'
  const color = GOAL_MARKER_COLORS.ready
  const radius = Math.max(0.15, toleranceRadius)

  const toleranceRing = buildDashedCircle(radius, color, 0.55, 45)
  toleranceRing.position.y = 0.003
  root.add(toleranceRing)

  const pulseRing = new THREE.Mesh(
    new THREE.RingGeometry(0.12, 0.18, 32),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.42,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  pulseRing.rotation.x = -Math.PI / 2
  pulseRing.position.y = 0.004
  pulseRing.renderOrder = 45
  root.add(pulseRing)

  const beacon = buildCoreBeacon(color, 46)
  root.add(beacon)

  return {
    root,
    beacon,
    pulseRing,
    pulsePeriodMs: 2100,
    basePulseOpacity: 0.38,
    worldPosition: new THREE.Vector3(),
  }
}

export function createHoverGoalReticle(): HoverGoalReticle {
  const root = new THREE.Group()
  root.name = 'hover-goal-reticle'
  root.visible = false
  const surfaceGroup = new THREE.Group()
  surfaceGroup.name = 'hover-goal-surface'
  root.add(surfaceGroup)
  const color = GOAL_MARKER_COLORS.pending

  // Unit-radius tolerance elements are scaled smoothly to the active tolerance radius.
  const toleranceFill = new THREE.Mesh(
    new THREE.CircleGeometry(1, 40),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.06,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  toleranceFill.rotation.x = -Math.PI / 2
  toleranceFill.position.y = 0.002
  toleranceFill.renderOrder = 40
  surfaceGroup.add(toleranceFill)

  const toleranceRing = buildDashedCircle(1, color, 0.42, 41)
  toleranceRing.position.y = 0.003
  surfaceGroup.add(toleranceRing)

  const innerRing = new THREE.Mesh(
    new THREE.RingGeometry(0.105, 0.135, 32),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.65,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  innerRing.rotation.x = -Math.PI / 2
  innerRing.position.y = 0.005
  innerRing.renderOrder = 42
  surfaceGroup.add(innerRing)

  const centerDot = new THREE.Mesh(
    new THREE.CircleGeometry(0.032, 16),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.82,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    }),
  )
  centerDot.rotation.x = -Math.PI / 2
  centerDot.position.y = 0.006
  centerDot.renderOrder = 43
  surfaceGroup.add(centerDot)

  const tickGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0.16, 0.005, 0), new THREE.Vector3(0.25, 0.005, 0),
    new THREE.Vector3(-0.16, 0.005, 0), new THREE.Vector3(-0.25, 0.005, 0),
    new THREE.Vector3(0, 0.005, 0.16), new THREE.Vector3(0, 0.005, 0.25),
    new THREE.Vector3(0, 0.005, -0.16), new THREE.Vector3(0, 0.005, -0.25),
  ])
  const ticks = new THREE.LineSegments(
    tickGeo,
    new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.6, depthTest: false, depthWrite: false }),
  )
  ticks.renderOrder = 42
  surfaceGroup.add(ticks)

  const dropGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, 0),
    new THREE.Vector3(0, -1, 0),
  ])
  const dropLine = new THREE.Line(
    dropGeo,
    new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.45, depthTest: false, depthWrite: false }),
  )
  dropLine.visible = false
  dropLine.renderOrder = 40
  root.add(dropLine)

  const groundCross = buildGroundCross(0.14, color, 0.5, 40)
  groundCross.visible = false
  root.add(groundCross)

  return { root, surfaceGroup, toleranceRing, toleranceFill, dropLine, groundCross }
}

export function updateHoverGoalReticle(
  reticle: HoverGoalReticle,
  point: THREE.Vector3 | null,
  floorY: number,
  toleranceRadius = DEFAULT_TOLERANCE_RADIUS,
  surfaceNormal?: THREE.Vector3 | null,
): void {
  if (!point) {
    reticle.root.visible = false
    return
  }
  const radius = Math.max(0.15, toleranceRadius)
  reticle.root.position.set(point.x, point.y + 0.015, point.z)
  if (reticle.surfaceGroup) {
    if (surfaceNormal && surfaceNormal.lengthSq() > 0.5) {
      reticle.surfaceGroup.quaternion.setFromUnitVectors(RETICLE_UP, surfaceNormal)
    } else {
      reticle.surfaceGroup.quaternion.identity()
    }
  }
  reticle.toleranceRing.scale.set(radius, 1, radius)
  reticle.toleranceFill.scale.set(radius, radius, 1)

  const dropDelta = point.y - floorY
  const elevated = Math.abs(dropDelta) > DROP_LINE_THRESHOLD_M
  reticle.dropLine.visible = elevated
  reticle.groundCross.visible = elevated
  if (elevated) {
    const pos = reticle.dropLine.geometry.getAttribute('position') as THREE.BufferAttribute
    pos.setY(1, -dropDelta)
    pos.needsUpdate = true
    reticle.groundCross.position.y = -dropDelta + 0.004
  }
  reticle.root.visible = true
}

export function updateGoalBeaconVisuals(
  visual: GoalBeaconVisual | null,
  camera: THREE.Camera,
  nowMs: number,
): void {
  if (!visual || !visual.root.visible) return
  visual.root.getWorldPosition(visual.worldPosition)
  const distance = camera.position.distanceTo(visual.worldPosition)
  // Keep the core pin legible across large maps while preserving true-scale tolerance rings.
  const beaconScale = Math.min(2.6, Math.max(0.78, distance * 0.078))
  visual.beacon.scale.setScalar(beaconScale)

  if (visual.pulseRing) {
    const phase = (nowMs % visual.pulsePeriodMs) / visual.pulsePeriodMs
    const eased = 1 - (1 - phase) * (1 - phase)
    const ringScale = 1 + eased * 1.15
    visual.pulseRing.scale.set(ringScale, ringScale, 1)
    const material = visual.pulseRing.material as THREE.MeshBasicMaterial
    material.opacity = visual.basePulseOpacity * (1 - phase)
  }
}
