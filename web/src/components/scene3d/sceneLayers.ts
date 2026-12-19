import * as THREE from 'three'
import { lingtuToThree } from '../../services/coordinateFrame.ts'
import type { SceneGraphEvent } from '../../types'
import { createStairAnnotations } from './stairAnnotations.ts'
import { createQuadrupedAvatar } from './robot/quadrupedAvatar.ts'
import type { MapFloorLevel } from './goalPicking.ts'
import { computeFloorExplodeOffset } from './layers/floorExplode.ts'
import type { StairAnnotation, StairDraft } from '../../types/stairs.ts'

export interface GridTransform {
  rows: number
  cols: number
  resolution: number
  origin: [number, number] | [number, number, number]
  yaw?: number
}

export function gridTransformKey(grid: GridTransform): string {
  return `${grid.rows}:${grid.cols}:${grid.resolution}:${grid.origin[0]}:${grid.origin[1]}:${grid.yaw ?? 0}`
}

export function elevationTransformKey(layer: GridTransform, minZ: number, maxZ: number): string {
  return `${gridTransformKey(layer)}:${minZ}:${maxZ}`
}

export function removeFrom(scene: THREE.Scene, obj: THREE.Object3D | undefined | null) {
  if (!obj) return
  scene.remove(obj)
  const geometries = new Set<THREE.BufferGeometry>()
  const materials = new Set<THREE.Material>()
  const textures = new Set<THREE.Texture>()
  obj.traverse(child => {
    if (child instanceof THREE.InstancedMesh) child.dispose()
    const mesh = child as THREE.Mesh
    if (mesh.geometry) geometries.add(mesh.geometry)
    if (mesh.material) (Array.isArray(mesh.material) ? mesh.material : [mesh.material])
      .forEach(material => {
        materials.add(material)
        const mapped = material as THREE.MeshStandardMaterial & { alphaMap?: THREE.Texture | null }
        for (const tex of [mapped.map, mapped.normalMap, mapped.roughnessMap, mapped.metalnessMap, mapped.emissiveMap, mapped.aoMap, mapped.alphaMap]) {
          if (tex && typeof tex.dispose === 'function') textures.add(tex)
        }
      })
  })
  geometries.forEach(geometry => geometry.dispose())
  textures.forEach(texture => texture.dispose())
  materials.forEach(material => material.dispose())
}

export function createPoseMarker(): THREE.Group & { spinFallbackWheels?: (distanceDeltaM: number) => void } {
  const group = new THREE.Group() as THREE.Group & { spinFallbackWheels?: (distanceDeltaM: number) => void }
  group.name = 'unidentified-robot-pose'
  const avatar = createQuadrupedAvatar()
  group.add(avatar)
  group.spinFallbackWheels = (distanceDeltaM: number) => avatar.spinWheels(distanceDeltaM)
  group.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0.36, 0.14, 0), 0.36, 0x38bdf8, 0.095, 0.055))
  return group
}

export function makeGoalLabel(title: string, color: string, textures: THREE.CanvasTexture[]) {
  const label = document.createElement('canvas')
  label.width = 384; label.height = 64
  const context = label.getContext('2d')
  if (!context) return
  const uiFont = getComputedStyle(document.documentElement).getPropertyValue('--font-ui').trim() || 'sans-serif'
  context.font = `500 26px ${uiFont}`; context.textAlign = 'center'; context.textBaseline = 'middle'
  const labelWidth = Math.min(372, context.measureText(title).width + 28)
  context.fillStyle = 'rgba(20, 28, 36, 0.94)'
  context.beginPath(); context.roundRect((384 - labelWidth) / 2, 8, labelWidth, 48, 16); context.fill()
  context.fillStyle = color; context.fillText(title, 192, 32)
  const texture = new THREE.CanvasTexture(label)
  textures.push(texture)
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthTest: false, depthWrite: false }))
  sprite.position.y = 0.38; sprite.center.set(.5, -.25); sprite.scale.set(1.6, 0.267, 1); sprite.renderOrder = 52
  return sprite
}

export interface RouteDraftLayerOptions {
  supportHeightM?: number
  cloudMinZ?: number | null
  cloudMaxZ?: number | null
  mapFloors?: readonly MapFloorLevel[]
  explodeGap?: number
  groundAt?: (x: number, y: number, nearZ: number) => number | null
}

export function createRouteDraftLayer(
  routeDraftPoints: Array<{ x: number; y: number; z: number }>,
  options: RouteDraftLayerOptions = {},
): { group: THREE.Group; textures: THREE.CanvasTexture[] } {
  const group = new THREE.Group()
  const textures: THREE.CanvasTexture[] = []
  const supportOffset = options.supportHeightM ?? 0
  const displayPositions: THREE.Vector3[] = []

  routeDraftPoints.forEach((point, index) => {
    const surfaceZ = point.z - supportOffset
    const explodeShift = computeFloorExplodeOffset(surfaceZ, options.mapFloors, options.explodeGap ?? 0)
    const inSlice = (options.cloudMinZ == null || surfaceZ >= options.cloudMinZ - 0.35)
      && (options.cloudMaxZ == null || surfaceZ <= options.cloudMaxZ + 0.35)
    const opacity = inSlice ? 1.0 : 0.28
    const [tx, ty, tz] = lingtuToThree([point.x, point.y, surfaceZ + explodeShift + 0.04])
    displayPositions.push(new THREE.Vector3(tx, ty + 0.005, tz))

    const marker = new THREE.Group()
    marker.position.set(tx, ty, tz)
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(0.09, 14, 10),
      new THREE.MeshBasicMaterial({ color: 0xd7e2ed, transparent: opacity < 1, opacity, depthTest: false }),
    )
    dot.renderOrder = 48
    marker.add(dot)

    const groundZ = options.groundAt?.(point.x, point.y, surfaceZ)
    if (typeof groundZ === 'number' && Math.abs(surfaceZ - groundZ) > 0.14) {
      const groundExplode = computeFloorExplodeOffset(groundZ, options.mapFloors, options.explodeGap ?? 0)
      const dropGeo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(0, (groundZ + groundExplode) - (surfaceZ + explodeShift), 0),
      ])
      const dropLine = new THREE.Line(dropGeo, new THREE.LineDashedMaterial({
        color: 0x94a3b8, dashSize: 0.08, gapSize: 0.06, transparent: true, opacity: opacity * 0.65, depthTest: false,
      }))
      dropLine.computeLineDistances()
      dropLine.renderOrder = 47
      marker.add(dropLine)
    }

    const canvas = document.createElement('canvas')
    canvas.width = 96
    canvas.height = 96
    const context = canvas.getContext('2d')
    if (context) {
      context.fillStyle = '#1e2935'
      context.beginPath()
      context.arc(48, 48, 42, 0, Math.PI * 2)
      context.fill()
      context.strokeStyle = '#e8eef4'
      context.lineWidth = 4
      context.stroke()
      context.fillStyle = '#f8fafc'
      context.font = '600 42px sans-serif'
      context.textAlign = 'center'
      context.textBaseline = 'middle'
      context.fillText(String(index + 1), 48, 50)
      const texture = new THREE.CanvasTexture(canvas)
      textures.push(texture)
      const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, opacity, depthTest: false }))
      sprite.position.y = 0.28
      sprite.scale.set(0.28, 0.28, 1)
      sprite.renderOrder = 49
      marker.add(sprite)
    }
    group.add(marker)
  })

  if (displayPositions.length > 1) {
    const geometry = new THREE.BufferGeometry().setFromPoints(displayPositions)
    const line = new THREE.Line(geometry, new THREE.LineDashedMaterial({
      color: 0xd7e2ed,
      dashSize: 0.1,
      gapSize: 0.08,
      opacity: 0.8,
      transparent: true,
      depthTest: false,
    }))
    line.computeLineDistances()
    line.renderOrder = 47
    group.add(line)
  }

  return { group, textures }
}

export function createSemanticSceneGraphLayer(
  sceneGraph: SceneGraphEvent,
): { group: THREE.Group; textures: THREE.CanvasTexture[] } {
  const group = new THREE.Group()
  const textures: THREE.CanvasTexture[] = []
  for (const obj of sceneGraph.objects) {
    const [tx, ty, tz] = lingtuToThree([obj.x, obj.y, obj.z ?? 0.5])
    const sphereGeo = new THREE.SphereGeometry(0.08, 8, 8)
    const conf = Math.max(0, Math.min(1, obj.confidence ?? 0.5))
    const sphereMat = new THREE.MeshBasicMaterial({ color: new THREE.Color().setHSL(conf * 0.33, 0.85, 0.55) })
    const sphere = new THREE.Mesh(sphereGeo, sphereMat)
    sphere.position.set(tx, ty, tz)
    group.add(sphere)

    const lineGeo = new THREE.BufferGeometry()
    lineGeo.setAttribute('position', new THREE.Float32BufferAttribute([tx, 0, tz, tx, ty, tz], 3))
    group.add(new THREE.Line(lineGeo, new THREE.LineBasicMaterial({ color: 0x44ffaa, opacity: 0.35, transparent: true })))

    const cv = document.createElement('canvas')
    cv.width = 160; cv.height = 44
    const ctx = cv.getContext('2d')
    if (!ctx) continue
    ctx.fillStyle = 'rgba(10,14,24,0.82)'
    ctx.beginPath()
    ;(ctx as CanvasRenderingContext2D & { roundRect: (...args: unknown[]) => void }).roundRect(2, 2, 156, 40, 8)
    ctx.fill()
    ctx.font = '600 20px sans-serif'
    ctx.fillStyle = '#bae6fd'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'middle'
    ctx.fillText(obj.label, 80, 22)
    const tex = new THREE.CanvasTexture(cv)
    textures.push(tex)
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true }))
    sprite.position.set(tx, ty + 0.36, tz)
    sprite.scale.set(0.65, 0.18, 1)
    group.add(sprite)
  }
  return { group, textures }
}

export function createStairAnnotationsLayer(
  stairAnnotations: StairAnnotation[],
  stairDraft: StairDraft | null | undefined,
): { group: THREE.Group; textures: THREE.CanvasTexture[] } {
  const group = createStairAnnotations(stairAnnotations, stairDraft)
  const textures: THREE.CanvasTexture[] = []
  group.traverse(object => {
    if (object.name !== 'stair-lower' && object.name !== 'stair-upper') return
    const canvas = document.createElement('canvas')
    canvas.width = 160; canvas.height = 48
    const context = canvas.getContext('2d')
    if (!context) return
    const uiFont = getComputedStyle(document.documentElement).getPropertyValue('--font-ui').trim() || 'sans-serif'
    context.font = `600 22px ${uiFont}`
    context.textAlign = 'center'; context.textBaseline = 'middle'
    context.fillStyle = 'rgba(16,21,29,0.88)'
    context.beginPath(); context.roundRect(22, 7, 116, 34, 6); context.fill()
    context.fillStyle = '#d9eaf6'
    context.fillText(object.name === 'stair-lower' ? '下入口' : '上入口', 80, 24)
    const texture = new THREE.CanvasTexture(canvas)
    textures.push(texture)
    const label = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, depthTest: false }))
    label.name = `${object.name}-label`
    label.position.y = 0.2
    label.scale.set(0.65, 0.195, 1)
    label.renderOrder = 45
    object.add(label)
  })
  return { group, textures }
}
