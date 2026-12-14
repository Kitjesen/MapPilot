import * as THREE from 'three'
import type { MapFloorLevel } from '../goalPicking.ts'
import { computeFloorExplodeOffset } from './floorExplode.ts'

interface FloorPlateItem {
  floor: MapFloorLevel
  group: THREE.Group
  slabMat: THREE.MeshBasicMaterial
  borderMat: THREE.LineBasicMaterial
  badgeSprite: THREE.Sprite | null
}

export interface FloorPlatesLayer {
  root: THREE.Group
  updateState: (options: {
    explodeGap: number
    activeFloorIndex: number | null
    robotFloorIndex: number | null
    darkTheme: boolean
  }) => void
  dispose: () => void
}

const MAX_FOOTPRINT_SAMPLES = 40_000

function computeFloorFootprint(
  points: Float32Array | number[] | undefined,
  floor: MapFloorLevel,
): { minX: number; maxX: number; minY: number; maxY: number } | null {
  if (!points || points.length < 30) return null
  const total = Math.floor(points.length / 3)
  const stride = Math.max(1, Math.floor(total / MAX_FOOTPRINT_SAMPLES))
  const loZ = floor.z - 0.35
  const hiZ = floor.z + 0.65
  let minX = Infinity, maxX = -Infinity
  let minY = Infinity, maxY = -Infinity
  let hits = 0
  for (let p = 0; p < total; p += stride) {
    const off = p * 3
    const x = points[off]
    const y = points[off + 1]
    const z = points[off + 2]
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue
    if (z < loZ || z > hiZ) continue
    if (x < minX) minX = x
    if (x > maxX) maxX = x
    if (y < minY) minY = y
    if (y > maxY) maxY = y
    hits++
  }
  if (hits < 20 || maxX - minX < 0.8 || maxY - minY < 0.8) return null
  const pad = 0.25
  return { minX: minX - pad, maxX: maxX + pad, minY: minY - pad, maxY: maxY + pad }
}

function makeFloorBadgeTexture(
  label: string,
  elevationM: number,
  darkTheme: boolean,
  textures: THREE.CanvasTexture[],
): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null
  const canvas = document.createElement('canvas')
  canvas.width = 256
  canvas.height = 72
  const ctx = canvas.getContext('2d')
  if (!ctx) return null

  ctx.clearRect(0, 0, canvas.width, canvas.height)
  ctx.fillStyle = darkTheme ? 'rgba(15, 23, 36, 0.86)' : 'rgba(255, 255, 255, 0.90)'
  ctx.strokeStyle = darkTheme ? 'rgba(125, 211, 252, 0.55)' : 'rgba(2, 132, 199, 0.45)'
  ctx.lineWidth = 3
  ctx.beginPath()
  ctx.roundRect(10, 10, 236, 52, 26)
  ctx.fill()
  ctx.stroke()

  ctx.fillStyle = darkTheme ? '#e0f2fe' : '#0f172a'
  ctx.font = '700 26px ui-sans-serif, system-ui, sans-serif'
  ctx.textAlign = 'left'
  ctx.textBaseline = 'middle'
  ctx.fillText(label, 30, 37)

  ctx.fillStyle = darkTheme ? '#7dd3fc' : '#0369a1'
  ctx.font = '600 20px ui-monospace, SFMono-Regular, monospace'
  ctx.textAlign = 'right'
  ctx.fillText(`${elevationM >= 0 ? '+' : ''}${elevationM.toFixed(1)}m`, 226, 37)

  const texture = new THREE.CanvasTexture(canvas)
  texture.minFilter = THREE.LinearFilter
  textures.push(texture)
  return texture
}

/**
 * Create subtle translucent architectural floorplates and perimeter outlines for multi-floor maps.
 * Smoothly moves in lockstep with GPU Exploded View and highlights the active / robot floor.
 */
export function createFloorPlatesLayer(
  points: Float32Array | number[] | undefined,
  floors: readonly MapFloorLevel[],
  darkTheme = true,
): FloorPlatesLayer | null {
  if (!points || floors.length < 2) return null

  const root = new THREE.Group()
  root.name = 'architectural-floorplates'
  const items: FloorPlateItem[] = []
  const textures: THREE.CanvasTexture[] = []
  const geometries: THREE.BufferGeometry[] = []
  const materials: THREE.Material[] = []

  for (const floor of floors) {
    const fp = computeFloorFootprint(points, floor)
    if (!fp) continue
    const width = fp.maxX - fp.minX
    const depth = fp.maxY - fp.minY
    const cx = 0.5 * (fp.minX + fp.maxX)
    const cy = 0.5 * (fp.minY + fp.maxY)
    // LingTu (x, y, z) -> Three.js (x, z, -y)
    const threeX = cx
    const threeZ = -cy

    const group = new THREE.Group()
    group.position.set(threeX, floor.z - 0.015, threeZ)

    const slabGeo = new THREE.PlaneGeometry(width, depth)
    slabGeo.rotateX(-Math.PI / 2)
    const slabMat = new THREE.MeshBasicMaterial({
      color: darkTheme ? 0x1e3a5f : 0x94a3b8,
      transparent: true,
      opacity: darkTheme ? 0.045 : 0.055,
      depthWrite: false,
      side: THREE.DoubleSide,
    })
    const slab = new THREE.Mesh(slabGeo, slabMat)
    slab.renderOrder = 3
    group.add(slab)
    geometries.push(slabGeo)
    materials.push(slabMat)

    const hw = width * 0.5
    const hd = depth * 0.5
    const borderGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-hw, 0.004, -hd),
      new THREE.Vector3( hw, 0.004, -hd),
      new THREE.Vector3( hw, 0.004,  hd),
      new THREE.Vector3(-hw, 0.004,  hd),
      new THREE.Vector3(-hw, 0.004, -hd),
    ])
    const borderMat = new THREE.LineBasicMaterial({
      color: darkTheme ? 0x38bdf8 : 0x0284c7,
      transparent: true,
      opacity: 0.24,
      depthWrite: false,
    })
    const border = new THREE.Line(borderGeo, borderMat)
    border.renderOrder = 4
    group.add(border)
    geometries.push(borderGeo)
    materials.push(borderMat)

    let badgeSprite: THREE.Sprite | null = null
    const badgeTex = makeFloorBadgeTexture(floor.label, floor.z, darkTheme, textures)
    if (badgeTex) {
      const spriteMat = new THREE.SpriteMaterial({
        map: badgeTex,
        transparent: true,
        opacity: 0.92,
        depthTest: false,
        depthWrite: false,
      })
      badgeSprite = new THREE.Sprite(spriteMat)
      badgeSprite.position.set(hw + 0.65, 0.12, -hd)
      badgeSprite.scale.set(1.55, 0.44, 1)
      badgeSprite.renderOrder = 46
      badgeSprite.visible = false
      group.add(badgeSprite)
      materials.push(spriteMat)
    }

    root.add(group)
    items.push({ floor, group, slabMat, borderMat, badgeSprite })
  }

  if (items.length < 2) {
    geometries.forEach(g => g.dispose())
    materials.forEach(m => m.dispose())
    textures.forEach(t => t.dispose())
    return null
  }

  return {
    root,
    updateState({ explodeGap, activeFloorIndex, robotFloorIndex, darkTheme: nextDark }) {
      const exploded = explodeGap > 0.08
      for (const item of items) {
        const shift = computeFloorExplodeOffset(item.floor.z, floors, explodeGap)
        item.group.position.y = item.floor.z + shift - 0.015
        const isActive = activeFloorIndex === item.floor.index
        const isRobot = robotFloorIndex === item.floor.index
        const visible = activeFloorIndex === null || isActive || exploded
        item.group.visible = visible
        if (!visible) continue

        const storyHex = item.floor.index === 0 ? 0x3b82f6
          : item.floor.index === 1 ? 0x14b8a6
            : item.floor.index === 2 ? 0xf59e0b
              : 0x818cf8
        if (isActive || (exploded && isRobot)) {
          item.slabMat.color.setHex(storyHex)
          item.slabMat.opacity = exploded ? (nextDark ? 0.065 : 0.055) : (nextDark ? 0.038 : 0.04)
          item.borderMat.color.setHex(storyHex)
          item.borderMat.opacity = exploded ? 0.72 : 0.48
        } else {
          item.slabMat.color.setHex(nextDark ? 0x0f172a : 0x94a3b8)
          item.slabMat.opacity = exploded ? (nextDark ? 0.045 : 0.04) : (nextDark ? 0.018 : 0.025)
          item.borderMat.color.setHex(storyHex)
          item.borderMat.opacity = exploded ? 0.42 : 0.18
        }
        if (item.badgeSprite) {
          item.badgeSprite.visible = exploded
        }
      }
    },
    dispose() {
      geometries.forEach(g => g.dispose())
      materials.forEach(m => m.dispose())
      textures.forEach(t => t.dispose())
    },
  }
}
