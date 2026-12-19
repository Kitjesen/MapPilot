import * as THREE from 'three'

export interface RobotGroundFx {
  root: THREE.Group
  triggerScanPulse: (nowMs: number) => void
  setTheme: (darkTheme: boolean) => void
  update: (threeX: number, groundY: number, threeZ: number, visible: boolean, nowMs: number, yaw?: number) => boolean
  dispose: () => void
}

function createContactShadowTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null
  const canvas = document.createElement('canvas')
  canvas.width = 128
  canvas.height = 128
  const ctx = canvas.getContext('2d')
  if (!ctx) return null
  const grad = ctx.createRadialGradient(64, 64, 10, 64, 64, 62)
  grad.addColorStop(0, 'rgba(0, 0, 0, 0.58)')
  grad.addColorStop(0.52, 'rgba(0, 0, 0, 0.24)')
  grad.addColorStop(1, 'rgba(0, 0, 0, 0.0)')
  ctx.fillStyle = grad
  ctx.fillRect(0, 0, 128, 128)
  const tex = new THREE.CanvasTexture(canvas)
  tex.minFilter = THREE.LinearFilter
  return tex
}

/**
 * Restrained ground anchor beneath the robot: soft contact shadow + crisp chassis footprint ring.
 * Intentionally avoids wide expanding radar waves that clutter spatial readability.
 */
export function createRobotGroundFx(darkTheme = true): RobotGroundFx {
  const root = new THREE.Group()
  root.name = 'robot-ground-fx'
  root.visible = false

  const shadowGeo = new THREE.PlaneGeometry(1.08, 1.08)
  shadowGeo.rotateX(-Math.PI / 2)
  const shadowTex = createContactShadowTexture()
  const shadowMat = new THREE.MeshBasicMaterial({
    map: shadowTex ?? undefined,
    color: shadowTex ? 0xffffff : 0x000000,
    transparent: true,
    opacity: shadowTex ? (darkTheme ? 0.76 : 0.42) : 0.22,
    depthWrite: false,
  })
  const shadowMesh = new THREE.Mesh(shadowGeo, shadowMat)
  shadowMesh.position.y = 0.012
  shadowMesh.renderOrder = 18
  root.add(shadowMesh)

  // Subtle inner contrast disc + crisp chassis ring + bold nose chevron keep robot heading legible inside dense scans.
  const discGeo = new THREE.CircleGeometry(0.345, 40)
  discGeo.rotateX(-Math.PI / 2)
  const discMat = new THREE.MeshBasicMaterial({
    color: darkTheme ? 0x090e17 : 0xf8fafc,
    transparent: true,
    opacity: darkTheme ? 0.38 : 0.28,
    side: THREE.DoubleSide,
    depthWrite: false,
  })
  const discMesh = new THREE.Mesh(discGeo, discMat)
  discMesh.position.y = 0.015
  discMesh.renderOrder = 31
  root.add(discMesh)

  const ringGeo = new THREE.RingGeometry(0.345, 0.405, 48)
  ringGeo.rotateX(-Math.PI / 2)
  const ringMat = new THREE.MeshBasicMaterial({
    color: darkTheme ? 0x38bdf8 : 0x0284c7,
    transparent: true,
    opacity: darkTheme ? 0.88 : 0.68,
    side: THREE.DoubleSide,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
  })
  const ringMesh = new THREE.Mesh(ringGeo, ringMat)
  ringMesh.position.y = 0.018
  ringMesh.renderOrder = 34
  root.add(ringMesh)

  const headingShape = new THREE.Shape()
  headingShape.moveTo(0.60, 0)
  headingShape.lineTo(0.42, 0.105)
  headingShape.lineTo(0.46, 0)
  headingShape.lineTo(0.42, -0.105)
  headingShape.closePath()
  const headingGeo = new THREE.ShapeGeometry(headingShape)
  headingGeo.rotateX(-Math.PI / 2)
  const headingMat = new THREE.MeshBasicMaterial({
    color: darkTheme ? 0x38bdf8 : 0x0284c7,
    transparent: true,
    opacity: darkTheme ? 0.96 : 0.82,
    side: THREE.DoubleSide,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
  })
  const headingMesh = new THREE.Mesh(headingGeo, headingMat)
  headingMesh.position.y = 0.02
  headingMesh.renderOrder = 35
  root.add(headingMesh)

  return {
    root,
    triggerScanPulse() {
      // No-op: removed exaggerated wide radar waves in favor of calm footprint grounding.
    },
    setTheme(nextDark) {
      shadowMat.opacity = shadowTex ? (nextDark ? 0.76 : 0.42) : 0.22
      discMat.color.setHex(nextDark ? 0x090e17 : 0xf8fafc)
      discMat.opacity = nextDark ? 0.38 : 0.28
      ringMat.color.setHex(nextDark ? 0x38bdf8 : 0x0284c7)
      ringMat.opacity = nextDark ? 0.88 : 0.68
      headingMat.color.setHex(nextDark ? 0x38bdf8 : 0x0284c7)
      headingMat.opacity = nextDark ? 0.96 : 0.82
    },
    update(threeX, groundY, threeZ, visible, _nowMs, yaw) {
      root.visible = visible
      if (visible) {
        root.position.set(threeX, groundY, threeZ)
        if (typeof yaw === 'number' && Number.isFinite(yaw)) {
          headingMesh.visible = true
          headingMesh.rotation.y = yaw
        } else {
          headingMesh.visible = false
        }
      }
      return false
    },
    dispose() {
      shadowGeo.dispose()
      shadowTex?.dispose()
      shadowMat.dispose()
      discGeo.dispose()
      discMat.dispose()
      ringGeo.dispose()
      ringMat.dispose()
      headingGeo.dispose()
      headingMat.dispose()
    },
  }
}
