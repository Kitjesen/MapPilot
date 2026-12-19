import * as THREE from 'three'

export type QuadrupedAvatar = THREE.Group & {
  spinWheels: (distanceDeltaM: number) => void
}

const WHEEL_RADIUS_M = 0.072

/**
 * Sculpted zero-latency 3D wheeled-quadruped robot avatar (LingTu coordinates mapped to Three.js:
 * +X forward, +Y up, -Z left). Anchored at body/base origin (wheels touch y ≈ -0.39 m).
 * Used immediately when URDF/STL/GLB meshes are absent or still streaming.
 */
export function createQuadrupedAvatar(): QuadrupedAvatar {
  const root = new THREE.Group() as QuadrupedAvatar
  root.name = 'quadruped-procedural-avatar'

  const chassisMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    emissive: 0x243447,
    roughness: 0.36,
    metalness: 0.30,
  })
  const shellAccentMat = new THREE.MeshStandardMaterial({
    color: 0xf1f5f9,
    emissive: 0x3b4d63,
    roughness: 0.30,
    metalness: 0.14,
  })
  const jointMat = new THREE.MeshStandardMaterial({
    color: 0xb0c0d4,
    emissive: 0x243447,
    roughness: 0.38,
    metalness: 0.42,
  })
  const legMat = new THREE.MeshStandardMaterial({
    color: 0xe2e8f0,
    emissive: 0x2d3f54,
    roughness: 0.38,
    metalness: 0.28,
  })
  const wheelMat = new THREE.MeshStandardMaterial({
    color: 0x334155,
    emissive: 0x162032,
    roughness: 0.78,
    metalness: 0.14,
  })
  const spokeMat = new THREE.MeshStandardMaterial({
    color: 0xf1f5f9,
    emissive: 0x3b4d63,
    roughness: 0.32,
    metalness: 0.46,
  })
  const lidarMat = new THREE.MeshStandardMaterial({
    color: 0x334155,
    emissive: 0x162032,
    roughness: 0.28,
    metalness: 0.52,
  })
  const visorMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    toneMapped: false,
  })
  const tailMat = new THREE.MeshBasicMaterial({
    color: 0xf59e0b,
    toneMapped: false,
  })

  // Main armored torso + light top deck for immediate legibility against dark point clouds.
  const torso = new THREE.Mesh(new THREE.BoxGeometry(0.62, 0.13, 0.24), chassisMat)
  torso.position.set(0, 0.01, 0)
  root.add(torso)

  const topDeck = new THREE.Mesh(new THREE.BoxGeometry(0.50, 0.032, 0.21), shellAccentMat)
  topDeck.position.set(-0.01, 0.088, 0)
  root.add(topDeck)

  // Front nose cowling + crisp cyan forward visor strip.
  const nose = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.10, 0.21), chassisMat)
  nose.position.set(0.33, 0.005, 0)
  root.add(nose)

  const visor = new THREE.Mesh(new THREE.BoxGeometry(0.020, 0.038, 0.17), visorMat)
  visor.position.set(0.382, 0.016, 0)
  root.add(visor)

  // Rear warm amber marker bar makes forward/backward orientation readable from high orbit.
  const tailBar = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.030, 0.16), tailMat)
  tailBar.position.set(-0.312, 0.020, 0)
  root.add(tailBar)

  // Top + front dual-LiDAR domes (MID-360 silhouette).
  const topLidar = new THREE.Mesh(new THREE.CylinderGeometry(0.044, 0.048, 0.056, 18), lidarMat)
  topLidar.position.set(-0.14, 0.135, 0)
  root.add(topLidar)

  const topLidarRing = new THREE.Mesh(new THREE.CylinderGeometry(0.047, 0.047, 0.012, 18), visorMat)
  topLidarRing.position.set(-0.14, 0.144, 0)
  root.add(topLidarRing)

  const noseLidar = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.035, 0.044, 16), lidarMat)
  noseLidar.position.set(0.31, 0.082, 0)
  noseLidar.rotation.z = -0.55
  root.add(noseLidar)

  // Four wheeled-quadruped legs touching down cleanly to y = -0.39 m.
  const hipGeo = new THREE.CylinderGeometry(0.046, 0.046, 0.075, 14)
  hipGeo.rotateZ(Math.PI / 2)
  const thighGeo = new THREE.BoxGeometry(0.048, 0.22, 0.042)
  const calfGeo = new THREE.BoxGeometry(0.038, 0.23, 0.036)
  const wheelGeo = new THREE.CylinderGeometry(WHEEL_RADIUS_M, WHEEL_RADIUS_M, 0.044, 20)
  wheelGeo.rotateX(Math.PI / 2)
  const hubGeo = new THREE.CylinderGeometry(0.034, 0.034, 0.048, 14)
  hubGeo.rotateX(Math.PI / 2)
  const spokeGeo = new THREE.BoxGeometry(0.105, 0.014, 0.050)

  const wheelGroups: THREE.Group[] = []
  const legOffsets: ReadonlyArray<readonly [number, number]> = [
    [0.24, -0.155],  // Front-Left
    [0.24, 0.155],   // Front-Right
    [-0.24, -0.155], // Rear-Left
    [-0.24, 0.155],  // Rear-Right
  ]

  for (const [lx, lz] of legOffsets) {
    const legGroup = new THREE.Group()
    legGroup.position.set(lx, -0.01, lz)
    const sideSign = Math.sign(lz)

    const hip = new THREE.Mesh(hipGeo, jointMat)
    legGroup.add(hip)

    const thigh = new THREE.Mesh(thighGeo, legMat)
    thigh.position.set(lx > 0 ? -0.045 : 0.045, -0.105, sideSign * 0.032)
    thigh.rotation.z = lx > 0 ? -0.38 : 0.38
    legGroup.add(thigh)

    const calf = new THREE.Mesh(calfGeo, shellAccentMat)
    calf.position.set(lx > 0 ? -0.025 : 0.025, -0.245, sideSign * 0.042)
    calf.rotation.z = lx > 0 ? 0.34 : -0.34
    legGroup.add(calf)

    const wheelPivot = new THREE.Group()
    wheelPivot.position.set(0.01 * Math.sign(lx), -0.32, sideSign * 0.054)
    wheelPivot.add(new THREE.Mesh(wheelGeo, wheelMat))
    wheelPivot.add(new THREE.Mesh(hubGeo, jointMat))
    wheelPivot.add(new THREE.Mesh(spokeGeo, spokeMat))
    legGroup.add(wheelPivot)
    wheelGroups.push(wheelPivot)

    root.add(legGroup)
  }

  root.spinWheels = (distanceDeltaM: number) => {
    if (!Number.isFinite(distanceDeltaM) || Math.abs(distanceDeltaM) < 1e-5) return
    const angleDelta = -distanceDeltaM / WHEEL_RADIUS_M
    for (const w of wheelGroups) w.rotation.z += angleDelta
  }

  return root
}
