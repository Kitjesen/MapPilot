import * as THREE from 'three'

/**
 * Sculpted zero-latency 3D wheeled-quadruped robot avatar (LingTu coordinates mapped to Three.js:
 * +X forward, +Y up, -Z left). Anchored at body/base origin (paws reach y ≈ -0.39 m).
 * Used immediately when URDF/STL/GLB meshes are absent or still streaming.
 */
export function createQuadrupedAvatar(): THREE.Group {
  const root = new THREE.Group()
  root.name = 'quadruped-procedural-avatar'

  const chassisMat = new THREE.MeshStandardMaterial({
    color: 0x263142,
    roughness: 0.42,
    metalness: 0.35,
  })
  const shellAccentMat = new THREE.MeshStandardMaterial({
    color: 0xdbe5f2,
    roughness: 0.36,
    metalness: 0.22,
  })
  const jointMat = new THREE.MeshStandardMaterial({
    color: 0x64748b,
    roughness: 0.45,
    metalness: 0.55,
  })
  const legMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    roughness: 0.48,
    metalness: 0.42,
  })
  const wheelMat = new THREE.MeshStandardMaterial({
    color: 0x161c26,
    roughness: 0.88,
    metalness: 0.08,
  })
  const lidarMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a,
    roughness: 0.28,
    metalness: 0.65,
  })
  const visorMat = new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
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

  const visor = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.034, 0.16), visorMat)
  visor.position.set(0.382, 0.016, 0)
  root.add(visor)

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
  const wheelGeo = new THREE.CylinderGeometry(0.072, 0.072, 0.044, 20)
  wheelGeo.rotateX(Math.PI / 2)
  const hubGeo = new THREE.CylinderGeometry(0.034, 0.034, 0.048, 14)
  hubGeo.rotateX(Math.PI / 2)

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

    const wheel = new THREE.Mesh(wheelGeo, wheelMat)
    wheel.position.set(0.01 * Math.sign(lx), -0.32, sideSign * 0.054)
    legGroup.add(wheel)

    const hub = new THREE.Mesh(hubGeo, jointMat)
    hub.position.copy(wheel.position)
    legGroup.add(hub)

    root.add(legGroup)
  }

  return root
}
