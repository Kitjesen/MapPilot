import * as THREE from 'three'

export interface RobotGroundFx {
  root: THREE.Group
  triggerScanPulse: (nowMs: number) => void
  setTheme: (darkTheme: boolean) => void
  update: (threeX: number, groundY: number, threeZ: number, visible: boolean, nowMs: number) => boolean
  dispose: () => void
}

const PULSE_DURATION_MS = 680
const PULSE_MIN_GAP_MS = 420
const PULSE_MAX_RADIUS = 5.2

function createContactShadowTexture(): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null
  const canvas = document.createElement('canvas')
  canvas.width = 128
  canvas.height = 128
  const ctx = canvas.getContext('2d')
  if (!ctx) return null
  const grad = ctx.createRadialGradient(64, 64, 8, 64, 64, 62)
  grad.addColorStop(0, 'rgba(0, 0, 0, 0.56)')
  grad.addColorStop(0.55, 'rgba(0, 0, 0, 0.24)')
  grad.addColorStop(1, 'rgba(0, 0, 0, 0.0)')
  ctx.fillStyle = grad
  ctx.fillRect(0, 0, 128, 128)
  const tex = new THREE.CanvasTexture(canvas)
  tex.minFilter = THREE.LinearFilter
  return tex
}

const PULSE_VERTEX_SHADER = /* glsl */ `
varying vec2 vUv;
void main() {
  vUv = uv;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}
`

const PULSE_FRAGMENT_SHADER = /* glsl */ `
precision highp float;
uniform float uProgress;
uniform vec3 uColor;
uniform float uMaxOpacity;
varying vec2 vUv;

void main() {
  vec2 p = vUv * 2.0 - 1.0;
  float r = length(p);
  if (r > 1.0) discard;
  float waveR = clamp(uProgress, 0.0, 1.0);
  float ring = exp(-pow((r - waveR) * 16.0, 2.0));
  float trail = smoothstep(max(0.0, waveR - 0.26), waveR, r) * step(r, waveR) * 0.28;
  float fade = (1.0 - waveR) * smoothstep(0.0, 0.08, waveR);
  float alpha = (ring + trail) * fade * uMaxOpacity;
  if (alpha < 0.004) discard;
  gl_FragColor = vec4(uColor, alpha);
}
`

/**
 * Robot contact shadow + lightweight LiDAR sweep pulse ring anchored on the floor beneath the quadruped.
 */
export function createRobotGroundFx(darkTheme = true): RobotGroundFx {
  const root = new THREE.Group()
  root.name = 'robot-ground-fx'
  root.visible = false

  const shadowGeo = new THREE.PlaneGeometry(1.15, 1.15)
  shadowGeo.rotateX(-Math.PI / 2)
  const shadowTex = createContactShadowTexture()
  const shadowMat = new THREE.MeshBasicMaterial({
    map: shadowTex ?? undefined,
    color: shadowTex ? 0xffffff : 0x000000,
    transparent: true,
    opacity: shadowTex ? (darkTheme ? 0.78 : 0.42) : 0.22,
    depthWrite: false,
  })
  const shadowMesh = new THREE.Mesh(shadowGeo, shadowMat)
  shadowMesh.position.y = 0.012
  shadowMesh.renderOrder = 18
  root.add(shadowMesh)

  const pulseGeo = new THREE.PlaneGeometry(PULSE_MAX_RADIUS * 2, PULSE_MAX_RADIUS * 2)
  pulseGeo.rotateX(-Math.PI / 2)
  const pulseUniforms = {
    uProgress: { value: 1.0 },
    uColor: { value: new THREE.Color(darkTheme ? 0x38bdf8 : 0x0284c7) },
    uMaxOpacity: { value: darkTheme ? 0.34 : 0.24 },
  }
  const pulseMat = new THREE.ShaderMaterial({
    vertexShader: PULSE_VERTEX_SHADER,
    fragmentShader: PULSE_FRAGMENT_SHADER,
    uniforms: pulseUniforms,
    transparent: true,
    depthWrite: false,
    blending: darkTheme ? THREE.AdditiveBlending : THREE.NormalBlending,
  })
  const pulseMesh = new THREE.Mesh(pulseGeo, pulseMat)
  pulseMesh.position.y = 0.02
  pulseMesh.renderOrder = 19
  pulseMesh.visible = false
  root.add(pulseMesh)

  let pulseStartedAt = -1e9
  let lastTriggerAt = -1e9

  return {
    root,
    triggerScanPulse(nowMs) {
      if (nowMs - lastTriggerAt < PULSE_MIN_GAP_MS) return
      lastTriggerAt = nowMs
      pulseStartedAt = nowMs
    },
    setTheme(nextDark) {
      shadowMat.opacity = shadowTex ? (nextDark ? 0.78 : 0.42) : 0.22
      pulseUniforms.uColor.value.setHex(nextDark ? 0x38bdf8 : 0x0284c7)
      pulseUniforms.uMaxOpacity.value = nextDark ? 0.34 : 0.24
      pulseMat.blending = nextDark ? THREE.AdditiveBlending : THREE.NormalBlending
      pulseMat.needsUpdate = true
    },
    update(threeX, groundY, threeZ, visible, nowMs) {
      root.visible = visible
      if (!visible) return false
      root.position.set(threeX, groundY, threeZ)
      const elapsed = nowMs - pulseStartedAt
      if (elapsed >= 0 && elapsed < PULSE_DURATION_MS) {
        const t = elapsed / PULSE_DURATION_MS
        // Ease-out radial expansion so the sweep accelerates away from the LiDAR.
        pulseUniforms.uProgress.value = 1 - Math.pow(1 - t, 2)
        pulseMesh.visible = true
        return true
      }
      pulseMesh.visible = false
      return false
    },
    dispose() {
      shadowGeo.dispose()
      shadowTex?.dispose()
      shadowMat.dispose()
      pulseGeo.dispose()
      pulseMat.dispose()
    },
  }
}
