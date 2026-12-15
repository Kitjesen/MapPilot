import * as THREE from 'three'

export interface InfiniteGridLayer {
  mesh: THREE.Mesh
  setTheme: (darkTheme: boolean) => void
  setFadeCenter: (x: number, z: number) => void
  dispose: () => void
}

const GRID_VERTEX_SHADER = /* glsl */ `
varying vec3 vWorldPos;
void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorldPos = wp.xyz;
  gl_Position = projectionMatrix * viewMatrix * wp;
}
`

// Screen-space derivative (fwidth) anti-aliased infinite ground grid: 1 m minor, 5 m major, zero moiré.
const GRID_FRAGMENT_SHADER = /* glsl */ `
precision highp float;

uniform vec3 uMinorColor;
uniform vec3 uMajorColor;
uniform vec3 uAxisXColor;
uniform vec3 uAxisYColor;
uniform float uMinorOpacity;
uniform float uMajorOpacity;
uniform float uFadeRadius;
uniform vec2 uCenterXZ;

varying vec3 vWorldPos;

float gridLine(vec2 coord, float scale, float lineWidth) {
  vec2 p = coord / scale;
  vec2 deriv = max(fwidth(p), vec2(1e-4));
  vec2 grid = abs(fract(p - 0.5) - 0.5) / deriv;
  float line = min(grid.x, grid.y);
  return 1.0 - min(line / lineWidth, 1.0);
}

void main() {
  vec2 xz = vWorldPos.xz;
  float dist = length(xz - uCenterXZ);
  float radialFade = 1.0 - smoothstep(uFadeRadius * 0.28, uFadeRadius, dist);
  if (radialFade <= 0.002) discard;

  float minor = gridLine(xz, 1.0, 1.05);
  float major = gridLine(xz, 5.0, 1.35);

  // Subtle architectural origin axes near (0, 0).
  float originFade = 1.0 - smoothstep(4.0, 18.0, length(xz));
  vec2 fw = max(fwidth(xz), vec2(1e-4));
  float axisX = (1.0 - min(abs(xz.y) / (fw.y * 1.6), 1.0)) * originFade;
  float axisY = (1.0 - min(abs(xz.x) / (fw.x * 1.6), 1.0)) * originFade;

  float minorAlpha = minor * uMinorOpacity;
  float majorAlpha = major * uMajorOpacity;
  float baseAlpha = max(minorAlpha, majorAlpha);
  vec3 color = mix(uMinorColor, uMajorColor, clamp(majorAlpha / max(baseAlpha, 1e-4), 0.0, 1.0));

  float axisAlpha = max(axisX, axisY) * 0.42;
  if (axisX > axisY && axisX > 0.01) {
    color = mix(color, uAxisXColor, axisX * 0.65);
  } else if (axisY > 0.01) {
    color = mix(color, uAxisYColor, axisY * 0.65);
  }

  float finalAlpha = max(baseAlpha, axisAlpha) * radialFade;
  if (finalAlpha < 0.004) discard;
  gl_FragColor = vec4(color, finalAlpha);
}
`

/**
 * Create a single-quad anti-aliased procedural ground grid (1 m / 5 m) replacing jagged GridHelper lines.
 */
export function createInfiniteGridLayer(darkTheme = true): InfiniteGridLayer {
  const geometry = new THREE.PlaneGeometry(420, 420)
  geometry.rotateX(-Math.PI / 2)

  const uniforms = {
    uMinorColor: { value: new THREE.Color(darkTheme ? 0x334155 : 0xcbd5e1) },
    uMajorColor: { value: new THREE.Color(darkTheme ? 0x475569 : 0x94a3b8) },
    uAxisXColor: { value: new THREE.Color(darkTheme ? 0x38bdf8 : 0x0284c7) },
    uAxisYColor: { value: new THREE.Color(darkTheme ? 0x34d399 : 0x059669) },
    uMinorOpacity: { value: darkTheme ? 0.13 : 0.44 },
    uMajorOpacity: { value: darkTheme ? 0.25 : 0.68 },
    uFadeRadius: { value: 68.0 },
    uCenterXZ: { value: new THREE.Vector2(0, 0) },
  }

  const material = new THREE.ShaderMaterial({
    vertexShader: GRID_VERTEX_SHADER,
    fragmentShader: GRID_FRAGMENT_SHADER,
    uniforms,
    transparent: true,
    depthWrite: false,
    side: THREE.DoubleSide,
  })

  const mesh = new THREE.Mesh(geometry, material)
  mesh.name = 'infinite-shader-grid'
  mesh.position.y = -0.02
  mesh.renderOrder = 1
  mesh.frustumCulled = false

  return {
    mesh,
    setTheme(nextDark) {
      uniforms.uMinorColor.value.setHex(nextDark ? 0x334155 : 0xcbd5e1)
      uniforms.uMajorColor.value.setHex(nextDark ? 0x475569 : 0x94a3b8)
      uniforms.uAxisXColor.value.setHex(nextDark ? 0x38bdf8 : 0x0284c7)
      uniforms.uAxisYColor.value.setHex(nextDark ? 0x34d399 : 0x059669)
      uniforms.uMinorOpacity.value = nextDark ? 0.13 : 0.44
      uniforms.uMajorOpacity.value = nextDark ? 0.25 : 0.68
    },
    setFadeCenter(x, z) {
      uniforms.uCenterXZ.value.set(x, z)
    },
    dispose() {
      geometry.dispose()
      material.dispose()
    },
  }
}
