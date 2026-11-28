import * as THREE from 'three'
import type { SceneCoordinateFrame } from '../../../services/sceneAssets.ts'

export const SPLAT_RECORD_BYTES = 32
const SPLAT_TEX_WIDTH = 2048
const SORT_BUCKETS = 16384
const SORT_ANGLE_COS_THRESHOLD = 0.9996 // Re-sort when camera direction rotates > ~1.6 deg.

export interface ParsedSplatData {
  count: number
  positions: Float32Array
  covA: Float32Array // (c00, c01, c02, c11) per splat
  covB: Float32Array // (c12, c22, 0, 0) per splat
  rgba: Uint8Array
}

/**
 * Parse a standard 32-byte antimatter15 `.splat` binary buffer into
 * positions, precomputed 3D symmetric covariance components, and RGBA bytes.
 */
export function parseSplatBuffer(buffer: ArrayBuffer): ParsedSplatData {
  if (buffer.byteLength < SPLAT_RECORD_BYTES || buffer.byteLength % SPLAT_RECORD_BYTES !== 0) {
    throw new Error(`Invalid splat byte length: ${buffer.byteLength}`)
  }
  const count = Math.floor(buffer.byteLength / SPLAT_RECORD_BYTES)
  const f32 = new Float32Array(buffer)
  const u8 = new Uint8Array(buffer)

  const positions = new Float32Array(count * 3)
  const covA = new Float32Array(count * 4)
  const covB = new Float32Array(count * 4)
  const rgba = new Uint8Array(count * 4)

  for (let i = 0; i < count; i++) {
    const fBase = i * 8
    const bBase = i * 32

    positions[i * 3] = f32[fBase]
    positions[i * 3 + 1] = f32[fBase + 1]
    positions[i * 3 + 2] = f32[fBase + 2]

    const sx = f32[fBase + 3]
    const sy = f32[fBase + 4]
    const sz = f32[fBase + 5]

    rgba[i * 4] = u8[bBase + 24]
    rgba[i * 4 + 1] = u8[bBase + 25]
    rgba[i * 4 + 2] = u8[bBase + 26]
    rgba[i * 4 + 3] = u8[bBase + 27]

    let qw = (u8[bBase + 28] - 128) / 128
    let qx = (u8[bBase + 29] - 128) / 128
    let qy = (u8[bBase + 30] - 128) / 128
    let qz = (u8[bBase + 31] - 128) / 128
    const qNorm = Math.hypot(qw, qx, qy, qz)
    if (qNorm > 1e-6) {
      qw /= qNorm
      qx /= qNorm
      qy /= qNorm
      qz /= qNorm
    } else {
      qw = 1
      qx = 0
      qy = 0
      qz = 0
    }

    // M = R(q) * diag(sx, sy, sz); Sigma = M * M^T.
    const r00 = (1 - 2 * (qy * qy + qz * qz)) * sx
    const r01 = 2 * (qx * qy - qw * qz) * sy
    const r02 = 2 * (qx * qz + qw * qy) * sz
    const r10 = 2 * (qx * qy + qw * qz) * sx
    const r11 = (1 - 2 * (qx * qx + qz * qz)) * sy
    const r12 = 2 * (qy * qz - qw * qx) * sz
    const r20 = 2 * (qx * qz - qw * qy) * sx
    const r21 = 2 * (qy * qz + qw * qx) * sy
    const r22 = (1 - 2 * (qx * qx + qy * qy)) * sz

    const c00 = r00 * r00 + r01 * r01 + r02 * r02
    const c01 = r00 * r10 + r01 * r11 + r02 * r12
    const c02 = r00 * r20 + r01 * r21 + r02 * r22
    const c11 = r10 * r10 + r11 * r11 + r12 * r12
    const c12 = r10 * r20 + r11 * r21 + r12 * r22
    const c22 = r20 * r20 + r21 * r21 + r22 * r22

    covA[i * 4] = c00
    covA[i * 4 + 1] = c01
    covA[i * 4 + 2] = c02
    covA[i * 4 + 3] = c11

    covB[i * 4] = c12
    covB[i * 4 + 1] = c22
  }

  return { count, positions, covA, covB, rgba }
}

/**
 * O(N) counting-bucket back-to-front depth sort along camera forward direction.
 * Farthest splats (largest dot product with forward vector) appear first in `outOrder`.
 */
export function sortSplatIndices(
  positions: Float32Array,
  count: number,
  forwardX: number,
  forwardY: number,
  forwardZ: number,
  outOrder: Float32Array,
  countsScratch?: Uint32Array,
  depthsScratch?: Float32Array,
): void {
  if (count <= 0) return
  const counts = countsScratch ?? new Uint32Array(SORT_BUCKETS)
  const depths = depthsScratch ?? new Float32Array(count)
  counts.fill(0)

  let minD = Infinity
  let maxD = -Infinity
  for (let i = 0; i < count; i++) {
    const d = positions[i * 3] * forwardX + positions[i * 3 + 1] * forwardY + positions[i * 3 + 2] * forwardZ
    depths[i] = d
    if (d < minD) minD = d
    if (d > maxD) maxD = d
  }

  const span = maxD - minD
  if (span <= 1e-6) {
    for (let i = 0; i < count; i++) outOrder[i] = i
    return
  }

  const scale = (SORT_BUCKETS - 1) / span
  for (let i = 0; i < count; i++) {
    // Invert bucket so farthest (maxD) goes to bucket 0 (drawn first).
    const bucket = Math.min(SORT_BUCKETS - 1, Math.max(0, Math.floor((maxD - depths[i]) * scale)))
    counts[bucket]++
  }

  let running = 0
  for (let b = 0; b < SORT_BUCKETS; b++) {
    const c = counts[b]
    counts[b] = running
    running += c
  }

  for (let i = 0; i < count; i++) {
    const bucket = Math.min(SORT_BUCKETS - 1, Math.max(0, Math.floor((maxD - depths[i]) * scale)))
    outOrder[counts[bucket]++] = i
  }
}

const SPLAT_VERTEX_SHADER = `
precision highp float;

attribute float aSplatIndex;

uniform sampler2D uCenterTex;
uniform sampler2D uCovATex;
uniform sampler2D uCovBTex;
uniform sampler2D uColorTex;
uniform vec2 uTexSize;
uniform vec2 uViewport;
uniform float uOpacityScale;

varying vec4 vColor;
varying vec2 vOffset;

vec2 indexToUv(float idx) {
  float row = floor(idx / uTexSize.x);
  float col = idx - row * uTexSize.x;
  return vec2((col + 0.5) / uTexSize.x, (row + 0.5) / uTexSize.y);
}

void main() {
  vec2 uv = indexToUv(aSplatIndex);
  vec4 center = texture2D(uCenterTex, uv);
  vec4 rgba = texture2D(uColorTex, uv);
  if (rgba.a < 0.01) {
    gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
    return;
  }

  vec4 cam = modelViewMatrix * vec4(center.xyz, 1.0);
  if (cam.z >= -0.05) {
    gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
    return;
  }

  vec4 clip = projectionMatrix * cam;
  if (abs(clip.x) > clip.w * 1.35 || abs(clip.y) > clip.w * 1.35) {
    gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
    return;
  }

  vec4 cA = texture2D(uCovATex, uv);
  vec4 cB = texture2D(uCovBTex, uv);
  mat3 Vrk = mat3(
    cA.x, cA.y, cA.z,
    cA.y, cA.w, cB.x,
    cA.z, cB.x, cB.y
  );

  float fx = projectionMatrix[0][0] * 0.5 * uViewport.x;
  float fy = projectionMatrix[1][1] * 0.5 * uViewport.y;
  float invZ = 1.0 / cam.z;
  float limX = 1.3 / max(0.05, projectionMatrix[0][0]);
  float limY = 1.3 / max(0.05, projectionMatrix[1][1]);
  float tx = clamp(cam.x * invZ, -limX, limX) * cam.z;
  float ty = clamp(cam.y * invZ, -limY, limY) * cam.z;

  mat3 J = mat3(
    fx * invZ, 0.0, 0.0,
    0.0, fy * invZ, 0.0,
    -fx * tx * invZ * invZ, -fy * ty * invZ * invZ, 0.0
  );
  mat3 T = J * mat3(modelViewMatrix);
  vec3 r0 = vec3(T[0][0], T[1][0], T[2][0]);
  vec3 r1 = vec3(T[0][1], T[1][1], T[2][1]);

  float a = dot(r0, Vrk * r0) + 0.3;
  float b = dot(r0, Vrk * r1);
  float c = dot(r1, Vrk * r1) + 0.3;

  float mid = 0.5 * (a + c);
  float disc = sqrt(max(0.01, mid * mid - (a * c - b * b)));
  float lambda1 = mid + disc;
  float lambda2 = max(0.1, mid - disc);

  vec2 diag = vec2(b, lambda1 - a);
  float diagLen = length(diag);
  vec2 eigVec = diagLen > 1e-6 ? (diag / diagLen) : vec2(1.0, 0.0);
  vec2 minorVec = vec2(-eigVec.y, eigVec.x);

  float rMaj = min(2.5 * sqrt(lambda1), 1024.0);
  float rMin = min(2.5 * sqrt(lambda2), 1024.0);
  vec2 pxOffset = position.x * rMaj * eigVec + position.y * rMin * minorVec;
  vec2 ndcOffset = pxOffset * (2.0 / uViewport);

  vOffset = position.xy * 2.5;
  vColor = vec4(rgba.rgb, rgba.a * uOpacityScale);
  gl_Position = vec4(clip.xy + ndcOffset * clip.w, clip.z, clip.w);
}
`

const SPLAT_FRAGMENT_SHADER = `
precision highp float;

varying vec4 vColor;
varying vec2 vOffset;

void main() {
  float r2 = dot(vOffset, vOffset);
  if (r2 > 6.25) discard;
  float weight = exp(-0.5 * r2);
  float alpha = min(0.99, vColor.a * weight);
  if (alpha < 0.008) discard;
  gl_FragColor = vec4(vColor.rgb * alpha, alpha);
}
`

export interface GaussianSplatLayer {
  mesh: THREE.Mesh
  url: string
  splatCount: number
  setVisible(visible: boolean): void
  update(camera: THREE.Camera, viewportWidth: number, viewportHeight: number): void
  dispose(scene: THREE.Scene): void
}

function makeDataTexture(
  data: Float32Array | Uint8Array,
  width: number,
  height: number,
  type: THREE.TextureDataType,
): THREE.DataTexture {
  const tex = new THREE.DataTexture(data, width, height, THREE.RGBAFormat, type)
  tex.minFilter = THREE.NearestFilter
  tex.magFilter = THREE.NearestFilter
  tex.generateMipmaps = false
  tex.needsUpdate = true
  return tex
}

export async function loadGaussianSplatLayer(
  url: string,
  coordinateFrame: SceneCoordinateFrame = 'gltf_yup',
  signal?: AbortSignal,
): Promise<GaussianSplatLayer> {
  const response = await fetch(url, { signal })
  if (!response.ok) throw new Error(`Splat fetch failed (${response.status})`)
  const buffer = await response.arrayBuffer()
  if (signal?.aborted) throw new DOMException('Aborted', 'AbortError')

  const parsed = parseSplatBuffer(buffer)
  const count = parsed.count
  const texWidth = Math.min(SPLAT_TEX_WIDTH, Math.max(1, count))
  const texHeight = Math.max(1, Math.ceil(count / texWidth))
  const texPixels = texWidth * texHeight

  const centerTexData = new Float32Array(texPixels * 4)
  const covATexData = new Float32Array(texPixels * 4)
  const covBTexData = new Float32Array(texPixels * 4)
  const colorTexData = new Uint8Array(texPixels * 4)

  for (let i = 0; i < count; i++) {
    centerTexData[i * 4] = parsed.positions[i * 3]
    centerTexData[i * 4 + 1] = parsed.positions[i * 3 + 1]
    centerTexData[i * 4 + 2] = parsed.positions[i * 3 + 2]
    centerTexData[i * 4 + 3] = 1
  }
  covATexData.set(parsed.covA)
  covBTexData.set(parsed.covB)
  colorTexData.set(parsed.rgba)

  const centerTex = makeDataTexture(centerTexData, texWidth, texHeight, THREE.FloatType)
  const covATex = makeDataTexture(covATexData, texWidth, texHeight, THREE.FloatType)
  const covBTex = makeDataTexture(covBTexData, texWidth, texHeight, THREE.FloatType)
  const colorTex = makeDataTexture(colorTexData, texWidth, texHeight, THREE.UnsignedByteType)

  const geometry = new THREE.InstancedBufferGeometry()
  geometry.setAttribute(
    'position',
    new THREE.BufferAttribute(new Float32Array([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0]), 3),
  )
  geometry.setIndex([0, 1, 2, 0, 2, 3])

  const orderArray = new Float32Array(count)
  for (let i = 0; i < count; i++) orderArray[i] = i
  const indexAttr = new THREE.InstancedBufferAttribute(orderArray, 1)
  indexAttr.setUsage(THREE.DynamicDrawUsage)
  geometry.setAttribute('aSplatIndex', indexAttr)
  geometry.instanceCount = count

  const viewportUniform = new THREE.Vector2(1280, 720)
  const material = new THREE.ShaderMaterial({
    vertexShader: SPLAT_VERTEX_SHADER,
    fragmentShader: SPLAT_FRAGMENT_SHADER,
    uniforms: {
      uCenterTex: { value: centerTex },
      uCovATex: { value: covATex },
      uCovBTex: { value: covBTex },
      uColorTex: { value: colorTex },
      uTexSize: { value: new THREE.Vector2(texWidth, texHeight) },
      uViewport: { value: viewportUniform },
      uOpacityScale: { value: 1.0 },
    },
    transparent: true,
    depthTest: true,
    depthWrite: false,
    blending: THREE.CustomBlending,
    blendEquation: THREE.AddEquation,
    blendSrc: THREE.OneFactor,
    blendDst: THREE.OneMinusSrcAlphaFactor,
    blendSrcAlpha: THREE.OneFactor,
    blendDstAlpha: THREE.OneMinusSrcAlphaFactor,
    side: THREE.DoubleSide,
  })

  const mesh = new THREE.Mesh(geometry, material)
  mesh.name = 'gaussian-splat-scene'
  mesh.frustumCulled = false
  mesh.renderOrder = 3
  if (coordinateFrame === 'lingtu_zup') {
    mesh.rotation.x = -Math.PI / 2
  }

  const countsScratch = new Uint32Array(SORT_BUCKETS)
  const depthsScratch = new Float32Array(count)
  const lastForward = new THREE.Vector3(0, 0, 0)
  const curForward = new THREE.Vector3()
  const invQuat = new THREE.Quaternion()
  let hasSorted = false

  return {
    mesh,
    url,
    splatCount: count,
    setVisible(visible: boolean) {
      mesh.visible = visible
    },
    update(camera: THREE.Camera, viewportWidth: number, viewportHeight: number) {
      viewportUniform.set(Math.max(1, viewportWidth), Math.max(1, viewportHeight))
      if (!mesh.visible || count <= 1) return
      camera.getWorldDirection(curForward)
      if (coordinateFrame === 'lingtu_zup') {
        invQuat.copy(mesh.quaternion).invert()
        curForward.applyQuaternion(invQuat)
      }
      curForward.normalize()
      if (hasSorted && lastForward.dot(curForward) >= SORT_ANGLE_COS_THRESHOLD) return
      lastForward.copy(curForward)
      hasSorted = true
      sortSplatIndices(
        parsed.positions,
        count,
        curForward.x,
        curForward.y,
        curForward.z,
        orderArray,
        countsScratch,
        depthsScratch,
      )
      indexAttr.needsUpdate = true
    },
    dispose(scene: THREE.Scene) {
      scene.remove(mesh)
      geometry.dispose()
      material.dispose()
      centerTex.dispose()
      covATex.dispose()
      covBTex.dispose()
      colorTex.dispose()
    },
  }
}
