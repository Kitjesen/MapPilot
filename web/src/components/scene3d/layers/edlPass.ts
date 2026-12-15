import * as THREE from 'three'

export interface EdlPostPass {
  render: (renderer: THREE.WebGLRenderer, scene: THREE.Scene, camera: THREE.PerspectiveCamera) => void
  setSize: (width: number, height: number, pixelRatio: number) => void
  setOptions: (options: { enabled?: boolean; strength?: number; radius?: number; darkTheme?: boolean }) => void
  isSupported: () => boolean
  dispose: () => void
}

const EDL_VERTEX_SHADER = /* glsl */ `
varying vec2 vUv;
void main() {
  vUv = uv;
  gl_Position = vec4(position.xy, 0.0, 1.0);
}
`

// Single-pass Potree-style Eye-Dome Lighting + lightweight luma FXAA on WebGL2 DepthTexture.
const EDL_FRAGMENT_SHADER = /* glsl */ `
precision highp float;

uniform sampler2D tColor;
uniform sampler2D tDepth;
uniform vec2 uTexelSize;
uniform float uCameraNear;
uniform float uCameraFar;
uniform float uStrength;
uniform float uRadius;
uniform float uDarkTheme;

varying vec2 vUv;

float linearizeDepth(float depthSample) {
  float zNdc = depthSample * 2.0 - 1.0;
  return (2.0 * uCameraNear * uCameraFar) / max(1e-5, uCameraFar + uCameraNear - zNdc * (uCameraFar - uCameraNear));
}

float luma(vec3 c) {
  return dot(c, vec3(0.299, 0.587, 0.114));
}

void main() {
  vec4 centerSample = texture2D(tColor, vUv);
  float depth = texture2D(tDepth, vUv).r;

  // Background pixels (no opaque depth written): pass through with output colorspace encoding.
  if (depth >= 0.9999) {
    gl_FragColor = centerSample;
    #include <colorspace_fragment>
    return;
  }

  // Lightweight FXAA-lite edge smoothing across immediate 4-connected neighbors.
  vec3 cN = texture2D(tColor, vUv + vec2(0.0, uTexelSize.y)).rgb;
  vec3 cS = texture2D(tColor, vUv - vec2(0.0, uTexelSize.y)).rgb;
  vec3 cE = texture2D(tColor, vUv + vec2(uTexelSize.x, 0.0)).rgb;
  vec3 cW = texture2D(tColor, vUv - vec2(uTexelSize.x, 0.0)).rgb;
  float lM = luma(centerSample.rgb);
  float lMin = min(lM, min(min(luma(cN), luma(cS)), min(luma(cE), luma(cW))));
  float lMax = max(lM, max(max(luma(cN), luma(cS)), max(luma(cE), luma(cW))));
  float contrast = lMax - lMin;
  vec3 color = centerSample.rgb;
  if (contrast > max(0.055, lMax * 0.14)) {
    vec3 avg = 0.25 * (cN + cS + cE + cW);
    color = mix(color, avg, 0.28);
  }

  // 8-tap Eye-Dome Lighting in log-depth space: reveals wall corners, columns, and stair edges.
  float centerLog = log2(max(1e-4, linearizeDepth(depth)));
  vec2 stepPx = uTexelSize * uRadius;
  float response = 0.0;
  float rimLift = 0.0;
  float neighborCount = 0.0;

  vec2 offsets[8];
  offsets[0] = vec2( 1.0,  0.0);
  offsets[1] = vec2(-1.0,  0.0);
  offsets[2] = vec2( 0.0,  1.0);
  offsets[3] = vec2( 0.0, -1.0);
  offsets[4] = vec2( 0.707,  0.707);
  offsets[5] = vec2(-0.707,  0.707);
  offsets[6] = vec2( 0.707, -0.707);
  offsets[7] = vec2(-0.707, -0.707);

  for (int i = 0; i < 8; i++) {
    float nd = texture2D(tDepth, vUv + offsets[i] * stepPx).r;
    if (nd < 0.9999) {
      float nLog = log2(max(1e-4, linearizeDepth(nd)));
      float delta = centerLog - nLog;
      response += max(0.0, delta);
      rimLift += max(0.0, -delta);
      neighborCount += 1.0;
    } else {
      // Silhouette against background receives subtle foreground crispness.
      rimLift += 0.04;
    }
  }

  float normResp = neighborCount > 0.0 ? response / neighborCount : 0.0;
  float shade = exp(-normResp * 14.0 * uStrength);
  shade = clamp(shade, uDarkTheme > 0.5 ? 0.46 : 0.58, 1.0);

  // Pure depth-crevice AO without additive white rim washout keeps architectural colors saturated and legible.
  color = color * shade;
  gl_FragColor = vec4(color, centerSample.a);
  #include <colorspace_fragment>
}
`

/**
 * Create a lightweight WebGL2 Eye-Dome Lighting + FXAA-lite post-processing pass.
 * Automatically falls back to direct rendering if WebGL2 or DepthTexture is unavailable.
 */
export function createEdlPostPass(
  renderer: THREE.WebGLRenderer,
  width: number,
  height: number,
  pixelRatio: number,
): EdlPostPass {
  const supported = Boolean(renderer.capabilities?.isWebGL2)
  let enabled = supported
  let strength = 1.0
  let radius = 1.35
  let darkTheme = true

  if (!supported) {
    return {
      render(r, scene, camera) { r.render(scene, camera) },
      setSize() { },
      setOptions(opts) {
        if (typeof opts.enabled === 'boolean') enabled = false
        if (typeof opts.strength === 'number') strength = opts.strength
        if (typeof opts.radius === 'number') radius = opts.radius
        if (typeof opts.darkTheme === 'boolean') darkTheme = opts.darkTheme
      },
      isSupported: () => false,
      dispose() { },
    }
  }

  const rtW = Math.max(1, Math.floor(width * pixelRatio))
  const rtH = Math.max(1, Math.floor(height * pixelRatio))

  const depthTexture = new THREE.DepthTexture(rtW, rtH)
  depthTexture.format = THREE.DepthFormat
  depthTexture.type = THREE.UnsignedIntType
  depthTexture.minFilter = THREE.NearestFilter
  depthTexture.magFilter = THREE.NearestFilter

  const renderTarget = new THREE.WebGLRenderTarget(rtW, rtH, {
    minFilter: THREE.LinearFilter,
    magFilter: THREE.LinearFilter,
    format: THREE.RGBAFormat,
    depthBuffer: true,
    depthTexture,
  })

  // Single full-screen triangle avoids diagonal seam and cuts vertex work in half.
  const quadGeo = new THREE.BufferGeometry()
  quadGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array([
    -1, -1, 0,
     3, -1, 0,
    -1,  3, 0,
  ]), 3))
  quadGeo.setAttribute('uv', new THREE.BufferAttribute(new Float32Array([
    0, 0,
    2, 0,
    0, 2,
  ]), 2))

  const uniforms = {
    tColor: { value: renderTarget.texture },
    tDepth: { value: depthTexture },
    uTexelSize: { value: new THREE.Vector2(1 / rtW, 1 / rtH) },
    uCameraNear: { value: 0.02 },
    uCameraFar: { value: 500 },
    uStrength: { value: strength },
    uRadius: { value: radius },
    uDarkTheme: { value: darkTheme ? 1 : 0 },
  }

  const quadMat = new THREE.ShaderMaterial({
    vertexShader: EDL_VERTEX_SHADER,
    fragmentShader: EDL_FRAGMENT_SHADER,
    uniforms,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
  })

  const postScene = new THREE.Scene()
  const postCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1)
  const quadMesh = new THREE.Mesh(quadGeo, quadMat)
  quadMesh.frustumCulled = false
  postScene.add(quadMesh)

  return {
    render(r, scene, camera) {
      if (!enabled || strength <= 0.01) {
        r.render(scene, camera)
        return
      }
      uniforms.uCameraNear.value = camera.near
      uniforms.uCameraFar.value = camera.far
      r.setRenderTarget(renderTarget)
      r.render(scene, camera)
      r.setRenderTarget(null)
      r.render(postScene, postCamera)
    },
    setSize(nextW, nextH, nextDpr) {
      const targetW = Math.max(1, Math.floor(nextW * nextDpr))
      const targetH = Math.max(1, Math.floor(nextH * nextDpr))
      renderTarget.setSize(targetW, targetH)
      uniforms.uTexelSize.value.set(1 / targetW, 1 / targetH)
    },
    setOptions(opts) {
      if (typeof opts.enabled === 'boolean') enabled = supported && opts.enabled
      if (typeof opts.strength === 'number' && Number.isFinite(opts.strength)) {
        strength = Math.max(0, Math.min(2.5, opts.strength))
        uniforms.uStrength.value = strength
      }
      if (typeof opts.radius === 'number' && Number.isFinite(opts.radius)) {
        radius = Math.max(0.5, Math.min(3.0, opts.radius))
        uniforms.uRadius.value = radius
      }
      if (typeof opts.darkTheme === 'boolean') {
        darkTheme = opts.darkTheme
        uniforms.uDarkTheme.value = darkTheme ? 1 : 0
      }
    },
    isSupported: () => supported,
    dispose() {
      quadGeo.dispose()
      quadMat.dispose()
      depthTexture.dispose()
      renderTarget.dispose()
    },
  }
}
