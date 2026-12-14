import * as THREE from 'three'
import { CLOUD_HEIGHT_GLSL, CLOUD_STRUCTURE_GLSL, CLOUD_STRUCTURE_LIGHT_GLSL } from '../../../services/cloudHeightColor.ts'
import type { MapFloorLevel } from '../goalPicking.ts'
import { FLOOR_EXPLODE_GLSL, MAX_EXPLODE_FLOORS, packFloorElevations } from './floorExplode.ts'

export type CloudHeightPalette = 'height' | 'structure'

interface HeightShaderState {
  range: THREE.Vector3
  // x: explodeGapM, y: floorCount, z: lodStride (1 = full), w: reserved
  explode: THREE.Vector4
  floorZs: Float32Array
}

const states = new WeakMap<THREE.Material, HeightShaderState>()

function ensureHeightShaderState(material: THREE.Material): HeightShaderState {
  let state = states.get(material)
  if (state) return state

  state = {
    range: new THREE.Vector3(0, 2.5, 0),
    explode: new THREE.Vector4(0, 0, 1, 0),
    floorZs: new Float32Array(MAX_EXPLODE_FLOORS).fill(1e6),
  }
  states.set(material, state)

  const uniformRange = state.range
  const uniformExplode = state.explode
  const uniformFloorZs = state.floorZs
  const compile = material.onBeforeCompile
  const programKey = material.customProgramCacheKey()

  material.onBeforeCompile = (shader, renderer) => {
    compile.call(material, shader, renderer)
    shader.uniforms.heightColorRange = { value: uniformRange }
    shader.uniforms.uFloorExplode = { value: uniformExplode }
    shader.uniforms.uFloorZs = { value: uniformFloorZs }

    shader.vertexShader = `varying float colorWorldHeight;
varying float vFloorIndex;
varying float vFloorRelHeight;
uniform vec4 uFloorExplode;
uniform float uFloorZs[${MAX_EXPLODE_FLOORS}];
${FLOOR_EXPLODE_GLSL}
${shader.vertexShader}`
      .replace(
        '#include <begin_vertex>',
        `#include <begin_vertex>
vec4 colorPosition = vec4(transformed, 1.0);
#ifdef USE_INSTANCING
colorPosition = instanceMatrix * colorPosition;
#endif
colorWorldHeight = (modelMatrix * colorPosition).y;
int explodeFloorCount = int(uFloorExplode.y + 0.5);
float floorIdx = 0.0;
float floorBaseZ = uFloorZs[0];
for (int fi = 1; fi < ${MAX_EXPLODE_FLOORS}; fi++) {
  if (fi >= explodeFloorCount) break;
  if (colorWorldHeight >= uFloorZs[fi] - 0.35) {
    floorIdx = float(fi);
    floorBaseZ = uFloorZs[fi];
  }
}
vFloorIndex = floorIdx;
vFloorRelHeight = explodeFloorCount >= 2 ? clamp((colorWorldHeight - floorBaseZ) / 2.35, 0.0, 1.0) : 0.5;
float explodeShift = computeFloorExplodeOffset(colorWorldHeight, uFloorZs, explodeFloorCount, uFloorExplode.x);
transformed.y += explodeShift;`,
      )
      .replace(
        '#include <project_vertex>',
        `#include <project_vertex>
#if __VERSION__ >= 300
if (uFloorExplode.z > 1.5 && mod(float(gl_VertexID), uFloorExplode.z) >= 1.0) {
  gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
  gl_PointSize = 0.0;
  return;
}
#endif`,
      )
      .replace(
        '#include <logdepthbuf_vertex>',
        `gl_PointSize = clamp(gl_PointSize, 2.0, 7.5);
#include <logdepthbuf_vertex>`,
      )

    shader.fragmentShader = `varying float colorWorldHeight;
varying float vFloorIndex;
varying float vFloorRelHeight;
uniform vec3 heightColorRange;
uniform vec4 uFloorExplode;
${CLOUD_HEIGHT_GLSL}
${CLOUD_STRUCTURE_GLSL}
${CLOUD_STRUCTURE_LIGHT_GLSL}
${shader.fragmentShader}`.replace(
      '#include <color_fragment>',
      `#include <color_fragment>
vec2 surfelUv = gl_PointCoord * 2.0 - 1.0;
float surfelR2 = dot(surfelUv, surfelUv);
if (surfelR2 > 1.0) discard;
float surfelDome = sqrt(max(0.0, 1.0 - surfelR2));
vec3 surfelNormal = vec3(surfelUv.x, -surfelUv.y, surfelDome);
float surfelLit = 0.66 + 0.34 * max(0.0, dot(surfelNormal, vec3(0.30, 0.58, 0.76)));
if (heightColorRange.z > 0.5) {
  int fCount = int(uFloorExplode.y + 0.5);
  float t = (heightColorRange.z > 1.5 && fCount >= 2)
    ? vFloorRelHeight
    : (heightColorRange.y > heightColorRange.x
      ? clamp((colorWorldHeight - heightColorRange.x) / (heightColorRange.y - heightColorRange.x), 0.0, 1.0) : 0.5);
  if (heightColorRange.z > 2.5) {
    // Light theme: crisp blueprint stratification (quiet mist floor -> story-tinted mid-walls -> muted slate top).
    vec3 baseC = cloudStructureLightColor(t);
    if (fCount >= 2) {
      vec3 storyMid = vFloorIndex < 0.5 ? vec3(0.16, 0.38, 0.66)
        : vFloorIndex < 1.5 ? vec3(0.08, 0.48, 0.46)
        : vFloorIndex < 2.5 ? vec3(0.68, 0.42, 0.14)
        : vec3(0.38, 0.30, 0.62);
      float midBand = smoothstep(0.06, 0.22, t) * (1.0 - smoothstep(0.62, 0.92, t));
      baseC = mix(baseC, storyMid, midBand * 0.65);
    }
    diffuseColor.rgb = baseC * (0.86 + 0.14 * surfelLit);
  } else if (heightColorRange.z > 1.5) {
    // Dark theme: deep quiet floor -> high-contrast story-coded obstacles/stairs -> recessed charcoal upper walls (no white washout).
    vec3 archRef = cloudStructureColor(clamp(t * 0.65, 0.0, 1.0));
    vec3 floorDark = vec3(0.12, 0.16, 0.23);
    vec3 upperRecede = vec3(0.26, 0.31, 0.39);
    vec3 storyAccent = fCount < 2 ? vec3(0.24, 0.56, 0.78)
      : vFloorIndex < 0.5 ? vec3(0.26, 0.54, 0.86)
      : vFloorIndex < 1.5 ? vec3(0.13, 0.68, 0.61)
      : vFloorIndex < 2.5 ? vec3(0.84, 0.56, 0.26)
      : vec3(0.56, 0.48, 0.84);
    float wallRise = smoothstep(0.05, 0.22, t);
    float ceilingFade = smoothstep(0.58, 0.92, t);
    vec3 c = mix(floorDark, mix(archRef, storyAccent, 0.78), wallRise);
    c = mix(c, upperRecede, ceilingFade * 0.72);
    diffuseColor.rgb = c * surfelLit;
  } else {
    diffuseColor.rgb = cloudHeightColor(t) * (0.78 + 0.22 * surfelLit);
  }
} else {
  diffuseColor.rgb *= (0.76 + 0.24 * surfelLit);
}`,
    )
  }
  material.customProgramCacheKey = () => `${programKey}:height-color-surfel-v3`
  material.needsUpdate = true
  return state
}

/** Change the color scale and depth-shaded surfel disc through uniforms without rebuilding buffers. */
export function setHeightColorRange(
  material: THREE.Material,
  min: number,
  max: number,
  enabled: boolean,
  palette: CloudHeightPalette = 'height',
  darkTheme = true,
): void {
  const state = ensureHeightShaderState(material)
  const modeCode = !enabled ? 0 : palette === 'structure' ? (darkTheme ? 2 : 3) : 1
  state.range.set(min, max, modeCode)
}

/** Update GPU floor-explode offset and dynamic frame-time LOD stride without touching vertex buffers. */
export function setCloudFloorExplode(
  material: THREE.Material,
  floors: readonly MapFloorLevel[] | undefined,
  explodeGap: number,
  lodStride = 1,
): void {
  const state = ensureHeightShaderState(material)
  const count = packFloorElevations(floors, state.floorZs)
  state.explode.set(
    count >= 2 && Number.isFinite(explodeGap) && explodeGap > 0 ? explodeGap : 0,
    count,
    Math.max(1, Math.round(lodStride)),
    0,
  )
}
