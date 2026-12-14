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
float surfelLit = 0.64 + 0.36 * max(0.0, dot(surfelNormal, vec3(0.30, 0.58, 0.76)));
if (heightColorRange.z > 0.5) {
  int fCount = int(uFloorExplode.y + 0.5);
  float t = (heightColorRange.z > 1.5 && fCount >= 2)
    ? vFloorRelHeight
    : (heightColorRange.y > heightColorRange.x
      ? (colorWorldHeight - heightColorRange.x) / (heightColorRange.y - heightColorRange.x) : 0.5);
  if (heightColorRange.z > 2.5) {
    vec3 c = cloudStructureLightColor(t);
    if (fCount >= 2) {
      vec3 tint = vFloorIndex < 0.5 ? vec3(0.86, 0.91, 0.96)
        : vFloorIndex < 1.5 ? vec3(0.84, 0.94, 0.95)
        : vec3(0.95, 0.91, 0.85);
      c = mix(c, c * tint * 1.08, 0.25);
    }
    diffuseColor.rgb = c * (0.86 + 0.14 * surfelLit);
  } else if (heightColorRange.z > 1.5) {
    vec3 c = cloudStructureColor(t);
    if (fCount >= 2) {
      vec3 tint = vFloorIndex < 0.5 ? vec3(0.76, 0.87, 0.98)
        : vFloorIndex < 1.5 ? vec3(0.70, 0.95, 0.94)
        : vec3(0.96, 0.88, 0.78);
      c = mix(c, tint * (0.42 + 0.58 * t), 0.18);
    }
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
