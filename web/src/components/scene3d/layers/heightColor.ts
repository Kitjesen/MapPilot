import * as THREE from 'three'
import { CLOUD_HEIGHT_GLSL, CLOUD_STRUCTURE_GLSL, CLOUD_STRUCTURE_LIGHT_GLSL } from '../../../services/cloudHeightColor.ts'

export type CloudHeightPalette = 'height' | 'structure'

const ranges = new WeakMap<THREE.Material, THREE.Vector3>()

/** Change the color scale and depth-shaded surfel disc through uniforms without rebuilding buffers. */
export function setHeightColorRange(
  material: THREE.Material,
  min: number,
  max: number,
  enabled: boolean,
  palette: CloudHeightPalette = 'height',
  darkTheme = true,
): void {
  let range = ranges.get(material)
  if (!range) {
    range = new THREE.Vector3()
    ranges.set(material, range)
    const uniform = range
    const compile = material.onBeforeCompile
    const programKey = material.customProgramCacheKey()
    material.onBeforeCompile = (shader, renderer) => {
      compile.call(material, shader, renderer)
      shader.uniforms.heightColorRange = { value: uniform }
      shader.vertexShader = `varying float colorWorldHeight;\n${shader.vertexShader}`.replace(
        '#include <project_vertex>',
        `#include <project_vertex>
vec4 colorPosition = vec4(transformed, 1.0);
#ifdef USE_INSTANCING
colorPosition = instanceMatrix * colorPosition;
#endif
colorWorldHeight = (modelMatrix * colorPosition).y;`,
      )
      shader.fragmentShader = `varying float colorWorldHeight;\nuniform vec3 heightColorRange;\n${CLOUD_HEIGHT_GLSL}\n${CLOUD_STRUCTURE_GLSL}\n${CLOUD_STRUCTURE_LIGHT_GLSL}\n${shader.fragmentShader}`.replace(
        '#include <color_fragment>',
        `#include <color_fragment>
vec2 surfelUv = gl_PointCoord * 2.0 - 1.0;
float surfelR2 = dot(surfelUv, surfelUv);
if (surfelR2 > 1.0) discard;
float surfelDome = sqrt(max(0.0, 1.0 - surfelR2));
if (heightColorRange.z > 0.5) {
  float t = heightColorRange.y > heightColorRange.x
    ? (colorWorldHeight - heightColorRange.x) / (heightColorRange.y - heightColorRange.x) : 0.5;
  if (heightColorRange.z > 2.5) {
    diffuseColor.rgb = cloudStructureLightColor(t) * (0.86 + 0.14 * surfelDome);
  } else if (heightColorRange.z > 1.5) {
    diffuseColor.rgb = cloudStructureColor(t) * (0.68 + 0.32 * surfelDome);
  } else {
    diffuseColor.rgb = cloudHeightColor(t) * (0.80 + 0.20 * surfelDome);
  }
} else {
  diffuseColor.rgb *= (0.78 + 0.22 * surfelDome);
}`,
      )
    }
    material.customProgramCacheKey = () => `${programKey}:height-color-surfel-v2`
    material.needsUpdate = true
  }
  const modeCode = !enabled ? 0 : palette === 'structure' ? (darkTheme ? 2 : 3) : 1
  range.set(min, max, modeCode)
}
