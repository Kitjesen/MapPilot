import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import type { SceneCoordinateFrame } from '../../../services/sceneAssets.ts'

export interface StructuralMeshLayer {
  root: THREE.Group
  url: string
  setVisible(visible: boolean): void
  dispose(scene: THREE.Scene): void
}

function disposeObjectTree(object: THREE.Object3D): void {
  object.traverse(node => {
    const mesh = node as THREE.Mesh
    if (mesh.geometry) mesh.geometry.dispose()
    if (!mesh.material) return
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
    for (const mat of materials) {
      const std = mat as THREE.MeshStandardMaterial
      std.map?.dispose()
      std.normalMap?.dispose()
      std.roughnessMap?.dispose()
      std.metalnessMap?.dispose()
      std.emissiveMap?.dispose()
      mat.dispose()
    }
  })
}

export async function loadStructuralMeshLayer(
  url: string,
  coordinateFrame: SceneCoordinateFrame = 'gltf_yup',
  signal?: AbortSignal,
): Promise<StructuralMeshLayer> {
  const response = await fetch(url, { signal })
  if (!response.ok) throw new Error(`Mesh fetch failed (${response.status})`)
  const buffer = await response.arrayBuffer()
  if (signal?.aborted) throw new DOMException('Aborted', 'AbortError')

  const loader = new GLTFLoader()
  const gltf = await loader.parseAsync(buffer, '')
  if (signal?.aborted) {
    disposeObjectTree(gltf.scene)
    throw new DOMException('Aborted', 'AbortError')
  }

  const root = new THREE.Group()
  root.name = 'structural-scene-mesh'
  if (coordinateFrame === 'lingtu_zup') {
    // Rotate LingTu Z-up into Three.js Y-up: (x, y, z) -> (x, z, -y).
    root.rotation.x = -Math.PI / 2
  }

  gltf.scene.traverse(node => {
    if (!(node instanceof THREE.Mesh)) return
    node.renderOrder = 2
    node.receiveShadow = false
    node.castShadow = false
  })
  root.add(gltf.scene)

  return {
    root,
    url,
    setVisible(visible: boolean) {
      root.visible = visible
    },
    dispose(scene: THREE.Scene) {
      scene.remove(root)
      disposeObjectTree(root)
    },
  }
}
