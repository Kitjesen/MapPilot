import * as THREE from 'three'

import {
  rosPoseToThree,
  type KeyframeChunkFrame,
  type Pose7,
  type PoseGraphTableFrame,
} from '../../../workers/keyframeMapCodec.ts'
import { DEFAULT_POINT_SIZE, pointSizeToWorld } from './liveCloudLayer.ts'

/**
 * Zero-VBO-reupload Three.js keyframe chunk layer.
 * Each keyframe's quantized body-frame geometry is uploaded to the GPU once;
 * loop-closure / GNSS PGO pose-graph updates deform the whole map in < 1 ms by
 * updating each child `THREE.Points` transform matrix only.
 */
export class KeyframeMapLayer {
  readonly group: THREE.Group
  readonly material: THREE.PointsMaterial
  private sessionEpoch: number | null = null
  private readonly chunks = new Map<number, THREE.Points>()
  private readonly pendingPoses = new Map<number, Pose7>()
  private totalPoints = 0
  private geometryCreates = 0

  constructor(pointSize = DEFAULT_POINT_SIZE) {
    this.group = new THREE.Group()
    this.group.name = 'keyframe-map-layer'
    this.material = new THREE.PointsMaterial({
      size: pointSizeToWorld(pointSize) * 1.5,
      sizeAttenuation: true,
      vertexColors: false,
      color: 0xffffff,
      transparent: false,
      opacity: 0.98,
      depthWrite: true,
    })
    this.material.toneMapped = false
    this.material.customProgramCacheKey = () => 'keyframe-map-disc-v1'
    this.material.onBeforeCompile = shader => {
      shader.vertexShader = shader.vertexShader.replace(
        '#include <logdepthbuf_vertex>',
        'gl_PointSize = clamp(gl_PointSize, 2.2, 8.0);\n#include <logdepthbuf_vertex>',
      )
      shader.fragmentShader = shader.fragmentShader.replace(
        '#include <clipping_planes_fragment>',
        '#include <clipping_planes_fragment>\nif (distance(gl_PointCoord, vec2(0.5)) > 0.5) discard;',
      )
    }
  }

  get chunkCount(): number {
    return this.chunks.size
  }

  get pointCount(): number {
    return this.totalPoints
  }

  /** Exposed for unit tests verifying zero GPU VBO re-uploads across loop closures. */
  get geometryCreateCount(): number {
    return this.geometryCreates
  }

  setPointSize(pointSize: number): void {
    const size = pointSizeToWorld(pointSize) * 1.5
    if (this.material.size !== size) this.material.size = size
  }

  setVisible(visible: boolean): void {
    this.group.visible = visible
  }

  clear(): void {
    for (const pts of this.chunks.values()) {
      this.group.remove(pts)
      pts.geometry.dispose()
    }
    this.chunks.clear()
    this.pendingPoses.clear()
    this.totalPoints = 0
  }

  private applyPose(pts: THREE.Points, pose: Pose7): void {
    const { position, quaternion } = rosPoseToThree(pose)
    pts.position.set(position[0], position[1], position[2])
    pts.quaternion.set(quaternion[0], quaternion[1], quaternion[2], quaternion[3])
    pts.updateMatrix()
  }

  upsertChunk(chunk: KeyframeChunkFrame): void {
    if (this.sessionEpoch !== null && this.sessionEpoch !== chunk.sessionEpoch) {
      this.clear()
    }
    this.sessionEpoch = chunk.sessionEpoch
    const existing = this.chunks.get(chunk.kfId)
    if (existing) {
      this.applyPose(existing, this.pendingPoses.get(chunk.kfId) ?? chunk.pose)
      return
    }
    if (chunk.pointCount <= 0) return

    const geometry = new THREE.BufferGeometry()
    geometry.setAttribute('position', new THREE.BufferAttribute(chunk.localPositionsThree, 3))
    geometry.setDrawRange(0, chunk.pointCount)
    this.geometryCreates += 1

    const pts = new THREE.Points(geometry, this.material)
    pts.frustumCulled = false
    pts.matrixAutoUpdate = false
    pts.renderOrder = 6
    this.applyPose(pts, this.pendingPoses.get(chunk.kfId) ?? chunk.pose)
    this.chunks.set(chunk.kfId, pts)
    this.totalPoints += chunk.pointCount
    this.group.add(pts)
  }

  applyPoseTable(table: PoseGraphTableFrame): void {
    if (this.sessionEpoch !== null && this.sessionEpoch !== table.sessionEpoch) {
      this.clear()
    }
    this.sessionEpoch = table.sessionEpoch
    for (const entry of table.entries) {
      this.pendingPoses.set(entry.kfId, entry)
      const pts = this.chunks.get(entry.kfId)
      if (pts) this.applyPose(pts, entry)
    }
  }

  dispose(scene?: THREE.Scene | null): void {
    this.clear()
    if (scene) scene.remove(this.group)
    this.material.dispose()
  }
}
