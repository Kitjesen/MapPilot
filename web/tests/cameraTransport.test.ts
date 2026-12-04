import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

const pipSource = readFileSync(
  new URL('../src/components/scene/CameraPip.tsx', import.meta.url),
  'utf8',
)
const cameraHookSource = readFileSync(
  new URL('../src/hooks/useCamera.ts', import.meta.url),
  'utf8',
)
const videoFrameHookSource = readFileSync(
  new URL('../src/hooks/useVideoFrame.ts', import.meta.url),
  'utf8',
)
const rotatedVideoHookSource = readFileSync(
  new URL('../src/hooks/useRotatedVideoLayout.ts', import.meta.url),
  'utf8',
)
const sceneStyles = readFileSync(
  new URL('../src/components/SceneView.module.css', import.meta.url),
  'utf8',
)

test('React camera keeps the Gateway JPEG WebSocket as its reliable path', () => {
  assert.match(pipSource, /useWHEP/)
  assert.match(pipSource, /useCamera/)
  assert.match(pipSource, /'\/ws\/camera'/)
  assert.doesNotMatch(pipSource, /useWebRTC\(|\/api\/v1\/webrtc\/offer/)
  assert.match(pipSource, /visible && !useWebRTCCamera \? '\/ws\/camera' : ''/)
  assert.doesNotMatch(pipSource, /whepFailed|8000/)
  assert.match(cameraHookSource, /new WebSocket\(wsUrl\)/)
  assert.match(cameraHookSource, /setFrameCount\(n => n \+ 1\)/)
  assert.match(pipSource, /whepConnected && cameraVideoFrame\.hasFrame && cameraVideoLayout\.ready/)
  assert.match(videoFrameHookSource, /requestVideoFrameCallback/)
  assert.match(videoFrameHookSource, /video\.srcObject = null/)
})

test('camera views preserve the upright orientation supplied by Gateway', () => {
  assert.doesNotMatch(sceneStyles, /\.cameraPipImg\s*\{[^}]*rotate\(/s)
  assert.match(sceneStyles, /\.cameraPipMedia\s*\{[^}]*aspect-ratio:\s*4\s*\/\s*3/s)
  assert.match(pipSource, /useRotatedVideoLayout/)
  assert.match(rotatedVideoHookSource, /fitRotatedVideo/)
})
