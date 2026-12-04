import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

test('switching between navigation and mapping keeps the 3D workspace mounted and uses SlideReleaseModal', () => {
  const appSource = readFileSync(new URL('../src/App.tsx', import.meta.url), 'utf8')
  assert.match(appSource, /key=\{sceneWorkspace \? 'scene-workspace' : activeTab\}/)
  assert.doesNotMatch(appSource, /window\.confirm\(/)
  assert.match(appSource, /<SlideReleaseModal/)
})

test('Scene3D uses high-contrast light-theme scan color and damps quadruped vertical follow bobbing', () => {
  const sceneSource = readFileSync(new URL('../src/components/Scene3D.tsx', import.meta.url), 'utf8')
  assert.match(sceneSource, /LIVE_SCAN_COLOR_LIGHT = 0x2563eb/)
  assert.match(sceneSource, /darkTheme \? LIVE_SCAN_COLOR_DARK : LIVE_SCAN_COLOR_LIGHT/)
  assert.match(sceneSource, /rawDy \* yAlpha/)
})

test('camera view controls stay visible when a goal or mission dock card is active', () => {
  const css = readFileSync(new URL('../src/components/SceneView.module.css', import.meta.url), 'utf8')
  assert.doesNotMatch(css, /\.bottomRightHud\s*\{\s*opacity:\s*0/)
  assert.match(css, /\.bottomRightHud\s*\{\s*top:\s*calc\(var\(--camera-empty-top\) \+ 64px\)/)
})

test('ToastContainer supports 3-layer depth stacking, hover-pause, repeat count, and swipe-right dismissal', () => {
  const toastTsx = readFileSync(new URL('../src/components/Toast.tsx', import.meta.url), 'utf8')
  const toastCss = readFileSync(new URL('../src/components/Toast.module.css', import.meta.url), 'utf8')
  const useToastTs = readFileSync(new URL('../src/hooks/useToast.ts', import.meta.url), 'utf8')
  assert.match(toastTsx, /SWIPE_DISMISS_PX/)
  assert.match(toastTsx, /data-stacked=/)
  assert.match(toastTsx, /onPause/)
  assert.match(toastTsx, /×\{repeatCount\}/)
  assert.doesNotMatch(toastTsx, /function kindTitle/)
  assert.match(toastCss, /data-depth='1'/)
  assert.match(toastCss, /data-depth='2'/)
  assert.match(toastCss, /data-paused='true'/)
  assert.doesNotMatch(toastCss, /inset 3px 0 0/)
  assert.match(useToastTs, /pauseAll/)
  assert.match(useToastTs, /native_recorder_unavailable/)
})

test('3D right-click menu, 3-tier speed presets, side-docked assistant, and ego causal pill are wired', () => {
  const pointers = readFileSync(new URL('../src/components/scene3d/useScenePointers.ts', import.meta.url), 'utf8')
  const sceneView = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')
  const goalCard = readFileSync(new URL('../src/components/scene/GoalConfirmCard.tsx', import.meta.url), 'utf8')
  const chat = readFileSync(new URL('../src/components/AgentConversation.tsx', import.meta.url), 'utf8')
  const ribbon = readFileSync(new URL('../src/components/scene3d/layers/trajectoryRibbon.ts', import.meta.url), 'utf8')

  assert.match(pointers, /onContextMenu:\s*handleContextMenu/)
  assert.match(sceneView, /canvasContextMenu/)
  assert.match(sceneView, /egoCausalStatus/)
  assert.match(goalCard, /GOAL_SPEED_PRESETS/)
  assert.match(chat, /setSideDocked\(true\)/)
  assert.match(ribbon, /sweptGain = this\.kind === 'local' \? 1 : 1 \+ cur\.turn \* 0\.22/)
  assert.match(ribbon, /maxHingeSq/)
})
