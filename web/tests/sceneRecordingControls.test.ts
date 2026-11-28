import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

import {
  RECORDING_STATUS_POLL_MS,
  recordingArtifactDownloadBlocked,
  recordingNeedsRecovery,
  recordingStatusIsActive,
  recordingStatusCanStart,
  formatRecordingDuration,
  recordingStopHasIncompleteData,
} from '../src/services/recordingStatus.ts'

const sceneViewSource = readFileSync(
  new URL('../src/components/SceneView.tsx', import.meta.url),
  'utf8',
)
const inspectorSource = readFileSync(
  new URL('../src/components/scene/SceneInspector.tsx', import.meta.url),
  'utf8',
)
const settingsMenuSource = readFileSync(
  new URL('../src/components/SettingsMenu.tsx', import.meta.url),
  'utf8',
)
const appSource = readFileSync(new URL('../src/App.tsx', import.meta.url), 'utf8')
const topbarSource = readFileSync(new URL('../src/components/Topbar.tsx', import.meta.url), 'utf8')
const recordingPanelSource = readFileSync(
  new URL('../src/components/RecordingPanel.tsx', import.meta.url),
  'utf8',
)
const recordingApiSource = readFileSync(
  new URL('../src/services/api.ts', import.meta.url),
  'utf8',
)

test('recording lives inside System settings with on-demand status polling, not in SceneInspector', () => {
  assert.match(settingsMenuSource, /<RecordingPanel[\s\S]*embedded[\s\S]*showDiagnostics=\{debug\}/)
  assert.match(settingsMenuSource, /recordingOpen && <SystemRecordingSection/)
  assert.doesNotMatch(inspectorSource, /<RecordingPanel/)
  assert.doesNotMatch(appSource, /RecordingPanel/)
  assert.doesNotMatch(topbarSource, /key: 'recording'/)
})

test('status polling is single-owner inside SystemRecordingSection and bounded by RECORDING_STATUS_POLL_MS', () => {
  const statusFetches = [sceneViewSource, inspectorSource, recordingPanelSource, settingsMenuSource]
    .flatMap(source => source.match(/api\.fetchRecordingStatus\(\)/g) ?? [])

  assert.equal(statusFetches.length, 1)
  assert.ok(RECORDING_STATUS_POLL_MS >= 2000)
  assert.match(settingsMenuSource, /RECORDING_STATUS_POLL_MS/)
  assert.doesNotMatch(recordingPanelSource, /fetchRecordingStatus/)
})

test('a stale last-good status cannot leave recording start enabled', () => {
  assert.ok(recordingPanelSource.includes('const recorderReady = statusError === null'))
  assert.ok(recordingPanelSource.includes('const visibleState = statusError'))
  assert.ok(recordingPanelSource.includes('disabled={busy !== null || !active}'))
})

test('an unhealthy active native state is recovery-required, not idle', () => {
  for (const state of ['preparing', 'recording', 'stopping']) {
    const unhealthyActive = {
      state,
      recording: false,
      healthy: false,
    }
    assert.equal(recordingStatusIsActive(unhealthyActive), true)
    assert.equal(recordingNeedsRecovery(unhealthyActive), true)
  }

  assert.equal(recordingNeedsRecovery({ state: 'idle', recording: false, healthy: false }), false)
  assert.match(recordingPanelSource, /const active = recordingStatusIsActive\(status\)/)
  assert.match(recordingPanelSource, /disabled=\{busy !== null \|\| !active\}/)
  assert.match(recordingPanelSource, /Recovery required/)
})

test('a terminal failed recording does not require deleting evidence before recording again', () => {
  assert.equal(recordingStatusCanStart({ available: true, state: 'failed', recording: false, healthy: false }), true)
  assert.equal(recordingStatusCanStart({ available: true, state: 'idle', recording: false, healthy: true }), true)
  for (const state of ['preparing', 'recording', 'stopping']) {
    assert.equal(recordingStatusCanStart({ available: true, state, recording: false, healthy: false }), false)
  }
  assert.equal(recordingStatusCanStart({ available: false, state: 'failed', recording: false, healthy: false }), false)
})

test('sample coverage keeps subsecond recordings visible and preserves long durations', () => {
  assert.equal(formatRecordingDuration(0.2), '0.2s')
  assert.equal(formatRecordingDuration(0.01), '<0.1s')
  assert.equal(formatRecordingDuration(20), '20s')
  assert.equal(formatRecordingDuration(125), '2m 05s')
  assert.equal(formatRecordingDuration(3600), '1h 00m')
})

test('only a confirmed terminal failed capture is described as stopped with incomplete data', () => {
  assert.equal(recordingStopHasIncompleteData('native_recorder_stop_failed', { state: 'failed' }), true)
  assert.equal(recordingStopHasIncompleteData('native_recorder_stop_failed', { state: 'stopping' }), false)
  assert.equal(recordingStopHasIncompleteData('native_recorder_stop_failed', undefined), false)
  assert.equal(recordingStopHasIncompleteData('native_recorder_unavailable', { state: 'failed' }), false)
})

test('artifacts remain non-downloadable until the native session is terminal', () => {
  for (const state of ['preparing', 'recording', 'stopping']) {
    assert.equal(recordingArtifactDownloadBlocked(state), true)
  }
  assert.equal(recordingArtifactDownloadBlocked('completed'), false)
  assert.equal(recordingArtifactDownloadBlocked('failed'), false)
  assert.match(recordingPanelSource, /aria-disabled="true"/)
  assert.match(recordingPanelSource, /Downloads are enabled only after the session stops/)
})

test('session detail races cannot redirect deletion to a different selection', () => {
  assert.match(recordingPanelSource, /const detailRequestIdRef = useRef\(0\)/)
  assert.match(recordingPanelSource, /requestId === detailRequestIdRef\.current/)
  assert.match(recordingPanelSource, /const sessionId = detail\?\.session\.session_id/)
  assert.match(recordingPanelSource, /api\.deleteRecording\(sessionId\)/)
  assert.doesNotMatch(recordingPanelSource, /api\.deleteRecording\(selectedId\)/)
  assert.match(recordingPanelSource, /value === undefined \|\| !Number\.isFinite\(value\)/)
})

test('recording panel sends bounded configuration and hides Gateway/DDS/ltplay jargon from operators', () => {
  assert.match(recordingPanelSource, /minimumFreeGiB/)
  assert.match(recordingPanelSource, /camera/)
  assert.match(recordingPanelSource, /Recorder is not ready/)
  assert.doesNotMatch(recordingPanelSource, /Gateway is unavailable|启动 Gateway|原生录制器|DDS 样本/)
  assert.match(recordingPanelSource, /native_recorder_unavailable/)
  assert.match(recordingPanelSource, /未接入录制服务/)
  assert.match(recordingPanelSource, /debugMode && \(\s*<div className=\{styles\.playCommand\}>/)
  assert.doesNotMatch(recordingPanelSource, /dds-topic|dds-domain|camera-color-shm/)
  assert.doesNotMatch(recordingPanelSource, /captureProfile|value="evidence"/)
  assert.match(recordingPanelSource, /capture_profile: 'sensors'/)
  assert.match(recordingApiSource, /capture_profile: config\.capture_profile \?\? 'sensors'/)
  assert.match(recordingApiSource, /task_id: config\.task_id/)
  assert.match(recordingApiSource, /minimum_free_gib: config\.minimum_free_gib \?\? 5/)
})
