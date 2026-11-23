import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import ts from 'typescript'

const sceneSource = readFileSync(new URL('../src/components/SceneView.tsx', import.meta.url), 'utf8')
const pipSource = readFileSync(new URL('../src/components/scene/CameraPip.tsx', import.meta.url), 'utf8')
const hudSource = readFileSync(new URL('../src/components/scene/SceneHud.tsx', import.meta.url), 'utf8')
const css = readFileSync(new URL('../src/components/SceneView.module.css', import.meta.url), 'utf8')
const pipFile = ts.createSourceFile('CameraPip.tsx', pipSource, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX)

test('one optional camera preview stays inside the map in normal and full-screen layouts', () => {
  const previews: ts.JsxElement[] = []
  const visit = (node: ts.Node) => {
    if (ts.isJsxElement(node) && node.openingElement.attributes.properties.some(attribute =>
      ts.isJsxAttribute(attribute) && attribute.name.getText(pipFile) === 'aria-label'
      && attribute.initializer?.getText(pipFile) === '"相机实时画面"')) previews.push(node)
    ts.forEachChild(node, visit)
  }
  visit(pipFile)
  assert.equal(previews.length, 1, 'normal and fullscreen must share one preview, not duplicate video')
  assert.match(sceneSource, /className=\{styles\.canvasWrap\}[\s\S]*?<CameraPip/)
  assert.equal((pipSource.match(/useCamera\(/g) ?? []).length, 1)
  assert.equal((pipSource.match(/useWHEP\(/g) ?? []).length, 1)
  assert.equal((pipSource.match(/useVideoFrame\(/g) ?? []).length, 1)
  assert.match(pipSource, /whepConnected && cameraVideoFrame\.hasFrame && cameraVideoLayout\.ready/)
  assert.match(pipSource, /visible && !useWebRTCCamera \? '\/ws\/camera' : ''/)
  assert.match(pipSource, /whepStream \|\| \(jpegRecovered && imgSrc\)/)
  assert.match(pipSource, /useRotatedVideoLayout/)
  assert.match(previews[0].getText(pipFile), /aria-hidden=\{!hasFrame\}/)
  assert.match(previews[0].getText(pipFile), /hasFrame && \(\s*<div className=\{styles\.cameraPipHeader\}/)
  assert.match(pipSource, /toggleRef\.current\?\.focus\(\)/)
  assert.match(css, /\.canvasControls\s*\{[^}]*left:\s*16px/s)
  assert.match(css, /\.cameraPip\s*\{[^}]*position:\s*absolute;[^}]*top:\s*calc\(var\(--camera-empty-top\) \+ 64px \+ var\(--robot-summary-height, 0px\)\);[^}]*right:\s*var\(--scene-tools-inset\)/s)
  assert.match(css, /\.cameraPipImg\s*\{[^}]*object-fit:\s*contain/s)
  assert.match(css, /\.cameraPipVideoPending\s*\{[^}]*opacity:\s*0/s)
  assert.match(css, /\.cameraDockEmpty\s*\{[^}]*opacity:\s*0;[^}]*pointer-events:\s*none/s)
  assert.doesNotMatch(css, /\.cameraDockEmpty\s*\{[^}]*(?:display:\s*none|visibility:\s*hidden)/s)
})

test('the fixed scene tools share one camera toggle outside the clipped media', () => {
  const group = hudSource.match(/<div className=\{styles\.sceneToolGroup\}([\s\S]*?)<\/div>\s*<\/div>/)?.[1]
  assert.ok(group)
  assert.match(group, /ref=\{cameraToggleRef\}[^>]*id="scene-camera-toggle"/)
  assert.equal((hudSource.match(/id="scene-camera-toggle"/g) ?? []).length, 1)
  assert.match(group, /<span>相机<\/span>/)
  assert.match(group, /<span>图层<\/span>/)
  assert.doesNotMatch(group, /显示设置|viewMenu|全屏地图|控制与定位诊断/)
  assert.match(group, /cameraAvailable && \(/)
  assert.match(group, /cameraHasFrame \? '实时' : cameraLastFrameAt \? '中断' : '等待'/)
  assert.doesNotMatch(group, /styles\.teleopToggle|setTeleopMode/)
  assert.match(css, /\.mapTools\s*\{[^}]*top:\s*var\(--camera-empty-top\)/s)
  assert.match(css, /\.sceneToolGroup\s*\{[^}]*display:\s*flex/s)
  assert.doesNotMatch(css, /\.sceneToolGroup\s*\{[^}]*(?:overflow:\s*hidden|backdrop-filter|border:)/s)
  assert.match(css, /\.cameraToggle\s*\{[^}]*min-height:\s*44px/s)
})

