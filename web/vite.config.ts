import { defineConfig, type Plugin } from 'vite'
import react from '@vitejs/plugin-react'
import { spawnSync } from 'node:child_process'
import { readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs'
import { extname, join, resolve } from 'node:path'
import { fileURLToPath, URL } from 'node:url'
import { brotliCompressSync, constants as zlibConstants, gzipSync } from 'node:zlib'

// Change ROBOT_HOST to your robot's IP for local development
const ROBOT_HOST = process.env.ROBOT_HOST || 'localhost:5050'
const APP_VERSION: string = JSON.parse(readFileSync(new URL('./package.json', import.meta.url), 'utf8')).version

// Capture the source at build time. The gateway serving dist can be in another checkout.
const { stdout: gitStatus } = spawnSync('git', [
  '--no-optional-locks', 'status', '--porcelain=v2', '--branch', '--no-ahead-behind', '--', '.',
], { cwd: new URL('.', import.meta.url), encoding: 'utf8', windowsHide: true })
const branch = gitStatus?.match(/^# branch\.head (.+)$/m)?.[1]
const revision = gitStatus?.match(/^# branch\.oid ([a-f0-9]{8})/m)?.[1]
const webBuild = {
  source: revision ? `${branch} @ ${revision}` : APP_VERSION,
  modified: Boolean(gitStatus && /^[12u?] /m.test(gitStatus)),
}

const COMPRESSIBLE_EXTS = new Set(['.js', '.css', '.svg', '.woff2', '.glb'])
const TEXT_EXTS = new Set(['.js', '.css', '.svg'])
const MIN_COMPRESS_BYTES = 1024

// Core modules shared between the initial app shell and lazy views.
// Grouping them avoids emitting dozens of tiny 0.3-15 KB fragments that stall HTTP/1.1.
const CORE_SHARED_PATTERNS = [
  '/src/i18n',
  '/src/services/api.',
  '/src/services/observationMode.',
  '/src/services/sceneTelemetry.',
  '/src/services/navigationStatus.',
  '/src/services/mapSavePresentation.',
  '/src/services/mapThumbnail.',
  '/src/services/mapPreview.',
  '/src/services/sceneFormat.',
  '/src/services/stairAnnotations.',
  '/src/services/mapLabel.',
  '/src/services/recordingStatus.',
  '/src/services/sensors.',
  '/src/services/teleopControl.',
  '/src/services/agentConversation.',
  '/src/services/botProfile.',
  '/src/services/botShapes.',
  '/src/services/modeControl.',
  '/src/services/motionTruth.',
  '/src/services/instructionTask.',
  '/src/services/currentNavigationTask.',
  '/src/services/mapEntry.',
  '/src/services/agentTargetPreview.',
  '/src/services/agentWorkspace.',
  '/src/services/navigationPreview.',
  '/src/guide/markdown.',
  '/src/hooks/useRotatedVideoLayout.',
  '/src/hooks/useVideoFrame.',
  '/src/hooks/useWHEP.',
  '/src/hooks/useMapSaves.',
  '/src/hooks/useMapSettings.',
  '/src/hooks/useSensorMonitor.',
  '/src/hooks/useImuMonitor.',
  '/src/components/MapProgress.',
  '/src/components/scene/sceneFormat.',
  '/src/components/sensors/SensorMark.',
  '/src/components/sensors/TraceChart.',
  '/src/components/Modal.',
  '/src/components/LingTuMark.',
  '/src/components/floatingWidgetLayout.',
  '/src/components/menuEvents.',
  '/src/components/SceneView.module.css',
  '/src/components/SensorMonitor.module.css',
  '/src/components/agentConversation/LiveCameraCard.module.css',
]

function walkFiles(dir: string): string[] {
  const results: string[] = []
  let entries
  try {
    entries = readdirSync(dir, { withFileTypes: true })
  } catch {
    return results
  }
  for (const entry of entries) {
    const full = join(dir, entry.name)
    if (entry.isDirectory()) results.push(...walkFiles(full))
    else if (entry.isFile()) results.push(full)
  }
  return results
}

function precompressAssetsPlugin(): Plugin {
  let outDir = 'dist'
  return {
    name: 'lingtu-precompress-assets',
    apply: 'build',
    configResolved(config) {
      outDir = resolve(config.root, config.build.outDir)
    },
    closeBundle() {
      const assetsDir = join(outDir, 'assets')
      for (const file of walkFiles(assetsDir)) {
        const ext = extname(file).toLowerCase()
        if (!COMPRESSIBLE_EXTS.has(ext)) continue
        if (statSync(file).size < MIN_COMPRESS_BYTES) continue
        const raw = readFileSync(file)
        const mode = TEXT_EXTS.has(ext)
          ? zlibConstants.BROTLI_MODE_TEXT
          : zlibConstants.BROTLI_MODE_GENERIC
        const br = brotliCompressSync(raw, {
          params: {
            [zlibConstants.BROTLI_PARAM_MODE]: mode,
            [zlibConstants.BROTLI_PARAM_QUALITY]: 10,
            [zlibConstants.BROTLI_PARAM_SIZE_HINT]: raw.length,
          },
        })
        if (br.length < raw.length) writeFileSync(`${file}.br`, br)
        const gz = gzipSync(raw, { level: 9 })
        if (gz.length < raw.length) writeFileSync(`${file}.gz`, gz)
      }
    },
  }
}

export default defineConfig({
  plugins: [react(), precompressAssetsPlugin()],
  define: {
    'import.meta.env.VITE_APP_VERSION': JSON.stringify(APP_VERSION),
    __LINGTU_WEB_BUILD__: JSON.stringify(webBuild),
  },
  server: {
    port: 3000,
    fs: {
      allow: [fileURLToPath(new URL('..', import.meta.url))],
    },
    proxy: {
      '/_AMapService': `http://${ROBOT_HOST}`,
      '/api': `http://${ROBOT_HOST}`,
      '/ws': { target: `ws://${ROBOT_HOST}`, ws: true },
      '/mcp': `http://${ROBOT_HOST}`,
      '/map': `http://${ROBOT_HOST}`,
      '/robot': `http://${ROBOT_HOST}`,
    },
  },
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    rollupOptions: {
      input: {
        app: fileURLToPath(new URL('./index.html', import.meta.url)),
      },
      output: {
        manualChunks(id) {
          const normalized = id.replace(/\\/g, '/')
          if (normalized.includes('/node_modules/')) {
            if (normalized.includes('/node_modules/three/')) return 'three.module'
            if (normalized.includes('/node_modules/react-dom/')
              || normalized.includes('/node_modules/react/')
              || normalized.includes('/node_modules/scheduler/')) return 'react-vendor'
            if (normalized.includes('/node_modules/lucide-react/')) return 'icons-vendor'
            return undefined
          }
          if (CORE_SHARED_PATTERNS.some(pattern => normalized.includes(pattern))) {
            return 'app-core'
          }
          return undefined
        },
      },
    },
  },
})
