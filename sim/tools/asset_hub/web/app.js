import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { DRACOLoader } from 'three/addons/loaders/DRACOLoader.js';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import { MTLLoader } from 'three/addons/loaders/MTLLoader.js';
import { ColladaLoader } from 'three/addons/loaders/ColladaLoader.js';
import { EXRLoader } from 'three/addons/loaders/EXRLoader.js';
import { RGBELoader } from 'three/addons/loaders/RGBELoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

const CATEGORIES = [
  { id: 'all', label: '全部资产', icon: 'grid' },
  { id: '01_vehicles', label: '01 车辆载具', icon: 'truck' },
  { id: '02_humans_survivors', label: '02 人员幸存者', icon: 'person' },
  { id: '03_buildings_structures', label: '03 建筑结构', icon: 'building' },
  { id: '04_rubble_destruction', label: '04 废墟碎块', icon: 'rubble' },
  { id: '05_emergency_rescue', label: '05 应急救援', icon: 'rescue' },
  { id: '06_street_urban', label: '06 街道设施', icon: 'street' },
  { id: '07_industrial_indoor', label: '07 工业与室内', icon: 'factory' },
  { id: '08_vegetation_terrain', label: '08 植被与地形', icon: 'tree' },
  { id: '09_vfx_pyro_vdb', label: '09 火烟体积', icon: 'flame' },
  { id: '10_pbr_materials', label: '10 材质贴图', icon: 'material' },
  { id: '11_hdris_skies', label: '11 环境天空', icon: 'sky' },
];

const CATEGORY_LABELS = Object.fromEntries(CATEGORIES.map((c) => [c.id, c.label]));
const CATEGORY_ORDER = Object.fromEntries(CATEGORIES.map((c, idx) => [c.id, idx]));

const BIOMES = [
  { code: 'B1', name: '震火老城' },
  { code: 'B2', name: '高架断塌' },
  { code: 'B3', name: '台风内涝' },
  { code: 'B4', name: '石化危化' },
  { code: 'B5', name: '地下车库' },
  { code: 'B6', name: '滑坡隧道' },
  { code: 'B7', name: '山火' },
  { code: 'B8', name: '停电夜战' },
];

const BIOME_MAP = Object.fromEntries(BIOMES.map((b) => [b.code, `${b.code} ${b.name}`]));

const CHANNEL_DEFS = [
  { key: 'albedo', label: '漫反射' },
  { key: 'normal', label: '法线' },
  { key: 'roughness', label: '粗糙度' },
  { key: 'orm', label: '综合贴图' },
  { key: 'displacement', label: '置换' },
];

const LIGHTING_PRESETS = {
  studio: {
    bg: 0x11161f,
    hemiSky: 0xdbeafe,
    hemiGround: 0x1e293b,
    hemiInt: 0.65,
    keyCol: 0xfff8ef,
    keyInt: 2.35,
    keyPos: [5.5, 8.2, 6.0],
    fillCol: 0xcbd5e1,
    fillInt: 0.72,
    fillPos: [-6.0, 4.0, 3.5],
    rimCol: 0x7dd3fc,
    rimInt: 1.15,
    rimPos: [-3.5, 5.5, -6.5],
    envInt: 0.85,
    exposure: 1.05,
  },
  day: {
    bg: 0x223042,
    hemiSky: 0xdbeafe,
    hemiGround: 0x475569,
    hemiInt: 1.0,
    keyCol: 0xfff5e0,
    keyInt: 3.0,
    keyPos: [6.5, 10.5, 5.5],
    fillCol: 0xbae6fd,
    fillInt: 0.85,
    fillPos: [-5.5, 5.5, 4.0],
    rimCol: 0xe0f2fe,
    rimInt: 0.75,
    rimPos: [-4.0, 6.0, -6.0],
    envInt: 1.05,
    exposure: 1.02,
  },
  dusk: {
    bg: 0x19151d,
    hemiSky: 0xfdba74,
    hemiGround: 0x1e1b4b,
    hemiInt: 0.58,
    keyCol: 0xfb923c,
    keyInt: 2.7,
    keyPos: [7.8, 3.4, 5.0],
    fillCol: 0x818cf8,
    fillInt: 0.65,
    fillPos: [-5.5, 3.8, 3.0],
    rimCol: 0x60a5fa,
    rimInt: 1.45,
    rimPos: [-4.5, 4.8, -6.2],
    envInt: 0.68,
    exposure: 1.06,
  },
};

const ICONS = {
  grid: '<rect x="3" y="3" width="7" height="7" rx="1.5"/><rect x="14" y="3" width="7" height="7" rx="1.5"/><rect x="3" y="14" width="7" height="7" rx="1.5"/><rect x="14" y="14" width="7" height="7" rx="1.5"/>',
  truck: '<path d="M2 7h11v9H2zM13 10h4l3 3v3h-7z"/><circle cx="6.5" cy="17.5" r="2"/><circle cx="16.5" cy="17.5" r="2"/>',
  person: '<circle cx="12" cy="6.5" r="3"/><path d="M5.5 20a6.5 6.5 0 0 1 13 0"/>',
  building: '<path d="M4 21V5l8-2 8 2v16M9 9h2M13 9h2M9 13h2M13 13h2M10 21v-4h4v4"/>',
  rubble: '<path d="m3 19 4-7 4 2 3-6 7 11H3z"/><path d="m8 19 3-4 4 4"/>',
  rescue: '<rect x="3" y="6" width="18" height="13" rx="2"/><path d="M9 6V4h6v2M12 9.5v6M9 12.5h6"/>',
  street: '<path d="M12 3v18M8 7h8M6 21h12"/><circle cx="16" cy="7" r="1.5"/>',
  factory: '<path d="M3 21V10l6 4v-4l6 4V5h6v16H3z"/>',
  tree: '<path d="M12 3 6 12h4l-3 6h10l-3-6h4L12 3zM12 18v3"/>',
  flame: '<path d="M12 3c2.5 3.2 5 5.6 5 9.2a5 5 0 0 1-10 0c0-2 1-3.8 2.2-5.2.3 1.4 1.2 2.2 2.3 2.4C11 7 11.4 4.8 12 3z"/>',
  material: '<circle cx="12" cy="12" r="8"/><path d="M12 4a8 8 0 0 1 0 16V4z"/>',
  sky: '<circle cx="12" cy="11" r="4"/><path d="M3 18h18M5 11H3m18 0h-2m-7-7V2m5.6 3.4 1.4-1.4M6.4 5.4 5 4"/>',
  box: '<path d="M12 3 4 7.5v9L12 21l8-4.5v-9L12 3z"/><path d="M4 7.5 12 12l8-4.5M12 12v9"/>',
};

const PAGE_SIZE = 60;

// Application state
const state = {
  assets: [],
  filtered: [],
  renderedCount: 0,
  category: 'all',
  source: 'all',
  license: '',
  biome: '',
  search: '',
  sort: 'category',
  view: 'grid',
  activeAssetId: null,
  thumbBust: new Map(),
  assetFilesCache: new Map(),
  batchRunning: false,
  batchCancelled: false,
};

// DOM references
const el = {
  statTotalCount: document.getElementById('statTotalCount'),
  statTotalSize: document.getElementById('statTotalSize'),
  categoryList: document.getElementById('categoryList'),
  sourceFilter: document.getElementById('sourceFilter'),
  licenseFilter: document.getElementById('licenseFilter'),
  biomeFilter: document.getElementById('biomeFilter'),
  btnResetFilters: document.getElementById('btnResetFilters'),
  searchInput: document.getElementById('searchInput'),
  btnClearSearch: document.getElementById('btnClearSearch'),
  sortSelect: document.getElementById('sortSelect'),
  viewToggle: document.getElementById('viewToggle'),
  btnBatchThumb: document.getElementById('btnBatchThumb'),
  btnReindex: document.getElementById('btnReindex'),
  batchBar: document.getElementById('batchBar'),
  batchLabel: document.getElementById('batchLabel'),
  batchCount: document.getElementById('batchCount'),
  batchFill: document.getElementById('batchFill'),
  btnBatchStop: document.getElementById('btnBatchStop'),
  resultCount: document.getElementById('resultCount'),
  resultSize: document.getElementById('resultSize'),
  activeTags: document.getElementById('activeTags'),
  galleryScroll: document.getElementById('galleryScroll'),
  galleryContainer: document.getElementById('galleryContainer'),
  emptyState: document.getElementById('emptyState'),
  emptyTitle: document.getElementById('emptyTitle'),
  scrollSentinel: document.getElementById('scrollSentinel'),
  inspectorModal: document.getElementById('inspectorModal'),
  stageCanvasWrap: document.getElementById('stageCanvasWrap'),
  stageImageWrap: document.getElementById('stageImageWrap'),
  stageImage: document.getElementById('stageImage'),
  stageMetaWrap: document.getElementById('stageMetaWrap'),
  stageLoader: document.getElementById('stageLoader'),
  stageLoaderText: document.getElementById('stageLoaderText'),
  stageTelemetry: document.getElementById('stageTelemetry'),
  stageDock: document.getElementById('stageDock'),
  dockLighting: document.getElementById('dockLighting'),
  dockSep1: document.getElementById('dockSep1'),
  dockModelTools: document.getElementById('dockModelTools'),
  dockPbrTools: document.getElementById('dockPbrTools'),
  dockHdriTools: document.getElementById('dockHdriTools'),
  dockSep2: document.getElementById('dockSep2'),
  btnWireframe: document.getElementById('btnWireframe'),
  btnResetCam: document.getElementById('btnResetCam'),
  btnCaptureThumb: document.getElementById('btnCaptureThumb'),
  channelStrip: document.getElementById('channelStrip'),
  btnPrevAsset: document.getElementById('btnPrevAsset'),
  btnNextAsset: document.getElementById('btnNextAsset'),
  btnCloseInspector: document.getElementById('btnCloseInspector'),
  inspTitle: document.getElementById('inspTitle'),
  inspBadges: document.getElementById('inspBadges'),
  inspSpecs: document.getElementById('inspSpecs'),
  inspBiomesGroup: document.getElementById('inspBiomesGroup'),
  inspBiomes: document.getElementById('inspBiomes'),
  inspTagsGroup: document.getElementById('inspTagsGroup'),
  inspTags: document.getElementById('inspTags'),
  inspPath: document.getElementById('inspPath'),
  btnCopyPath: document.getElementById('btnCopyPath'),
  btnOpenFolder: document.getElementById('btnOpenFolder'),
  channelLightbox: document.getElementById('channelLightbox'),
  lightboxTitle: document.getElementById('lightboxTitle'),
  lightboxImage: document.getElementById('lightboxImage'),
  btnCloseLightbox: document.getElementById('btnCloseLightbox'),
  toast: document.getElementById('toast'),
};

// Utility functions
function svgIcon(name, cls = 'cat-icon') {
  const inner = ICONS[name] || ICONS.box;
  return `<svg class="${cls}" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round">${inner}</svg>`;
}

function escapeHtml(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

function formatSize(bytes) {
  const n = Number(bytes) || 0;
  if (n >= 1024 ** 3) return `${(n / 1024 ** 3).toFixed(2)} GB`;
  if (n >= 1024 ** 2) return `${(n / 1024 ** 2).toFixed(n >= 100 * 1024 ** 2 ? 0 : 1)} MB`;
  if (n >= 1024) return `${(n / 1024).toFixed(0)} KB`;
  return `${n} B`;
}

function formatMbShort(bytes) {
  const mb = (Number(bytes) || 0) / (1024 * 1024);
  if (mb >= 1024) return `${(mb / 1024).toFixed(1)}G`;
  if (mb >= 10) return `${Math.round(mb)}M`;
  if (mb >= 0.1) return `${mb.toFixed(1)}M`;
  return '0M';
}

function formatDims(sizeVec) {
  const fmt = (v) => {
    if (v >= 100) return v.toFixed(0);
    if (v >= 10) return v.toFixed(1);
    if (v >= 0.1) return v.toFixed(2);
    return v.toFixed(3);
  };
  return `${fmt(sizeVec.x)} × ${fmt(sizeVec.z)} × ${fmt(sizeVec.y)} m`;
}

function formatTris(n) {
  const count = Math.round(n);
  if (count >= 1e6) return `${(count / 1e6).toFixed(2)}M 面`;
  if (count >= 1e3) return `${(count / 1e3).toFixed(1)}k 面`;
  return `${count} 面`;
}

let toastTimer = null;
function showToast(msg, isError = false) {
  el.toast.textContent = msg;
  el.toast.classList.toggle('error', isError);
  el.toast.classList.remove('hidden');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.toast.classList.add('hidden'), 2400);
}

function normPath(p) {
  return String(p || '')
    .replace(/\\/g, '/')
    .replace(/^(?:\.\/)+/, '')
    .replace(/^\/+/, '');
}

function relPathFromRoot(rootDir, filePath) {
  const r = normPath(rootDir).replace(/\/+$/, '');
  const f = normPath(filePath);
  if (!f) return '';
  if (r && f.toLowerCase().startsWith(`${r.toLowerCase()}/`)) {
    return f.slice(r.length + 1);
  }
  return f;
}

function encodeRelPath(rel) {
  return normPath(rel)
    .split('/')
    .filter(Boolean)
    .map((seg) => encodeURIComponent(seg))
    .join('/');
}

function assetFileUrl(assetId, relPath) {
  return `/api/asset-file/${encodeURIComponent(assetId)}/${encodeRelPath(relPath)}`;
}

function thumbUrlFor(asset) {
  if (!asset.thumbnail) return '';
  let raw = String(asset.thumbnail).trim().replace(/\\/g, '/');
  if (!raw) return '';
  let url = '';
  if (raw.startsWith('/api/thumb/')) {
    url = raw;
  } else {
    const filename = raw.includes('/') ? raw.slice(raw.lastIndexOf('/') + 1) : raw;
    url = `/api/thumb/${encodeURIComponent(filename)}`;
  }
  const bust = state.thumbBust.get(asset.id);
  return bust ? `${url}?v=${bust}` : url;
}

function classifyLicense(raw) {
  const s = String(raw || '').trim();
  if (!s) return '内部';
  if (/cc0|public\s*domain/i.test(s)) return 'CC0';
  if (/cc[\s-]*by/i.test(s)) return 'CC-BY';
  if (/mit/i.test(s)) return 'MIT-0';
  if (/apache/i.test(s)) return 'Apache';
  if (/internal|proprietary|内部|本地|custom|lingtu/i.test(s)) return '内部';
  return s;
}

function normalizeBiomes(raw) {
  if (!Array.isArray(raw)) return [];
  const out = new Set();
  for (const item of raw) {
    const str = String(item || '').trim();
    if (/^all$/i.test(str)) {
      BIOMES.forEach((b) => out.add(b.code));
      continue;
    }
    const m = str.match(/B[1-8]/i);
    if (m) out.add(m[0].toUpperCase());
  }
  return Array.from(out).sort();
}

function inferKind(raw, format, category) {
  const k = String(raw || '').toLowerCase();
  if (['model_3d', 'pbr_material', 'hdri', 'vdb_volume', 'archive'].includes(k)) return k;
  if (category === '10_pbr_materials') return 'pbr_material';
  if (category === '11_hdris_skies') return 'hdri';
  if (category === '09_vfx_pyro_vdb' || format === 'VDB') return 'vdb_volume';
  if (['GLB', 'GLTF', 'OBJ', 'DAE'].includes(format)) return 'model_3d';
  if (['EXR', 'HDR'].includes(format)) return 'hdri';
  if (['ZIP', 'TAR', 'GZ', '7Z', 'RAR'].includes(format)) return 'archive';
  return 'other';
}

function normalizeMaps(asset) {
  const src = asset.maps || asset.textures || asset.channels || asset.pbr_maps || {};
  if (!src || typeof src !== 'object') return {};
  const pick = (keys) => {
    for (const k of keys) {
      if (src[k]) return relPathFromRoot(asset.root_dir, src[k]);
    }
    return '';
  };
  const out = {};
  const albedo = pick(['albedo', 'diffuse', 'diff', 'color', 'basecolor', 'base_color', 'col']);
  const normal = pick(['normal', 'nor_gl', 'nor', 'normal_gl', 'norm', 'nor_dx']);
  const roughness = pick(['roughness', 'rough', 'rgh']);
  const orm = pick(['orm', 'arm', 'ao_rough_metal', 'packed']);
  const displacement = pick(['displacement', 'disp', 'height', 'bump']);
  const ao = pick(['ao', 'ambient_occlusion', 'occ']);
  const metalness = pick(['metalness', 'metallic', 'metal']);
  if (albedo) out.albedo = albedo;
  if (normal) out.normal = normal;
  if (roughness) out.roughness = roughness;
  if (orm) out.orm = orm;
  if (displacement) out.displacement = displacement;
  if (ao) out.ao = ao;
  if (metalness) out.metalness = metalness;
  return out;
}

function normalizeAsset(raw, idx) {
  const id = String(raw.id || raw.asset_id || `asset_${idx}`);
  const rootDir = normPath(raw.root_dir || raw.dir || '');
  const primaryRaw = normPath(raw.primary_path || raw.primary_file || raw.file || '');
  const primaryRel = relPathFromRoot(rootDir, primaryRaw);
  const extMatch = (primaryRel || rootDir).match(/\.([a-z0-9]+)$/i);
  const format = String(raw.format || (extMatch ? extMatch[1] : '') || 'FILE').replace(/^\./, '').toUpperCase();
  const category = String(raw.category || '07_industrial_indoor');
  const kind = inferKind(raw.kind, format, category);
  const sizeBytes =
    raw.size_bytes != null
      ? Number(raw.size_bytes)
      : raw.size_mb != null
        ? Math.round(Number(raw.size_mb) * 1024 * 1024)
        : 0;

  const rawOrigin = String(raw.origin || raw.source_status || raw.source_type || raw.status || '').toLowerCase();
  const isNew = rawOrigin === 'external_new' || rawOrigin === 'new' || raw.is_new === true;
  const sourceStatus = isNew ? 'external_new' : 'local_existing';
  const usedInV8 = Boolean(raw.used_in_disaster_v8 ?? raw.used_in_v8 ?? raw.active_in_world ?? false);
  const licenseRaw = String(raw.license || '内部').trim();
  const licenseGroup = classifyLicense(licenseRaw);
  const biomes = normalizeBiomes(raw.biomes);
  const tags = Array.isArray(raw.tags) ? raw.tags.map((t) => String(t)) : [];
  const rawStats = raw.stats && typeof raw.stats === 'object' ? raw.stats : {};
  const stats = {
    triangles: rawStats.triangles != null ? Number(rawStats.triangles) : null,
    vertices: rawStats.vertices != null ? Number(rawStats.vertices) : null,
    resolution: rawStats.resolution ? String(rawStats.resolution) : '',
  };
  const repoPath = primaryRaw
    ? rootDir && !primaryRaw.toLowerCase().startsWith(rootDir.toLowerCase())
      ? `${rootDir}/${primaryRaw}`
      : primaryRaw
    : rootDir;

  const normalized = {
    id,
    name: String(raw.name || raw.title || id),
    category,
    kind,
    format,
    sizeBytes,
    rootDir,
    primaryRel,
    repoPath,
    thumbnail: raw.thumbnail ? String(raw.thumbnail) : '',
    sourceStatus,
    usedInV8,
    licenseRaw,
    licenseGroup,
    author: String(raw.author || raw.creator || '').trim(),
    sourceUrl: String(raw.source_url || raw.url || '').trim(),
    biomes,
    tags,
    stats,
    maps: normalizeMaps({ ...raw, root_dir: rootDir }),
    searchHaystack: '',
  };
  normalized.searchHaystack = [
    normalized.name,
    normalized.id,
    normalized.format,
    normalized.repoPath,
    normalized.author,
    normalized.licenseRaw,
    ...normalized.tags,
    ...normalized.biomes,
  ]
    .join(' ')
    .toLowerCase();
  return normalized;
}

function isPreviewableModel(asset) {
  return asset.kind === 'model_3d' && ['GLB', 'GLTF', 'OBJ', 'DAE'].includes(asset.format) && Boolean(asset.primaryRel);
}

// ============================================================================
// 3D Geometry / Material / HDRI Loading & GPU Disposal
// ============================================================================
const dracoLoader = new DRACOLoader();
dracoLoader.setDecoderPath('/vendor/three/examples/jsm/libs/draco/gltf/');

function disposeObject3D(root) {
  if (!root) return;
  root.traverse((obj) => {
    if (obj.geometry) obj.geometry.dispose();
    if (obj.material) {
      const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
      for (const m of mats) {
        if (!m) continue;
        for (const key of Object.keys(m)) {
          const val = m[key];
          if (val && val.isTexture) val.dispose();
        }
        m.dispose();
      }
    }
  });
}

function stripEmbeddedSceneNodes(root) {
  const remove = [];
  root.traverse((obj) => {
    if (obj.isCamera || obj.isLight) remove.push(obj);
  });
  for (const node of remove) {
    if (node.parent) node.parent.remove(node);
  }
}

function normalizeAndMeasureModel(rawRoot, maxAniso = 4) {
  stripEmbeddedSceneNodes(rawRoot);
  rawRoot.updateMatrixWorld(true);

  let triangles = 0;
  let meshCount = 0;
  let fallbackMat = null;

  rawRoot.traverse((obj) => {
    if (!obj.isMesh || !obj.geometry) return;
    meshCount += 1;
    if (!obj.geometry.attributes.normal) {
      obj.geometry.computeVertexNormals();
    }
    const idx = obj.geometry.index;
    const pos = obj.geometry.attributes.position;
    if (idx) triangles += idx.count / 3;
    else if (pos) triangles += pos.count / 3;

    obj.castShadow = true;
    obj.receiveShadow = true;

    const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
    const hasCustomMat = mats.some((m) => m && (m.map || m.normalMap || m.name));
    if (!hasCustomMat) {
      if (!fallbackMat) {
        fallbackMat = new THREE.MeshStandardMaterial({
          color: 0xb8c4d4,
          roughness: 0.6,
          metalness: 0.12,
        });
      }
      obj.material = fallbackMat;
    } else {
      for (const m of mats) {
        if (!m) continue;
        for (const tk of ['map', 'normalMap', 'roughnessMap', 'metalnessMap', 'aoMap']) {
          if (m[tk]) {
            m[tk].anisotropy = maxAniso;
            m[tk].needsUpdate = true;
          }
        }
      }
    }
  });

  const rawBox = new THREE.Box3().setFromObject(rawRoot);
  const rawSize = rawBox.isEmpty()
    ? new THREE.Vector3(1, 1, 1)
    : rawBox.getSize(new THREE.Vector3());

  const maxDim = Math.max(rawSize.x, rawSize.y, rawSize.z, 1e-4);
  const targetExtent = 3.2;
  const scale = targetExtent / maxDim;

  const pivot = new THREE.Group();
  pivot.add(rawRoot);
  rawRoot.scale.multiplyScalar(scale);
  pivot.updateMatrixWorld(true);

  const scaledBox = new THREE.Box3().setFromObject(pivot);
  const center = scaledBox.getCenter(new THREE.Vector3());
  rawRoot.position.x -= center.x;
  rawRoot.position.z -= center.z;
  rawRoot.position.y -= scaledBox.min.y;
  pivot.updateMatrixWorld(true);

  const finalBox = new THREE.Box3().setFromObject(pivot);
  const sphere = finalBox.getBoundingSphere(new THREE.Sphere());

  return {
    pivot,
    rawSize,
    triangles: Math.round(triangles),
    meshCount,
    boundingBox: finalBox,
    boundingSphere: sphere,
  };
}

async function loadObjWithMtl(asset) {
  const url = assetFileUrl(asset.id, asset.primaryRel);
  const resp = await fetch(url);
  if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
  const objText = await resp.text();

  const dirUrl = url.slice(0, url.lastIndexOf('/') + 1);
  const mtlMatch = objText.match(/^\s*mtllib\s+(.+?)\s*$/im);
  const mtlCandidates = [];
  if (mtlMatch && mtlMatch[1]) {
    mtlCandidates.push(mtlMatch[1].trim());
  }
  const stem = asset.primaryRel.replace(/\.obj$/i, '').split('/').pop();
  if (stem) mtlCandidates.push(`${stem}.mtl`);

  const objLoader = new OBJLoader();
  const assetPrefix = `/api/asset-file/${encodeURIComponent(asset.id)}/`;
  const dirBase = new URL(dirUrl, window.location.origin);
  for (const mtlRel of mtlCandidates) {
    const cleanMtl = mtlRel.replace(/\\/g, '/').replace(/^\.\//, '');
    const resolved = new URL(encodeRelPath(cleanMtl), dirBase);
    const mtlUrl = resolved.pathname;
    if (!mtlUrl.startsWith(assetPrefix)) continue;
    try {
      const head = await fetch(mtlUrl, { method: 'HEAD' });
      if (!head.ok) continue;
      const mtlDir = mtlUrl.slice(0, mtlUrl.lastIndexOf('/') + 1);
      const mtlLoader = new MTLLoader();
      mtlLoader.setResourcePath(mtlDir);
      mtlLoader.setMaterialOptions({ side: THREE.DoubleSide });
      const materials = await mtlLoader.loadAsync(mtlUrl);
      materials.preload();
      objLoader.setMaterials(materials);
      break;
    } catch {
      // Proceed without MTL when missing or unreadable.
    }
  }
  return objLoader.parse(objText);
}

async function loadAssetObject3D(asset) {
  const url = assetFileUrl(asset.id, asset.primaryRel);
  const fmt = asset.format;

  if (fmt === 'GLB' || fmt === 'GLTF') {
    const loader = new GLTFLoader();
    loader.setDRACOLoader(dracoLoader);
    const gltf = await loader.loadAsync(url);
    return gltf.scene || gltf.scenes?.[0];
  }
  if (fmt === 'OBJ') {
    return await loadObjWithMtl(asset);
  }
  if (fmt === 'DAE') {
    const loader = new ColladaLoader();
    const dae = await loader.loadAsync(url);
    return dae.scene;
  }
  throw new Error(`Unsupported format: ${fmt}`);
}

async function discoverPbrMaps(asset) {
  if (Object.keys(asset.maps).length > 0) return asset.maps;
  let files = state.assetFilesCache.get(asset.id);
  if (!files) {
    try {
      const resp = await fetch(`/api/asset-files/${encodeURIComponent(asset.id)}`);
      if (resp.ok) {
        const data = await resp.json();
        files = Array.isArray(data.files) ? data.files : [];
        state.assetFilesCache.set(asset.id, files);
      }
    } catch {
      files = [];
    }
  }
  const imgFiles = (files || []).filter((f) => /\.(png|jpe?g|webp|exr)$/i.test(f));
  const pick = (re) => {
    const matches = imgFiles.filter((f) => re.test(f));
    const nonExr = matches.find((f) => !/\.exr$/i.test(f));
    return nonExr || matches[0] || '';
  };
  const discovered = {};
  const albedo = pick(/(diff|albedo|base[_-]?color|col(?:or)?)(?:[._-]|$)/i);
  const normal = pick(/(nor(?:mal)?[_-]?gl|nor(?:mal)?|nrm)(?:[._-]|$)/i);
  const roughness = pick(/(rough(?:ness)?|rgh)(?:[._-]|$)/i);
  const displacement = pick(/(disp(?:lacement)?|height|bump)(?:[._-]|$)/i);
  const ao = pick(/(?:^|[/_-])(ao|ambient[_-]?occ|occ)(?:[._-]|$)/i);
  const metalness = pick(/(metal(?:ness|lic)?)(?:[._-]|$)/i);
  if (albedo) discovered.albedo = albedo;
  if (normal) discovered.normal = normal;
  if (roughness) discovered.roughness = roughness;
  if (displacement) discovered.displacement = displacement;
  if (ao) discovered.ao = ao;
  if (metalness) discovered.metalness = metalness;
  asset.maps = discovered;
  return discovered;
}

async function loadTextureAuto(url, isColor = false, maxAniso = 4) {
  const isExr = /\.exr($|\?)/i.test(url);
  const tex = isExr
    ? await new EXRLoader().loadAsync(url)
    : await new THREE.TextureLoader().loadAsync(url);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.anisotropy = maxAniso;
  if (isColor && !isExr) {
    tex.colorSpace = THREE.SRGBColorSpace;
  }
  tex.needsUpdate = true;
  return tex;
}

// ============================================================================
// Reusable Interactive Studio 3D Viewport
// ============================================================================
class StudioViewport {
  constructor(container) {
    this.container = container;
    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      preserveDrawingBuffer: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.02, 200);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.autoRotateSpeed = 1.2;

    this.pmrem = new THREE.PMREMGenerator(this.renderer);
    this.studioEnvRT = this.pmrem.fromScene(new RoomEnvironment(), 0.04);
    this.hdriEnvRT = null;
    this.hdriBgTex = null;

    this.hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.65);
    this.scene.add(this.hemi);

    this.keyLight = new THREE.DirectionalLight(0xfff8ef, 2.35);
    this.keyLight.castShadow = true;
    this.keyLight.shadow.mapSize.set(1024, 1024);
    this.keyLight.shadow.camera.near = 0.5;
    this.keyLight.shadow.camera.far = 30;
    this.keyLight.shadow.camera.left = -4;
    this.keyLight.shadow.camera.right = 4;
    this.keyLight.shadow.camera.top = 4;
    this.keyLight.shadow.camera.bottom = -4;
    this.keyLight.shadow.bias = -0.0005;
    this.scene.add(this.keyLight);

    this.fillLight = new THREE.DirectionalLight(0xcbd5e1, 0.72);
    this.scene.add(this.fillLight);

    this.rimLight = new THREE.DirectionalLight(0x7dd3fc, 1.15);
    this.scene.add(this.rimLight);

    this.floorGroup = new THREE.Group();
    this.grid = new THREE.GridHelper(10, 20, 0x2d3b50, 0x1c2533);
    this.grid.position.y = -0.002;
    this.floorGroup.add(this.grid);
    const shadowPlane = new THREE.Mesh(
      new THREE.PlaneGeometry(16, 16),
      new THREE.ShadowMaterial({ opacity: 0.34 })
    );
    shadowPlane.rotation.x = -Math.PI / 2;
    shadowPlane.receiveShadow = true;
    this.floorGroup.add(shadowPlane);
    this.scene.add(this.floorGroup);

    this.contentGroup = new THREE.Group();
    this.scene.add(this.contentGroup);

    this.defaultCamPos = new THREE.Vector3(3.6, 2.5, 4.2);
    this.defaultTarget = new THREE.Vector3(0, 0.8, 0);
    this.lightMode = 'studio';
    this.wireframe = false;
    this.pbrMesh = null;
    this.pbrMaterial = null;
    this.pbrShape = 'sphere';
    this.running = false;
    this.rafId = 0;

    this.applyLighting('studio');
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(this.container);
  }

  start() {
    if (this.running) return;
    this.running = true;
    this.resize();
    const tick = () => {
      if (!this.running) return;
      this.rafId = requestAnimationFrame(tick);
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
    };
    tick();
  }

  stop() {
    this.running = false;
    if (this.rafId) cancelAnimationFrame(this.rafId);
    this.rafId = 0;
  }

  resize() {
    const w = Math.max(1, this.container.clientWidth);
    const h = Math.max(1, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h, false);
  }

  clearContent() {
    while (this.contentGroup.children.length > 0) {
      const child = this.contentGroup.children.pop();
      disposeObject3D(child);
    }
    this.pbrMesh = null;
    this.pbrMaterial = null;
    if (this.hdriEnvRT) {
      this.hdriEnvRT.dispose();
      this.hdriEnvRT = null;
    }
    if (this.hdriBgTex) {
      this.hdriBgTex.dispose();
      this.hdriBgTex = null;
    }
    this.scene.environment = this.studioEnvRT.texture;
    this.controls.autoRotate = false;
    this.wireframe = false;
  }

  applyLighting(mode) {
    const p = LIGHTING_PRESETS[mode] || LIGHTING_PRESETS.studio;
    this.lightMode = mode;
    if (!this.hdriBgTex) {
      this.scene.background = new THREE.Color(p.bg);
      this.scene.environment = this.studioEnvRT.texture;
      this.scene.environmentIntensity = p.envInt;
    }
    this.hemi.color.setHex(p.hemiSky);
    this.hemi.groundColor.setHex(p.hemiGround);
    this.hemi.intensity = p.hemiInt;
    this.keyLight.color.setHex(p.keyCol);
    this.keyLight.intensity = p.keyInt;
    this.keyLight.position.set(...p.keyPos);
    this.fillLight.color.setHex(p.fillCol);
    this.fillLight.intensity = p.fillInt;
    this.fillLight.position.set(...p.fillPos);
    this.rimLight.color.setHex(p.rimCol);
    this.rimLight.intensity = p.rimInt;
    this.rimLight.position.set(...p.rimPos);
    this.renderer.toneMappingExposure = p.exposure;
  }

  frameSphere(sphere, box) {
    const r = Math.max(sphere.radius, 0.35);
    const fovRad = THREE.MathUtils.degToRad(this.camera.fov);
    const dist = (r / Math.sin(fovRad / 2)) * 1.18;
    const hCenter = box ? (box.min.y + box.max.y) * 0.48 : sphere.center.y;
    this.defaultTarget.set(0, hCenter, 0);
    this.defaultCamPos.set(dist * 0.64, hCenter + dist * 0.42, dist * 0.72);
    this.resetCamera();
  }

  resetCamera() {
    this.camera.position.copy(this.defaultCamPos);
    this.controls.target.copy(this.defaultTarget);
    this.controls.minDistance = 0.25;
    this.controls.maxDistance = 40;
    this.controls.update();
  }

  setWireframe(enabled) {
    this.wireframe = enabled;
    this.contentGroup.traverse((obj) => {
      if (!obj.isMesh || !obj.material) return;
      const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
      for (const m of mats) {
        if ('wireframe' in m) m.wireframe = enabled;
      }
    });
  }

  async showModel3D(asset) {
    this.clearContent();
    this.floorGroup.visible = true;
    this.applyLighting(this.lightMode);
    const rawRoot = await loadAssetObject3D(asset);
    const maxAniso = this.renderer.capabilities.getMaxAnisotropy();
    const info = normalizeAndMeasureModel(rawRoot, maxAniso);
    this.contentGroup.add(info.pivot);
    this.frameSphere(info.boundingSphere, info.boundingBox);
    return info;
  }

  async showPbrMaterial(asset, maps) {
    this.clearContent();
    this.floorGroup.visible = false;
    this.applyLighting(this.lightMode);
    const maxAniso = this.renderer.capabilities.getMaxAnisotropy();

    const matOpts = {
      color: 0xffffff,
      roughness: maps.roughness || maps.orm ? 1.0 : 0.65,
      metalness: maps.metalness || maps.orm ? 1.0 : 0.04,
    };

    const loadEntries = [
      ['map', maps.albedo, true],
      ['normalMap', maps.normal, false],
      ['roughnessMap', maps.roughness, false],
      ['displacementMap', maps.displacement, false],
      ['aoMap', maps.ao, false],
      ['metalnessMap', maps.metalness, false],
      ['orm', maps.orm, false],
    ].filter(([, rel]) => Boolean(rel));

    const results = await Promise.allSettled(
      loadEntries.map(async ([prop, rel, isColor]) => {
        const tex = await loadTextureAuto(assetFileUrl(asset.id, rel), isColor, maxAniso);
        tex.repeat.set(2, 2);
        return [prop, tex];
      })
    );

    let ormTex = null;
    for (const res of results) {
      if (res.status !== 'fulfilled') continue;
      const [prop, tex] = res.value;
      if (prop === 'orm') {
        ormTex = tex;
        continue;
      }
      matOpts[prop] = tex;
      if (prop === 'displacementMap') {
        matOpts.displacementScale = 0.07;
        matOpts.displacementBias = -0.035;
      }
      if (prop === 'aoMap') {
        tex.channel = 0;
      }
    }
    if (ormTex) {
      ormTex.channel = 0;
      if (!matOpts.aoMap) matOpts.aoMap = ormTex;
      if (!matOpts.roughnessMap) matOpts.roughnessMap = ormTex;
      if (!matOpts.metalnessMap) matOpts.metalnessMap = ormTex;
    }

    this.pbrMaterial = new THREE.MeshStandardMaterial(matOpts);
    this.pbrShape = 'sphere';
    this._buildPbrMesh('sphere');
    this.defaultTarget.set(0, 0, 0);
    this.defaultCamPos.set(0, 0.35, 4.1);
    this.resetCamera();
    this.controls.autoRotate = true;
  }

  _buildPbrMesh(shape) {
    if (this.pbrMesh) {
      this.contentGroup.remove(this.pbrMesh);
      this.pbrMesh.geometry.dispose();
    }
    const geo =
      shape === 'cube'
        ? new THREE.BoxGeometry(2.0, 2.0, 2.0, 64, 64, 64)
        : new THREE.SphereGeometry(1.38, 96, 96);

    const rep = shape === 'cube' ? 1 : 2;
    for (const key of ['map', 'normalMap', 'roughnessMap', 'displacementMap', 'aoMap', 'metalnessMap']) {
      if (this.pbrMaterial?.[key]) {
        this.pbrMaterial[key].repeat.set(rep, rep);
        this.pbrMaterial[key].needsUpdate = true;
      }
    }
    this.pbrMesh = new THREE.Mesh(geo, this.pbrMaterial);
    this.contentGroup.add(this.pbrMesh);
    this.pbrShape = shape;
  }

  setPbrShape(shape) {
    if (!this.pbrMaterial) return;
    this._buildPbrMesh(shape);
  }

  async showHdri(asset) {
    this.clearContent();
    this.floorGroup.visible = false;

    const url = assetFileUrl(asset.id, asset.primaryRel);
    const fmt = asset.format;
    let tex = null;
    if (fmt === 'EXR') {
      tex = await new EXRLoader().loadAsync(url);
    } else if (fmt === 'HDR') {
      tex = await new RGBELoader().loadAsync(url);
    } else {
      tex = await new THREE.TextureLoader().loadAsync(url);
      tex.colorSpace = THREE.SRGBColorSpace;
    }

    tex.mapping = THREE.EquirectangularReflectionMapping;
    this.hdriBgTex = tex;
    this.hdriEnvRT = this.pmrem.fromEquirectangular(tex);
    this.scene.background = tex;
    this.scene.environment = this.hdriEnvRT.texture;
    this.scene.environmentIntensity = 1.0;
    this.renderer.toneMappingExposure = 1.0;

    // Chrome + Satin + Matte calibration spheres for reflection & lighting inspection.
    const sphereGeo = new THREE.SphereGeometry(0.68, 64, 64);
    const chrome = new THREE.Mesh(
      sphereGeo,
      new THREE.MeshStandardMaterial({ color: 0xffffff, metalness: 1.0, roughness: 0.04 })
    );
    chrome.position.set(-1.55, 0, 0);

    const satin = new THREE.Mesh(
      sphereGeo.clone(),
      new THREE.MeshStandardMaterial({ color: 0xdbe4f0, metalness: 0.55, roughness: 0.34 })
    );
    satin.position.set(0, 0, 0);

    const matte = new THREE.Mesh(
      sphereGeo.clone(),
      new THREE.MeshStandardMaterial({ color: 0xd8d6d2, metalness: 0.0, roughness: 0.9 })
    );
    matte.position.set(1.55, 0, 0);

    this.contentGroup.add(chrome, satin, matte);
    this.defaultTarget.set(0, 0, 0);
    this.defaultCamPos.set(0, 0.55, 5.2);
    this.resetCamera();
    this.controls.autoRotate = true;
    this.controls.autoRotateSpeed = 0.7;
  }

  captureJpeg() {
    this.renderer.render(this.scene, this.camera);
    return this.renderer.domElement.toDataURL('image/jpeg', 0.88);
  }

  renderHdriEquirectDataUrl() {
    if (!this.hdriBgTex) return '';
    const prevSize = new THREE.Vector2();
    this.renderer.getSize(prevSize);
    const prevPR = this.renderer.getPixelRatio();

    const panoScene = new THREE.Scene();
    const panoCam = new THREE.OrthographicCamera(-1, 1, 0.5, -0.5, 0.1, 10);
    panoCam.position.z = 1;
    const mat = new THREE.MeshBasicMaterial({ map: this.hdriBgTex, toneMapped: true });
    const geo = new THREE.PlaneGeometry(2, 1);
    panoScene.add(new THREE.Mesh(geo, mat));

    this.renderer.setPixelRatio(1);
    this.renderer.setSize(1024, 512, false);
    this.renderer.render(panoScene, panoCam);
    const dataUrl = this.renderer.domElement.toDataURL('image/jpeg', 0.9);

    geo.dispose();
    mat.dispose();
    this.renderer.setPixelRatio(prevPR);
    this.renderer.setSize(prevSize.x, prevSize.y, false);
    this.renderer.render(this.scene, this.camera);
    return dataUrl;
  }
}

let viewport = null;
function ensureViewport() {
  if (!viewport) {
    viewport = new StudioViewport(el.stageCanvasWrap);
  }
  return viewport;
}

// ============================================================================
// Offscreen Batch 3D Thumbnail Renderer
// ============================================================================
async function renderBatchThumbnails() {
  if (state.batchRunning) return;
  const targets = state.assets.filter((a) => isPreviewableModel(a) && !a.thumbnail);
  if (targets.length === 0) {
    showToast('无缺失项');
    return;
  }

  state.batchRunning = true;
  state.batchCancelled = false;
  el.batchBar.classList.remove('hidden');
  el.batchFill.style.width = '0%';
  el.batchCount.textContent = `0 / ${targets.length}`;
  el.btnBatchThumb.classList.add('loading');

  const offRenderer = new THREE.WebGLRenderer({
    antialias: true,
    preserveDrawingBuffer: true,
    powerPreference: 'high-performance',
  });
  offRenderer.setSize(512, 384, false);
  offRenderer.setPixelRatio(1);
  offRenderer.outputColorSpace = THREE.SRGBColorSpace;
  offRenderer.toneMapping = THREE.ACESFilmicToneMapping;
  offRenderer.toneMappingExposure = 1.08;

  const offScene = new THREE.Scene();
  offScene.background = new THREE.Color(0x131924);
  const pmrem = new THREE.PMREMGenerator(offRenderer);
  const envRT = pmrem.fromScene(new RoomEnvironment(), 0.04);
  offScene.environment = envRT.texture;
  offScene.environmentIntensity = 0.88;

  const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.75);
  const key = new THREE.DirectionalLight(0xfff8ef, 2.4);
  key.position.set(5.5, 8.2, 6.0);
  const rim = new THREE.DirectionalLight(0x7dd3fc, 1.1);
  rim.position.set(-4.0, 5.0, -6.0);
  offScene.add(hemi, key, rim);

  const offCam = new THREE.PerspectiveCamera(38, 512 / 384, 0.02, 120);
  const maxAniso = offRenderer.capabilities.getMaxAnisotropy();

  let done = 0;
  let saved = 0;

  try {
    for (const asset of targets) {
      if (state.batchCancelled) break;
      el.batchLabel.textContent = asset.name;
      el.batchCount.textContent = `${done} / ${targets.length}`;

      let pivot = null;
      try {
        const rawRoot = await Promise.race([
          loadAssetObject3D(asset),
          new Promise((_, reject) => setTimeout(() => reject(new Error('timeout')), 22000)),
        ]);
        const info = normalizeAndMeasureModel(rawRoot, maxAniso);
        pivot = info.pivot;
        offScene.add(pivot);

        const r = Math.max(info.boundingSphere.radius, 0.35);
        const dist = (r / Math.sin(THREE.MathUtils.degToRad(offCam.fov) / 2)) * 1.15;
        const hCenter = (info.boundingBox.min.y + info.boundingBox.max.y) * 0.48;
        offCam.position.set(dist * 0.66, hCenter + dist * 0.42, dist * 0.72);
        offCam.lookAt(0, hCenter, 0);
        offRenderer.render(offScene, offCam);

        const dataUrl = offRenderer.domElement.toDataURL('image/jpeg', 0.86);
        const res = await saveThumbnailApi(asset.id, dataUrl);
        if (res && res.ok) {
          asset.thumbnail = res.thumbnail || res.filename;
          state.thumbBust.set(asset.id, Date.now());
          patchVisibleThumb(asset);
          saved += 1;
        }
      } catch {
        // Skip broken models and continue the batch cleanly.
      } finally {
        if (pivot) {
          offScene.remove(pivot);
          disposeObject3D(pivot);
        }
      }

      done += 1;
      el.batchCount.textContent = `${done} / ${targets.length}`;
      el.batchFill.style.width = `${Math.round((done / targets.length) * 100)}%`;
      await new Promise((r) => setTimeout(r, 16));
    }
  } finally {
    envRT.dispose();
    pmrem.dispose();
    offRenderer.dispose();
    state.batchRunning = false;
    el.btnBatchThumb.classList.remove('loading');
    el.batchBar.classList.add('hidden');
    if (state.batchCancelled) {
      showToast(`已停止，完成 ${saved} 项`);
    } else {
      showToast(`已渲染 ${saved} 项`);
    }
  }
}

async function saveThumbnailApi(assetId, dataUrl) {
  const resp = await fetch(`/api/thumb/${encodeURIComponent(assetId)}`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ data_url: dataUrl }),
  });
  if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
  return await resp.json();
}

function patchVisibleThumb(asset) {
  const url = thumbUrlFor(asset);
  if (!url) return;
  const nodes = el.galleryContainer.querySelectorAll(`[data-asset-id="${CSS.escape(asset.id)}"]`);
  for (const node of nodes) {
    const media = node.querySelector('.card-media, .row-thumb');
    if (!media) continue;
    const existing = media.querySelector('img');
    if (existing) {
      existing.src = url;
    } else {
      const placeholder = media.querySelector('.card-placeholder, svg');
      if (placeholder) placeholder.remove();
      const img = document.createElement('img');
      img.src = url;
      img.alt = asset.name;
      img.loading = 'lazy';
      media.prepend(img);
    }
  }
}

// ============================================================================
// Sidebar, Filtering, Sorting & Paginated Gallery
// ============================================================================
function renderBiomeFilter() {
  el.biomeFilter.innerHTML = BIOMES.map(
    (b) =>
      `<button class="biome-chip${state.biome === b.code ? ' active' : ''}" data-biome="${b.code}" type="button">` +
      `<span class="biome-code">${b.code}</span><span class="biome-label">${b.name}</span></button>`
  ).join('');
}

function renderSidebarStats() {
  const totalCount = state.assets.length;
  const totalBytes = state.assets.reduce((acc, a) => acc + a.sizeBytes, 0);
  el.statTotalCount.textContent = String(totalCount);
  el.statTotalSize.textContent = formatSize(totalBytes);

  const countByCat = new Map();
  const bytesByCat = new Map();
  for (const a of state.assets) {
    countByCat.set(a.category, (countByCat.get(a.category) || 0) + 1);
    bytesByCat.set(a.category, (bytesByCat.get(a.category) || 0) + a.sizeBytes);
  }

  el.categoryList.innerHTML = CATEGORIES.map((cat) => {
    const cnt = cat.id === 'all' ? totalCount : countByCat.get(cat.id) || 0;
    const bytes = cat.id === 'all' ? totalBytes : bytesByCat.get(cat.id) || 0;
    const active = state.category === cat.id ? ' active' : '';
    return (
      `<button class="cat-item${active}" data-cat="${cat.id}" type="button">` +
      `${svgIcon(cat.icon)}` +
      `<span class="cat-name">${cat.label}</span>` +
      `<span class="cat-meta"><span class="cat-count">${cnt}</span><span class="cat-size">${formatMbShort(bytes)}</span></span>` +
      `</button>`
    );
  }).join('');
}

function updateFilterIndicators() {
  const hasFilter =
    state.category !== 'all' ||
    state.source !== 'all' ||
    Boolean(state.license) ||
    Boolean(state.biome) ||
    Boolean(state.search.trim());
  el.btnResetFilters.classList.toggle('hidden', !hasFilter);

  const tags = [];
  if (state.category !== 'all') tags.push(CATEGORY_LABELS[state.category] || state.category);
  if (state.source === 'external_new') tags.push('新入库');
  else if (state.source === 'local_existing') tags.push('本地已有');
  else if (state.source === 'unused') tags.push('待启用');
  if (state.license) tags.push(state.license);
  if (state.biome) tags.push(BIOME_MAP[state.biome] || state.biome);
  if (state.search.trim()) tags.push(`“${state.search.trim()}”`);

  el.activeTags.innerHTML = tags.map((t) => `<span class="active-tag">${escapeHtml(t)}</span>`).join('');
}

function applyFiltersAndRender() {
  const q = state.search.trim().toLowerCase();
  const list = state.assets.filter((a) => {
    if (state.category !== 'all' && a.category !== state.category) return false;
    if (state.source === 'external_new' && a.sourceStatus !== 'external_new') return false;
    if (state.source === 'local_existing' && a.sourceStatus !== 'local_existing') return false;
    if (state.source === 'unused' && a.usedInV8) return false;
    if (state.license && a.licenseGroup !== state.license) return false;
    if (state.biome && !a.biomes.includes(state.biome)) return false;
    if (q && !a.searchHaystack.includes(q)) return false;
    return true;
  });

  if (state.sort === 'size_desc') {
    list.sort((a, b) => b.sizeBytes - a.sizeBytes || a.name.localeCompare(b.name));
  } else if (state.sort === 'name') {
    list.sort((a, b) => a.name.localeCompare(b.name, 'zh-CN'));
  } else if (state.sort === 'new_first') {
    list.sort((a, b) => {
      const an = a.sourceStatus === 'external_new' ? 0 : 1;
      const bn = b.sourceStatus === 'external_new' ? 0 : 1;
      return an - bn || a.name.localeCompare(b.name, 'zh-CN');
    });
  } else {
    list.sort((a, b) => {
      const ca = CATEGORY_ORDER[a.category] ?? 99;
      const cb = CATEGORY_ORDER[b.category] ?? 99;
      return ca - cb || a.name.localeCompare(b.name, 'zh-CN');
    });
  }

  state.filtered = list;
  state.renderedCount = 0;

  const filteredBytes = list.reduce((acc, a) => acc + a.sizeBytes, 0);
  el.resultCount.textContent = `${list.length} 项`;
  el.resultSize.textContent = formatSize(filteredBytes);
  updateFilterIndicators();

  el.galleryContainer.innerHTML = '';
  el.galleryContainer.classList.toggle('list-mode', state.view === 'list');
  el.galleryScroll.scrollTop = 0;

  if (list.length === 0) {
    el.emptyTitle.textContent = state.assets.length === 0 ? '暂无资产数据' : '无匹配资产';
    el.emptyState.classList.remove('hidden');
  } else {
    el.emptyState.classList.add('hidden');
    appendGalleryPage();
  }
}

function placeholderIconFor(asset) {
  if (asset.kind === 'pbr_material') return 'material';
  if (asset.kind === 'hdri') return 'sky';
  if (asset.kind === 'vdb_volume') return 'flame';
  return 'box';
}

function createCardElement(asset) {
  const thumb = thumbUrlFor(asset);
  const card = document.createElement('article');
  card.className = 'asset-card';
  card.dataset.assetId = asset.id;

  const mediaHtml = thumb
    ? `<img src="${escapeHtml(thumb)}" alt="${escapeHtml(asset.name)}" loading="lazy" />`
    : `<div class="card-placeholder">${svgIcon(placeholderIconFor(asset), '')}<span>${escapeHtml(asset.format)}</span></div>`;

  const statusHtml =
    (asset.sourceStatus === 'external_new' ? '<span class="new-badge">新</span>' : '') +
    (asset.usedInV8 ? '<span class="active-dot" title="已启用"></span>' : '');

  const biomeHtml = asset.biomes
    .slice(0, 2)
    .map((b) => `<span class="mini-pill">${escapeHtml(b)}</span>`)
    .join('');

  card.innerHTML =
    `<div class="card-media">` +
    mediaHtml +
    `<div class="card-top-left"><span class="fmt-pill">${escapeHtml(asset.format)}</span></div>` +
    `<div class="card-top-right">${statusHtml}</div>` +
    `</div>` +
    `<div class="card-body">` +
    `<div class="card-title" title="${escapeHtml(asset.name)}">${escapeHtml(asset.name)}</div>` +
    `<div class="card-meta">` +
    `<div class="card-pills"><span class="mini-pill lic">${escapeHtml(asset.licenseGroup)}</span>${biomeHtml}</div>` +
    `<span>${formatSize(asset.sizeBytes)}</span>` +
    `</div>` +
    `</div>`;

  card.addEventListener('click', () => openInspector(asset.id));
  return card;
}

function createRowElement(asset) {
  const thumb = thumbUrlFor(asset);
  const row = document.createElement('article');
  row.className = 'asset-row';
  row.dataset.assetId = asset.id;

  const thumbHtml = thumb
    ? `<img src="${escapeHtml(thumb)}" alt="${escapeHtml(asset.name)}" loading="lazy" />`
    : svgIcon(placeholderIconFor(asset), '');

  const biomesHtml = asset.biomes
    .slice(0, 3)
    .map((b) => `<span class="mini-pill">${escapeHtml(b)}</span>`)
    .join('');

  const statusHtml =
    (asset.sourceStatus === 'external_new' ? '<span class="new-badge">新</span>' : '') +
    (asset.usedInV8 ? '<span class="active-dot" title="已启用"></span>' : '');

  row.innerHTML =
    `<div class="row-thumb">${thumbHtml}</div>` +
    `<div class="row-name-wrap">` +
    `<div class="row-name" title="${escapeHtml(asset.name)}">${escapeHtml(asset.name)}</div>` +
    `<div class="row-path" title="${escapeHtml(asset.repoPath)}">${escapeHtml(asset.repoPath)}</div>` +
    `</div>` +
    `<div class="row-cat">${escapeHtml(CATEGORY_LABELS[asset.category] || asset.category)}</div>` +
    `<div><span class="fmt-pill">${escapeHtml(asset.format)}</span></div>` +
    `<div class="row-size">${formatSize(asset.sizeBytes)}</div>` +
    `<div class="row-lic"><span class="mini-pill lic">${escapeHtml(asset.licenseGroup)}</span></div>` +
    `<div class="row-biomes">${biomesHtml}</div>` +
    `<div class="row-status">${statusHtml}</div>`;

  row.addEventListener('click', () => openInspector(asset.id));
  return row;
}

function appendGalleryPage() {
  if (state.renderedCount >= state.filtered.length) return;
  const end = Math.min(state.renderedCount + PAGE_SIZE, state.filtered.length);
  const frag = document.createDocumentFragment();
  for (let i = state.renderedCount; i < end; i++) {
    const asset = state.filtered[i];
    frag.appendChild(state.view === 'list' ? createRowElement(asset) : createCardElement(asset));
  }
  el.galleryContainer.appendChild(frag);
  state.renderedCount = end;
}

// ============================================================================
// Inspector Modal
// ============================================================================
let inspLoadToken = 0;

function resetStageUI() {
  el.stageCanvasWrap.classList.add('hidden');
  el.stageImageWrap.classList.add('hidden');
  el.stageMetaWrap.classList.add('hidden');
  el.stageLoader.classList.add('hidden');
  el.stageTelemetry.classList.add('hidden');
  el.stageDock.classList.add('hidden');
  el.dockLighting.classList.add('hidden');
  el.dockSep1.classList.add('hidden');
  el.dockModelTools.classList.add('hidden');
  el.dockPbrTools.classList.add('hidden');
  el.dockHdriTools.classList.add('hidden');
  el.dockSep2.classList.add('hidden');
  el.btnCaptureThumb.classList.add('hidden');
  el.channelStrip.classList.add('hidden');
  el.channelStrip.innerHTML = '';
  el.btnWireframe.classList.remove('active');
}

function populateMetadata(asset) {
  el.inspTitle.textContent = asset.name;
  el.inspBadges.innerHTML =
    `<span class="status-pill">${escapeHtml(asset.format)}</span>` +
    (asset.sourceStatus === 'external_new' ? '<span class="status-pill new">新入库</span>' : '') +
    (asset.usedInV8 ? '<span class="status-pill used">已启用</span>' : '');

  const specs = [
    ['分类', escapeHtml(CATEGORY_LABELS[asset.category] || asset.category)],
    ['体积', escapeHtml(formatSize(asset.sizeBytes))],
    ['协议', escapeHtml(asset.licenseRaw)],
  ];
  if (asset.stats?.resolution) specs.push(['分辨率', escapeHtml(asset.stats.resolution)]);
  if (asset.stats?.triangles) specs.push(['三角面', escapeHtml(formatTris(asset.stats.triangles))]);
  if (asset.author) specs.push(['作者', escapeHtml(asset.author)]);
  if (/^https?:\/\//i.test(asset.sourceUrl)) {
    const safeUrl = escapeHtml(asset.sourceUrl);
    const host = asset.sourceUrl.replace(/^https?:\/\//i, '').split('/')[0];
    specs.push(['来源', `<a href="${safeUrl}" target="_blank" rel="noopener noreferrer">${escapeHtml(host)}</a>`]);
  }
  el.inspSpecs.innerHTML = specs.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');

  if (asset.biomes.length > 0) {
    el.inspBiomesGroup.classList.remove('hidden');
    el.inspBiomes.innerHTML = asset.biomes
      .map((code) => `<span class="meta-pill biome">${escapeHtml(BIOME_MAP[code] || code)}</span>`)
      .join('');
  } else {
    el.inspBiomesGroup.classList.add('hidden');
  }

  if (asset.tags.length > 0) {
    el.inspTagsGroup.classList.remove('hidden');
    el.inspTags.innerHTML = asset.tags
      .map((t) => `<span class="meta-pill">${escapeHtml(t)}</span>`)
      .join('');
  } else {
    el.inspTagsGroup.classList.add('hidden');
  }

  el.inspPath.textContent = asset.repoPath || asset.rootDir || asset.id;
}

function renderPbrChannelStrip(asset, maps) {
  const cards = [];
  for (const ch of CHANNEL_DEFS) {
    const rel = maps[ch.key];
    if (!rel) continue;
    const isExr = /\.exr$/i.test(rel);
    const url = assetFileUrl(asset.id, rel);
    const fileName = rel.split('/').pop() || rel;
    cards.push(
      `<button class="channel-card" data-ch-label="${escapeHtml(ch.label)}" data-ch-url="${escapeHtml(url)}" data-ch-exr="${isExr ? '1' : '0'}" type="button">` +
        (isExr
          ? `<div class="channel-thumb" style="display:flex;align-items:center;justify-content:center;font-size:10px;color:#9aa7b8;">EXR</div>`
          : `<img class="channel-thumb" src="${escapeHtml(url)}" alt="${escapeHtml(ch.label)}" loading="lazy" />`) +
        `<div class="channel-info"><span class="channel-name">${ch.label}</span><span class="channel-file">${escapeHtml(fileName)}</span></div>` +
        `</button>`
    );
  }
  if (cards.length === 0) return;
  el.channelStrip.innerHTML = cards.join('');
  el.channelStrip.classList.remove('hidden');
  el.channelStrip.querySelectorAll('.channel-card').forEach((btn) => {
    btn.addEventListener('click', () => {
      if (btn.dataset.chExr === '1') {
        showToast('请在目录中查看原图');
        return;
      }
      el.lightboxTitle.textContent = `${asset.name} · ${btn.dataset.chLabel}`;
      el.lightboxImage.src = btn.dataset.chUrl;
      el.channelLightbox.classList.remove('hidden');
    });
  });
}

function renderNon3DStage(asset) {
  el.stageMetaWrap.classList.remove('hidden');
  const thumb = thumbUrlFor(asset);
  if (thumb) {
    el.stageMetaWrap.innerHTML =
      `<img src="${escapeHtml(thumb)}" alt="${escapeHtml(asset.name)}" style="max-width:78%;max-height:66%;border-radius:10px;border:1px solid var(--border);object-fit:contain;" />` +
      `<div class="meta-emblem-size">${escapeHtml(asset.format)} · ${escapeHtml(formatSize(asset.sizeBytes))}</div>`;
  } else {
    el.stageMetaWrap.innerHTML =
      `<div class="meta-emblem">${svgIcon(placeholderIconFor(asset), '')}</div>` +
      `<div class="meta-emblem-fmt">${escapeHtml(asset.format)}</div>` +
      `<div class="meta-emblem-size">${escapeHtml(formatSize(asset.sizeBytes))}</div>`;
  }
}

async function openInspector(assetId) {
  const asset = state.assets.find((a) => a.id === assetId);
  if (!asset) return;

  state.activeAssetId = asset.id;
  const token = ++inspLoadToken;
  el.inspectorModal.classList.remove('hidden');
  resetStageUI();
  populateMetadata(asset);

  const idx = state.filtered.findIndex((a) => a.id === asset.id);
  el.btnPrevAsset.disabled = idx <= 0;
  el.btnNextAsset.disabled = idx < 0 || idx >= state.filtered.length - 1;

  if (isPreviewableModel(asset)) {
    el.stageCanvasWrap.classList.remove('hidden');
    el.stageLoader.classList.remove('hidden');
    el.stageLoaderText.textContent = '加载模型';
    const vp = ensureViewport();
    vp.start();
    try {
      const info = await vp.showModel3D(asset);
      if (token !== inspLoadToken) return;
      el.stageLoader.classList.add('hidden');
      el.stageTelemetry.textContent = `${formatDims(info.rawSize)} · ${formatTris(info.triangles)}`;
      el.stageTelemetry.classList.remove('hidden');
      el.stageDock.classList.remove('hidden');
      el.dockLighting.classList.remove('hidden');
      el.dockSep1.classList.remove('hidden');
      el.dockModelTools.classList.remove('hidden');
      el.dockSep2.classList.remove('hidden');
      el.btnCaptureThumb.classList.remove('hidden');
    } catch {
      if (token !== inspLoadToken) return;
      el.stageLoader.classList.add('hidden');
      el.stageCanvasWrap.classList.add('hidden');
      renderNon3DStage(asset);
      showToast('模型加载失败', true);
    }
    return;
  }

  if (asset.kind === 'pbr_material') {
    el.stageCanvasWrap.classList.remove('hidden');
    el.stageLoader.classList.remove('hidden');
    el.stageLoaderText.textContent = '加载材质';
    const maps = await discoverPbrMaps(asset);
    if (token !== inspLoadToken) return;

    renderPbrChannelStrip(asset, maps);
    if (Object.keys(maps).length === 0) {
      el.stageLoader.classList.add('hidden');
      el.stageCanvasWrap.classList.add('hidden');
      renderNon3DStage(asset);
      return;
    }

    const vp = ensureViewport();
    vp.start();
    try {
      await vp.showPbrMaterial(asset, maps);
      if (token !== inspLoadToken) return;
      el.stageLoader.classList.add('hidden');
      el.stageDock.classList.remove('hidden');
      el.dockLighting.classList.remove('hidden');
      el.dockSep1.classList.remove('hidden');
      el.dockPbrTools.classList.remove('hidden');
      el.dockSep2.classList.remove('hidden');
      el.btnCaptureThumb.classList.remove('hidden');
      el.dockPbrTools.querySelectorAll('[data-shape]').forEach((b) => {
        b.classList.toggle('active', b.dataset.shape === 'sphere');
      });
    } catch {
      if (token !== inspLoadToken) return;
      el.stageLoader.classList.add('hidden');
      el.stageCanvasWrap.classList.add('hidden');
      renderNon3DStage(asset);
      showToast('材质加载失败', true);
    }
    return;
  }

  if (asset.kind === 'hdri') {
    const thumb = thumbUrlFor(asset);
    const hasPrimary = Boolean(asset.primaryRel);
    if (thumb) {
      el.stageImage.src = thumb;
    }
    if (!hasPrimary) {
      renderNon3DStage(asset);
      return;
    }

    el.stageCanvasWrap.classList.remove('hidden');
    el.stageLoader.classList.remove('hidden');
    el.stageLoaderText.textContent = '加载天空';
    const vp = ensureViewport();
    vp.start();
    try {
      await vp.showHdri(asset);
      if (token !== inspLoadToken) return;
      el.stageLoader.classList.add('hidden');
      el.stageDock.classList.remove('hidden');
      el.dockHdriTools.classList.remove('hidden');
      el.dockSep2.classList.remove('hidden');
      el.btnCaptureThumb.classList.remove('hidden');
      el.dockHdriTools.querySelectorAll('[data-hdri]').forEach((b) => {
        b.classList.toggle('active', b.dataset.hdri === 'sphere');
      });
    } catch {
      if (token !== inspLoadToken) return;
      el.stageLoader.classList.add('hidden');
      el.stageCanvasWrap.classList.add('hidden');
      if (thumb) {
        el.stageImageWrap.classList.remove('hidden');
      } else {
        renderNon3DStage(asset);
      }
    }
    return;
  }

  renderNon3DStage(asset);
}

function closeInspector() {
  inspLoadToken += 1;
  state.activeAssetId = null;
  el.inspectorModal.classList.add('hidden');
  if (viewport) {
    viewport.stop();
    viewport.clearContent();
  }
}

function stepInspector(delta) {
  if (!state.activeAssetId) return;
  const idx = state.filtered.findIndex((a) => a.id === state.activeAssetId);
  if (idx < 0) return;
  const next = state.filtered[idx + delta];
  if (next) openInspector(next.id);
}

// ============================================================================
// Data Loading & Actions
// ============================================================================
function applyCatalogData(data) {
  const rawAssets = Array.isArray(data?.assets) ? data.assets : [];
  state.assets = rawAssets.map((a, idx) => normalizeAsset(a, idx));
  renderSidebarStats();
  renderBiomeFilter();
  applyFiltersAndRender();
}

async function fetchCatalog() {
  try {
    const resp = await fetch('/api/catalog', { cache: 'no-store' });
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const data = await resp.json();
    applyCatalogData(data);
  } catch {
    showToast('目录读取失败', true);
  }
}

async function triggerReindex() {
  if (el.btnReindex.classList.contains('loading')) return;
  el.btnReindex.classList.add('loading');
  try {
    const resp = await fetch('/api/reindex', { method: 'POST' });
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const data = await resp.json();
    state.assetFilesCache.clear();
    applyCatalogData(data);
    showToast('索引已更新');
  } catch {
    showToast('索引刷新失败', true);
  } finally {
    el.btnReindex.classList.remove('loading');
  }
}

// ============================================================================
// Event Wiring
// ============================================================================
function bindEvents() {
  el.categoryList.addEventListener('click', (e) => {
    const btn = e.target.closest('.cat-item');
    if (!btn) return;
    state.category = btn.dataset.cat;
    renderSidebarStats();
    applyFiltersAndRender();
  });

  el.sourceFilter.addEventListener('click', (e) => {
    const btn = e.target.closest('.filter-chip');
    if (!btn) return;
    state.source = btn.dataset.source;
    el.sourceFilter.querySelectorAll('.filter-chip').forEach((c) => c.classList.toggle('active', c === btn));
    applyFiltersAndRender();
  });

  el.licenseFilter.addEventListener('click', (e) => {
    const btn = e.target.closest('.filter-chip');
    if (!btn) return;
    const lic = btn.dataset.license;
    state.license = state.license === lic ? '' : lic;
    el.licenseFilter
      .querySelectorAll('.filter-chip')
      .forEach((c) => c.classList.toggle('active', c.dataset.license === state.license));
    applyFiltersAndRender();
  });

  el.biomeFilter.addEventListener('click', (e) => {
    const btn = e.target.closest('.biome-chip');
    if (!btn) return;
    const code = btn.dataset.biome;
    state.biome = state.biome === code ? '' : code;
    renderBiomeFilter();
    applyFiltersAndRender();
  });

  el.btnResetFilters.addEventListener('click', () => {
    state.category = 'all';
    state.source = 'all';
    state.license = '';
    state.biome = '';
    state.search = '';
    el.searchInput.value = '';
    el.btnClearSearch.classList.add('hidden');
    el.sourceFilter.querySelectorAll('.filter-chip').forEach((c) => c.classList.toggle('active', c.dataset.source === 'all'));
    el.licenseFilter.querySelectorAll('.filter-chip').forEach((c) => c.classList.remove('active'));
    renderSidebarStats();
    renderBiomeFilter();
    applyFiltersAndRender();
  });

  let searchTimer = null;
  el.searchInput.addEventListener('input', () => {
    const val = el.searchInput.value;
    el.btnClearSearch.classList.toggle('hidden', !val);
    clearTimeout(searchTimer);
    searchTimer = setTimeout(() => {
      state.search = val;
      applyFiltersAndRender();
    }, 100);
  });

  el.btnClearSearch.addEventListener('click', () => {
    el.searchInput.value = '';
    el.btnClearSearch.classList.add('hidden');
    state.search = '';
    applyFiltersAndRender();
    el.searchInput.focus();
  });

  el.sortSelect.addEventListener('change', () => {
    state.sort = el.sortSelect.value;
    applyFiltersAndRender();
  });

  el.viewToggle.addEventListener('click', (e) => {
    const btn = e.target.closest('.seg-btn');
    if (!btn || btn.dataset.view === state.view) return;
    state.view = btn.dataset.view;
    el.viewToggle.querySelectorAll('.seg-btn').forEach((b) => b.classList.toggle('active', b === btn));
    applyFiltersAndRender();
  });

  el.btnBatchThumb.addEventListener('click', renderBatchThumbnails);
  el.btnBatchStop.addEventListener('click', () => {
    state.batchCancelled = true;
  });
  el.btnReindex.addEventListener('click', triggerReindex);

  // Inspector controls
  el.btnCloseInspector.addEventListener('click', closeInspector);
  el.btnPrevAsset.addEventListener('click', () => stepInspector(-1));
  el.btnNextAsset.addEventListener('click', () => stepInspector(1));
  el.inspectorModal.addEventListener('click', (e) => {
    if (e.target === el.inspectorModal) closeInspector();
  });

  el.dockLighting.addEventListener('click', (e) => {
    const btn = e.target.closest('[data-light]');
    if (!btn || !viewport) return;
    const mode = btn.dataset.light;
    viewport.applyLighting(mode);
    el.dockLighting.querySelectorAll('[data-light]').forEach((b) => b.classList.toggle('active', b === btn));
  });

  el.btnWireframe.addEventListener('click', () => {
    if (!viewport) return;
    const next = !viewport.wireframe;
    viewport.setWireframe(next);
    el.btnWireframe.classList.toggle('active', next);
  });

  el.btnResetCam.addEventListener('click', () => {
    if (viewport) viewport.resetCamera();
  });

  el.dockPbrTools.addEventListener('click', (e) => {
    const btn = e.target.closest('[data-shape]');
    if (!btn || !viewport) return;
    viewport.setPbrShape(btn.dataset.shape);
    el.dockPbrTools.querySelectorAll('[data-shape]').forEach((b) => b.classList.toggle('active', b === btn));
  });

  el.dockHdriTools.addEventListener('click', (e) => {
    const btn = e.target.closest('[data-hdri]');
    if (!btn) return;
    const mode = btn.dataset.hdri;
    const asset = state.assets.find((a) => a.id === state.activeAssetId);
    el.dockHdriTools.querySelectorAll('[data-hdri]').forEach((b) => b.classList.toggle('active', b === btn));
    if (mode === 'pano') {
      const thumb = asset ? thumbUrlFor(asset) : '';
      const fallbackImg = asset && /\.(jpe?g|png|webp)$/i.test(asset.primaryRel) ? assetFileUrl(asset.id, asset.primaryRel) : '';
      const liveToneMapped = viewport ? viewport.renderHdriEquirectDataUrl() : '';
      const src = liveToneMapped || thumb || fallbackImg;
      if (src) {
        el.stageImage.src = src;
        el.stageCanvasWrap.classList.add('hidden');
        el.stageImageWrap.classList.remove('hidden');
      } else {
        showToast('无平面预览图');
      }
    } else {
      el.stageImageWrap.classList.add('hidden');
      el.stageCanvasWrap.classList.remove('hidden');
      if (viewport) viewport.resize();
    }
  });

  el.btnCaptureThumb.addEventListener('click', async () => {
    if (!viewport || !state.activeAssetId) return;
    const asset = state.assets.find((a) => a.id === state.activeAssetId);
    if (!asset) return;
    try {
      const showingPano = !el.stageImageWrap.classList.contains('hidden');
      const dataUrl =
        showingPano && el.stageImage.src.startsWith('data:image/')
          ? el.stageImage.src
          : viewport.captureJpeg();
      const res = await saveThumbnailApi(asset.id, dataUrl);
      if (res && res.ok) {
        asset.thumbnail = res.thumbnail || res.filename;
        state.thumbBust.set(asset.id, Date.now());
        patchVisibleThumb(asset);
        showToast('缩略图已保存');
      }
    } catch {
      showToast('保存失败', true);
    }
  });

  el.btnCopyPath.addEventListener('click', async () => {
    const txt = el.inspPath.textContent || '';
    if (!txt) return;
    try {
      await navigator.clipboard.writeText(txt);
      showToast('路径已复制');
    } catch {
      showToast('复制失败', true);
    }
  });

  el.btnOpenFolder.addEventListener('click', async () => {
    if (!state.activeAssetId) return;
    try {
      const resp = await fetch(`/api/open-folder/${encodeURIComponent(state.activeAssetId)}`, {
        method: 'POST',
      });
      if (!resp.ok) throw new Error();
      showToast('已打开目录');
    } catch {
      showToast('打开失败', true);
    }
  });

  el.btnCloseLightbox.addEventListener('click', () => el.channelLightbox.classList.add('hidden'));
  el.channelLightbox.addEventListener('click', (e) => {
    if (e.target === el.channelLightbox) el.channelLightbox.classList.add('hidden');
  });

  // Keyboard shortcuts
  window.addEventListener('keydown', (e) => {
    if (e.key === '/' && document.activeElement !== el.searchInput && el.inspectorModal.classList.contains('hidden')) {
      e.preventDefault();
      el.searchInput.focus();
      return;
    }
    if (e.key === 'Escape') {
      if (!el.channelLightbox.classList.contains('hidden')) {
        el.channelLightbox.classList.add('hidden');
      } else if (!el.inspectorModal.classList.contains('hidden')) {
        closeInspector();
      }
      return;
    }
    if (!el.inspectorModal.classList.contains('hidden')) {
      if (e.key === 'ArrowLeft') stepInspector(-1);
      else if (e.key === 'ArrowRight') stepInspector(1);
    }
  });

  // Infinite scroll pagination
  const observer = new IntersectionObserver(
    (entries) => {
      if (entries.some((en) => en.isIntersecting)) {
        appendGalleryPage();
      }
    },
    { root: el.galleryScroll, rootMargin: '260px' }
  );
  observer.observe(el.scrollSentinel);
}

// Boot
bindEvents();
fetchCatalog();
