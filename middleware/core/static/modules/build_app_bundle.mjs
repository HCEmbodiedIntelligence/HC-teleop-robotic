#!/usr/bin/env node
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const MODULES_DIR = path.dirname(fileURLToPath(import.meta.url));
const STATIC_DIR = path.dirname(MODULES_DIR);

export const MODULE_ORDER = [
  'signals.js',
  'state.js',
  'api.js',
  'telemetry.js',
  'camera.js',
  'recording.js',
  'config.js',
  'dataset_downloads.js',
  'dataset_selection.js',
  'dataset_info.js',
  'dataset_filters.js',
  'datasets.js',
  'simulation.js',
  'main.js',
];

export const STORAGE_MODULE_ORDER = [
  'storage/model.js',
  'storage/login_workspace.js',
  'storage/oauth.js',
  'storage/target_editor.js',
  'storage/uploads.js',
  'storage/dashboard.js',
  'storage/main.js',
];

function stripModuleSyntax(source) {
  // Strip static ES relative imports (single-line and multi-line) while preserving dynamic import(...).
  let out = source.replace(/^import\s+(?:[\s\S]*?\s+from\s+)?['"]\.\/[^'"]+['"];\r?\n?/gm, '');
  // The dataset facade re-exports its feature modules, already present in the bundle.
  out = out.replace(/^export\s+\*\s+from\s+['"]\.\/[^'"]+['"];\r?\n?/gm, '');
  // Strip top-level `export ` prefixes cleanly.
  out = out.replace(/^export\s+(?=(?:async\s+)?function\b|const\b|let\b|class\b)/gm, '');
  return out.trim();
}

function sectionsFor(order) {
  return order.map(name => {
    const filePath = path.join(MODULES_DIR, name);
    const raw = fs.readFileSync(filePath, 'utf8');
    return `// --- modules/${name} ---\n${stripModuleSyntax(raw)}`;
  });
}

export function generateBundle() {
  const sections = sectionsFor(MODULE_ORDER);
  return `// AUTO-GENERATED from middleware/core/static/modules/*.js via build_app_bundle.mjs.\n// Edit modules/*.js instead of this file directly, then run build_app_bundle.mjs.\n${sections.join('\n\n')}\n`;
}

// The page needs these hooks synchronously, before its deferred dashboard modules.
export function generateStorageBundle() {
  const body = sectionsFor(STORAGE_MODULE_ORDER).join('\n\n').replace(/^(?=.)/gm, '  ');
  return `// AUTO-GENERATED from middleware/core/static/modules/storage/*.js via build_app_bundle.mjs.
// Edit modules/storage/*.js instead of this file directly, then run build_app_bundle.mjs.
(() => {
${body}
})();
`;
}

const isMain = process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isMain) {
  const checkOnly = process.argv.includes('--check');
  for (const [name, generate] of [['app.js', generateBundle], ['storage_panel.js', generateStorageBundle]]) {
    const output = path.join(STATIC_DIR, name);
    const next = generate();
    if (checkOnly) {
      if (!fs.existsSync(output) || fs.readFileSync(output, 'utf8') !== next) {
        console.error(`middleware/core/static/${name} is out of sync. Run node ${fileURLToPath(import.meta.url)}`);
        process.exitCode = 1;
      } else {
        console.log(`${name} bundle is in sync`);
      }
    } else {
      fs.writeFileSync(output, next, 'utf8');
      console.log(`Generated ${output} (${next.split('\n').length - 1} lines)`);
    }
  }
}
