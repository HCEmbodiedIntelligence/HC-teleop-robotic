#!/usr/bin/env node
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const MODULES_DIR = path.dirname(fileURLToPath(import.meta.url));
const STATIC_DIR = path.dirname(MODULES_DIR);
const OUTPUT_PATH = path.join(STATIC_DIR, 'app.js');

export const MODULE_ORDER = [
  'state.js',
  'api.js',
  'telemetry.js',
  'camera.js',
  'recording.js',
  'config.js',
  'datasets.js',
  'simulation.js',
  'main.js',
];

function stripModuleSyntax(source) {
  // Strip static ES relative imports (single-line and multi-line) while preserving dynamic import(...).
  let out = source.replace(/^import\s+(?:[\s\S]*?\s+from\s+)?['"]\.\/[^'"]+['"];\r?\n?/gm, '');
  // Strip top-level `export ` prefixes cleanly.
  out = out.replace(/^export\s+(?=(?:async\s+)?function\b|const\b|let\b|class\b)/gm, '');
  return out.trim();
}

export function generateBundle() {
  const sections = MODULE_ORDER.map(name => {
    const filePath = path.join(MODULES_DIR, name);
    const raw = fs.readFileSync(filePath, 'utf8');
    return `// --- modules/${name} ---\n${stripModuleSyntax(raw)}`;
  });
  return `// AUTO-GENERATED from middleware/core/static/modules/*.js via build_app_bundle.mjs.\n// Edit modules/*.js instead of this file directly, then run build_app_bundle.mjs.\n${sections.join('\n\n')}\n`;
}

const isMain = process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isMain) {
  const checkOnly = process.argv.includes('--check');
  const next = generateBundle();
  if (checkOnly) {
    const current = fs.existsSync(OUTPUT_PATH) ? fs.readFileSync(OUTPUT_PATH, 'utf8') : '';
    if (current !== next) {
      console.error('middleware/core/static/app.js is out of sync with middleware/core/static/modules/*.js');
      process.exit(1);
    }
    console.log('app.js bundle is in sync with modules/*.js');
  } else {
    fs.writeFileSync(OUTPUT_PATH, next, 'utf8');
    console.log(`Generated ${OUTPUT_PATH} (${next.split('\n').length} lines)`);
  }
}
