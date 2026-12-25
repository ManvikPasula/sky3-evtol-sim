// scripts/placement-performance/lib.mjs — shared paths, readers and the temporary composite tree of the placement
// performance analysis (PLAN D5 item 6). Not run directly; imported by the generators in this directory.
//
// Every generator resolves the repository root from its own location, so it runs from the repository root without
// arguments. Common options:
//   --root DIR       read the study data and the model code of another checkout (e.g. an exported older commit) instead
//   --out DIR        write the outputs under DIR (results/, figures/) instead of DIR_ROOT/docs/placement-study
//   --composite DIR  the exploratory composite data (default docs/placement-study/results/composite)
//
// The two exploratory §4.6 composites are never in the repository registry (src/vehicle/placements.js is in the run
// closure and stays untouched). compositeTree() copies src/, scripts/ and package.json of the root into a fresh
// directory under the OS temporary directory and applies results/composite/registry.patch there, which adds the two
// composite entries (kind "composite") and their DESIGN_SHORT line. The copy is removed by remove().
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath, pathToFileURL } from 'node:url';

export const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..', '..');

/** Value of `--name VALUE` (or `--name=VALUE`) in argv, else dflt. */
export function argValue(argv, name, dflt = null) {
  for (let i = 0; i < argv.length; i++) {
    if (argv[i] === name) return argv[i + 1] ?? dflt;
    if (argv[i].startsWith(`${name}=`)) return argv[i].slice(name.length + 1);
  }
  return dflt;
}

/** The study paths for argv: { root, study, results, composite, out }. */
export function studyPaths(argv = []) {
  const root = path.resolve(argValue(argv, '--root', REPO));
  const study = path.join(root, 'docs', 'placement-study');
  return {
    root, study, results: path.join(study, 'results'),
    composite: path.resolve(argValue(argv, '--composite', path.join(study, 'results', 'composite'))),
    out: path.resolve(argValue(argv, '--out', study)),
  };
}

export const readJSON = (p) => JSON.parse(fs.readFileSync(p, 'utf8'));
export const readJSONL = (p) => fs.readFileSync(p, 'utf8').split('\n').filter(Boolean).map((l) => JSON.parse(l));
/** file URL of a module under root (dynamic import of another checkout's code). */
export const moduleUrl = (root, rel) => pathToFileURL(path.join(root, rel)).href;

/** Placement campaign results (docs/placement-study/campaign/results.jsonl) of a root. */
export const campaignResults = (root) => readJSONL(path.join(root, 'docs', 'placement-study', 'campaign', 'results.jsonl'));

/**
 * A temporary copy of root's src/, scripts/ and package.json with the composite registry entries applied
 * (compositeDir/registry.patch). Returns { dir, url(rel), remove() }.
 */
export function compositeTree(root, compositeDir) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'sky3-composite-tree-'));
  try {
    for (const x of ['src', 'scripts', 'package.json']) fs.cpSync(path.join(root, x), path.join(dir, x), { recursive: true });
    // GIT_CEILING_DIRECTORIES keeps git from treating an enclosing work tree as the repository: the patch applies to the copy.
    execFileSync('git', ['apply', path.join(compositeDir, 'registry.patch')], { cwd: dir, stdio: ['ignore', 'pipe', 'pipe'], env: { ...process.env, GIT_CEILING_DIRECTORIES: path.dirname(dir) } });
  } catch (e) {
    fs.rmSync(dir, { recursive: true, force: true });
    throw new Error(`composite tree: ${e.stderr ? String(e.stderr) : e.message}`);
  }
  return { dir, url: (rel) => pathToFileURL(path.join(dir, rel)).href, remove: () => fs.rmSync(dir, { recursive: true, force: true }) };
}

/** True when this module file is the process entry point (CLI use). */
export const isMain = (metaUrl) => process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(metaUrl);
