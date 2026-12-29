// Node-only helper: read a CAD parts file (drone-com JSON or sky3-parts JSON) into params.parts.
// Kept out of src/vehicle/parts.js so the shared module has no file-system access (CLAUDE.md: shared modules run in
// Node and the browser).

import fs from 'node:fs';
import { partsFromJson } from '../../src/vehicle/parts.js';

/** Read and parse a parts file; see partsFromJson in src/vehicle/parts.js for the formats and options. */
export function loadPartsFile(file, opts = {}) {
  let json;
  try { json = JSON.parse(fs.readFileSync(file, 'utf8')); } catch (e) { throw new Error(`parts file ${file}: ${e.message}`); }
  return partsFromJson(json, opts);
}
