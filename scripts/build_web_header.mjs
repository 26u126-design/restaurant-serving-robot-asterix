import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const REPO_ROOT = path.resolve(__dirname, '..');

const phoneDir = path.join(REPO_ROOT, 'web', 'phone');
const outHeader = path.join(REPO_ROOT, 'firmware', 'include', 'web_ui_generated.h');

const html = fs.readFileSync(path.join(phoneDir, 'index.html'), 'utf8');
const css = fs.readFileSync(path.join(phoneDir, 'styles.css'), 'utf8');
const js = fs.readFileSync(path.join(phoneDir, 'app.js'), 'utf8');

const bundled = html
  .replace(/<link\b[^>]*href=["']\.\/styles\.css["'][^>]*>/i, `<style>\n${css}\n  </style>`)
  .replace(/<script\b[^>]*src=["']\.\/app\.js["'][^>]*><\/script>/i, `<script>\n${js}\n  </script>`);

const headerContent = `#pragma once

#ifdef ARDUINO
#include <pgmspace.h>
#else
#ifndef PROGMEM
#define PROGMEM
#endif
#endif

static const char PHONE_UI_HTML[] PROGMEM = R"RAW_HTML_DELIM(${bundled})RAW_HTML_DELIM";
`;

fs.mkdirSync(path.dirname(outHeader), { recursive: true });
fs.writeFileSync(outHeader, headerContent, 'utf8');
console.log(`Generated ${outHeader} (${Buffer.byteLength(headerContent, 'utf8')} bytes)`);
