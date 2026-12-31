import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { checkLinks, parseMarkdown, sketches } from './markdown.mjs';

const root = fileURLToPath(new URL('../../', import.meta.url));
const tracked = execFileSync('git', ['ls-files', '-z'], { cwd: root, encoding: 'utf8' });
const files = new Set(tracked.split('\0').filter(f => f && existsSync(join(root, f))));
const pages = new Map();
for (const file of files) {
  if (/\.md$/i.test(file)) pages.set(file, parseMarkdown(readFileSync(join(root, file), 'utf8')));
}

const reading = pages.get('docs/arduino/reading.md');

test('Match the guide to RadarTarget and decode all three models', () => {
  const samples = {
    guide: reading.inline,
    readme: pages.get('README.md').blocks.filter(b => b.lang === 'text').map(b => b.code),
    viewer: pages.get('docs/radar-viewer.md').inline,
    json: JSON.parse(reading.blocks.find(b => b.lang === 'json').code),
  };
  execFileSync('python3', ['-B', 'test/docs/check_samples.py'], {
    cwd: root, input: JSON.stringify(samples), stdio: ['pipe', 'inherit', 'inherit'],
  });
});

test('Repository links and anchors', t => {
  const count = checkLinks(files, pages);
  assert.ok(count > 0, 'No repository links found');
  t.diagnostic(`${count} local links in ${pages.size} Markdown files`);
});

test('Reproduce the SVG charts twice', () => {
  execFileSync('python3', ['test/docs/check_charts.py'], { cwd: root, stdio: 'inherit' });
});

// Minimum coverage catches lost fences and language typos without limiting new examples.
function examples(languages, minimum) {
  const found = [];
  const counts = new Map();
  for (const [file, { blocks }] of pages) {
    const matches = blocks.filter(b => languages.includes(b.lang));
    counts.set(file, matches.length);
    matches.forEach((block, i) => found.push({ ...block, label: `${file} (${block.lang} #${i + 1})` }));
  }
  for (const [file, count] of Object.entries(minimum)) {
    const actual = counts.get(file) ?? 0;
    assert.ok(actual >= count, `${file}: expected at least ${count} ${languages[0]} block(s), got ${actual}`);
  }
  return found;
}

test('Render Mermaid in headless Chromium', async t => {
  const diagrams = examples(['mermaid'], {
    'docs/README.md': 2, 'docs/reports.md': 2, 'docs/configuration.md': 3,
  });
  const browser = await chromium.launch({ executablePath: process.env.CHROME_PATH });
  t.after(() => browser.close());
  const page = await browser.newPage({ offline: true });
  await page.addScriptTag({ path: fileURLToPath(import.meta.resolve('mermaid/dist/mermaid.min.js')) });
  await page.evaluate(() => mermaid.initialize({ startOnLoad: false, securityLevel: 'strict' }));
  for (const { label, code } of diagrams) {
    await t.test(label, async () => {
      const rendered = await page.evaluate(async source => {
        const { svg } = await mermaid.render('diagram', source);
        return new DOMParser().parseFromString(svg, 'image/svg+xml').documentElement.localName;
      }, code);
      assert.equal(rendered, 'svg');
    });
  }
});

test('Compile and link on Arduino Mega 2560', async t => {
  const blocks = examples(['cpp', 'c++', 'cxx', 'ino', 'arduino'], {
    'README.md': 1, 'docs/arduino/reading.md': 1, 'docs/arduino/debugging.md': 3,
    'docs/configuration.md': 1, 'PROTOCOLS.md': 1,
  });
  // Apply the two edits described in the guides to the actual read-only sketch.
  const base = reading.blocks.find(b => b.lang === 'cpp').code;
  const print = 'if (target.isValid()) Serial.println(target.format());';
  const json = reading.inline.find(s => s.includes('Serial.println(target.toJson())'));
  assert.ok(json && base.includes(print), 'Cannot apply the JSON example in docs/arduino/reading.md');
  blocks.push({ label: 'docs/arduino/reading.md (JSON)', code: base.replace(print, () => json), options: [] });

  const temp = mkdtempSync(join(tmpdir(), 'docs-'));
  t.after(() => rmSync(temp, { recursive: true, force: true }));
  let id = 0;
  for (const block of blocks) {
    for (const { model, source } of sketches(block, base)) {
      const name = `Example${++id}`;
      const sketch = join(temp, name);
      await t.test(`${block.label} / ${model} / ${name}`, () => {
        mkdirSync(sketch);
        writeFileSync(join(sketch, name + '.ino'), source + '\n');
        execFileSync('arduino-cli', ['compile', '--fqbn', 'arduino:avr:mega',
          '--library', root, sketch], { stdio: 'inherit' });
      });
    }
  }
});

test('Preview README and guides at 345 and 880 pixels', async t => {
  const css = readFileSync(new URL(import.meta.resolve('github-markdown-css/github-markdown.css')), 'utf8');
  const browser = await chromium.launch({ executablePath: process.env.CHROME_PATH });
  t.after(() => browser.close());
  const page = await browser.newPage({ javaScriptEnabled: false });
  const origin = 'https://docs.invalid';
  await page.route('**/*', route => {
    const url = new URL(route.request().url());
    const file = decodeURIComponent(url.pathname.slice(1));
    if (url.origin !== origin || !files.has(file)) return route.abort();
    if (pages.has(file)) {
      return route.fulfill({
        contentType: 'text/html; charset=utf-8',
        body: `<!doctype html><style>${css}</style><body class="markdown-body">${pages.get(file).html}`,
      });
    }
    if (/\.(png|svg)$/i.test(file)) return route.fulfill({ path: join(root, file) });
    return route.abort();
  });
  for (const file of pages.keys()) {
    if (file !== 'README.md' && !file.startsWith('docs/')) continue;
    await t.test(file, async () => {
      await page.goto(`${origin}/${file}`);
      const broken = await page.evaluate(() => {
        const missing = [];
        for (const img of [...document.images]) {
          if (new URL(img.src).origin !== location.origin) img.remove();
          else if (!img.naturalWidth) missing.push(img.src);
        }
        return missing;
      });
      assert.deepEqual(broken, []);
      for (const width of [345, 880]) {
        await page.setViewportSize({ width, height: 900 });
        const actual = await page.evaluate(() => document.documentElement.scrollWidth);
        assert.equal(actual, width, `${file} overflows at ${width}px`);
      }
    });
  }
});
