import assert from 'node:assert/strict';
import test from 'node:test';
import { checkLinks, parseMarkdown, sketches } from './markdown.mjs';

const repo = 'https://github.com/Fiooodooor/HLK-LD245X';
function check(source) {
  const pages = new Map([
    ['docs/guide.md', parseMarkdown(source)],
    ['docs/README.md', parseMarkdown('# New *page*!\n\n## New page\n\n<a name="custom"></a>')],
  ]);
  return checkLinks(new Set([...pages.keys(), 'docs/my plot.svg']), pages);
}

test('main resolves to the candidate tree, ignoring unrelated hosts and refs', () => {
  assert.equal(check(`
[page](${repo}/blob/main/docs/README.md#new-page)
[index](${repo}/tree/main/docs#new-page-1)
![plot](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/main/docs/my%20plot.svg)
[release](${repo}/blob/1.0.0/old.md)
[external](https://example.org/missing.md)
`), 3);
  assert.throws(() => check(`[bad](${repo}/blob/main/docs/README.md#gone)`), /missing anchor/);
  assert.throws(() => check(`![bad](${repo}/raw/refs/heads/main/missing.png)`), /missing target/);
  assert.throws(() => check(`[bad](${repo}/tree/main/removed)`), /missing GitHub/);
  assert.throws(() => check(`[bad](${repo}/blob/main/docs)`), /wrong or missing/);
});

test('GitHub slugs, reference links, raw HTML, queries and encoded paths', () => {
  assert.equal(check(`
# Świat & code
[here](#%C5%9Bwiat--code)
[ref][id]
<img src="my%20plot.svg?raw=1">
<a href="/docs/README.md#custom">jump</a>

[id]: ../docs/README.md#new-page-1
`), 4);
  assert.throws(() => check('<img src="absent.png">'), /guide.md: absent.png/);
  assert.throws(() => check('[bad](#gone)'), /missing anchor/);
  assert.throws(() => check('[bad](../../docs/README.md)'), /missing target/);
});

test('Code and comments cannot create links or headings', () => {
  const source = '<!-- [bad](x) -->\n\n`[bad](x)`\n\n~~~text\n# Hidden\n[bad](x)\n~~~\n';
  assert.equal(check(source), 0);
  assert.throws(() => check(source + '[bad](#hidden)'), /missing anchor/);
});

test('Preserve full sketches and wrap only explicitly tagged fragments', () => {
  const [whole, part] = parseMarkdown(
    '~~~cpp\r\nvoid setup() {}\r\nvoid loop() {}\r\n~~~\r\n' +
    '~~~cpp fragment=LD2450,LD2451\nradar.update();\n~~~',
  ).blocks;
  assert.equal(sketches(whole)[0].source, 'void setup() {}\nvoid loop() {}');
  const variants = sketches(part);
  assert.equal(variants.length, 2);
  assert.match(variants[0].source, /LD2450 radar;/);
  assert.match(variants[1].source, /LD2451 radar;[\s\S]*radar\.update\(\);/);
  assert.throws(() => sketches({ ...part, options: ['fragment=unknown'] }), /invalid/);
});

test('Diagnostic loop preserves the original setup and replaces the final loop', () => {
  const block = { options: ['replace=loop'], code: 'void loop() { report(); }' };
  const base = 'void setup() { init(); }\nvoid loop() { poll(); }';
  assert.equal(sketches(block, base)[0].source, 'void setup() { init(); }\n' + block.code);
  assert.throws(() => sketches(block, 'void setup() {}'), /missing loop/);
});
