import { posix as path } from 'node:path';
import GithubSlugger from 'github-slugger';
import { marked } from 'marked';
import { parseFragment } from 'parse5';

function text(node) {
  return node.value ?? (node.childNodes ?? []).map(text).join('');
}

export function parseMarkdown(source) {
  const anchors = new Set();
  const links = [];
  const blocks = [];
  const inline = [];
  const slugger = new GithubSlugger();
  const html = marked.parse(source, {
    walkTokens(token) {
      if (token.type === 'codespan') inline.push(token.text);
      if (token.type !== 'code' || !token.lang) return;
      const [lang, ...options] = token.lang.trim().split(/\s+/);
      blocks.push({ lang: lang.toLowerCase(), options, code: token.text });
    },
  });

  // Inspect the rendered markup so reference links, tables and inline HTML
  // work, while links inside examples and comments stay inert.
  function visit(node) {
    if (/^h[1-6]$/.test(node.tagName)) anchors.add(slugger.slug(text(node).trim()));
    for (const { name, value } of node.attrs ?? []) {
      if (name === 'id' || (name === 'name' && node.tagName === 'a')) anchors.add(value);
      if (name === 'href' || name === 'src') links.push(value);
    }
    node.childNodes?.forEach(visit);
  }
  visit(parseFragment(html));
  return { anchors, links, blocks, inline, html };
}

// Registry README links intentionally point at main, even before merge.
const main = /^https?:\/\/(?:github\.com\/Fiooodooor\/HLK-LD245X\/(blob|tree|raw)|raw\.githubusercontent\.com\/Fiooodooor\/HLK-LD245X)\/(?:refs\/heads\/)?main(?:\/|$)/i;

export function checkLinks(files, pages) {
  const dirs = new Set(['.']);
  for (const file of files) {
    for (let dir = path.dirname(file); !dirs.has(dir); dir = path.dirname(dir)) dirs.add(dir);
  }
  let count = 0;
  const errors = [];
  for (const [file, page] of pages) {
    for (const href of page.links) {
      try {
        const [url, fragment = ''] = href.split(/#(.*)/s);
        let target = url.split('?')[0];
        const match = main.exec(target);
        if (match) target = '/' + target.slice(match[0].length);
        else if (/^(?:[a-z][a-z\d+.-]*:|\/\/)/i.test(target)) continue;
        count++;
        const decoded = decodeURIComponent(target);
        const base = decoded.startsWith('/') ? '.' : path.dirname(file);
        let dest = decoded ? path.join(base, decoded).replace(/\/$/, '') : file;
        const directory = dirs.has(dest);
        if (match && (match[1]?.toLowerCase() === 'tree') !== directory) {
          throw Error('wrong or missing GitHub file/directory target');
        }
        if (!directory && !files.has(dest)) throw Error('missing target');
        if (!fragment) continue;
        if (directory) dest = path.join(dest, 'README.md');
        const anchor = decodeURIComponent(fragment);
        if (!pages.get(dest)?.anchors.has(anchor)) throw Error('missing anchor');
      } catch (error) {
        errors.push(`${file}: ${href} (${error.message})`);
      }
    }
  }
  if (errors.length) throw Error(errors.join('\n'));
  return count;
}

export function sketches({ options, code }, base) {
  if (!options.length) return [{ model: 'sketch', source: code }];
  if (options.join(' ') === 'replace=loop') {
    const start = base.indexOf('void loop()');
    if (start < 0 || !code.startsWith('void loop()')) throw Error('missing loop()');
    return [{ model: 'diagnostic', source: base.slice(0, start) + code }];
  }
  const models = options[0].replace(/^fragment=/, '').split(',');
  if (options.length !== 1 || !options[0].startsWith('fragment=') || !code.trim() ||
      !models.every(model => ['LD2420', 'LD2450', 'LD2451'].includes(model))) {
    throw Error('invalid or empty Arduino fragment');
  }
  return models.map(model => ({
    model,
    source: `#include <Arduino.h>
#include <HLK-LD245X.h>
using namespace esphome::ld245x;
${model} radar;
void setup() {
${code}
}
void loop() {}
`,
  }));
}
