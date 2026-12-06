// Renders content.js to report.html (printed to report.pdf by Chrome) and
// report.docx. Usage: node build.js   (needs the npm package "docx").
const fs = require('fs');
const path = require('path');
const { meta, blocks } = require('./content.js');

const DIR = __dirname;

// ---------- inline markup ----------
// Tokens: **bold**, *italic*, `code`, _{sub}, ^{sup} (braces may nest).
function parseInline(text) {
  const out = [];
  let i = 0, buf = '';
  const style = { b: false, i: false };
  const flush = () => { if (buf) { out.push({ text: buf, bold: style.b, italic: style.i }); buf = ''; } };
  const group = (start) => { // text inside {...} starting at start (index of '{')
    let depth = 0, j = start;
    for (; j < text.length; j++) {
      if (text[j] === '{') depth++;
      else if (text[j] === '}') { depth--; if (depth === 0) break; }
    }
    return [text.slice(start + 1, j), j + 1];
  };
  while (i < text.length) {
    const c = text[i];
    if (text.startsWith('**', i)) { flush(); style.b = !style.b; i += 2; continue; }
    if (c === '*' ) { flush(); style.i = !style.i; i += 1; continue; }
    if (c === '`') {
      flush(); const j = text.indexOf('`', i + 1);
      out.push({ text: text.slice(i + 1, j), code: true, bold: style.b }); i = j + 1; continue;
    }
    if ((c === '_' || c === '^') && text[i + 1] === '{') {
      flush(); const [inner, next] = group(i + 1);
      for (const r of parseInline(inner)) out.push({ ...r, bold: r.bold || style.b, italic: r.italic || style.i, [c === '_' ? 'sub' : 'sup']: true });
      i = next; continue;
    }
    buf += c; i++;
  }
  flush();
  return out;
}

// ---------- HTML ----------
const esc = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
function html(text) {
  return parseInline(text).map((r) => {
    let s = esc(r.text);
    if (r.code) s = `<code>${s}</code>`;
    if (r.sub) s = `<sub>${s}</sub>`;
    if (r.sup) s = `<sup>${s}</sup>`;
    if (r.italic) s = `<em>${s}</em>`;
    if (r.bold) s = `<strong>${s}</strong>`;
    return s;
  }).join('');
}

function toHtml() {
  const body = [];
  body.push(`<header><h1 class="title">${esc(meta.title)}</h1><p class="subtitle">${esc(meta.subtitle)}</p>
<p class="authors">${meta.authors.map(esc).join(' · ')}</p><p class="date">${esc(meta.date)}</p></header>`);
  for (const [kind, v] of blocks) {
    if (kind === 'h1') body.push(`<h2${v.startsWith('Appendix A') ? ' class="newpage"' : ''}>${html(v)}</h2>`);
    else if (kind === 'h2') body.push(`<h3>${html(v)}</h3>`);
    else if (kind === 'p') body.push(`<p>${html(v)}</p>`);
    else if (kind === 'eq') body.push(`<p class="eq">${html(v)}</p>`);
    else if (kind === 'ul' || kind === 'ol') body.push(`<${kind}>${v.map((x) => `<li>${html(x)}</li>`).join('')}</${kind}>`);
    else if (kind === 'fig') body.push(`<figure><img src="${v.src}" style="width:${Math.round(v.width * 100)}%"><figcaption>${html(v.caption)}</figcaption></figure>`);
    else if (kind === 'table') {
      const cols = v.widths.map((w) => `<col style="width:${(w * 100).toFixed(1)}%">`).join('');
      body.push(`<figure class="tbl"><table><colgroup>${cols}</colgroup><thead><tr>${v.head.map((h) => `<th>${html(h)}</th>`).join('')}</tr></thead><tbody>${v.rows.map((r) => `<tr>${r.map((c) => `<td>${html(c)}</td>`).join('')}</tr>`).join('')}</tbody></table><figcaption>${html(v.caption)}</figcaption></figure>`);
    }
  }
  return `<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>${esc(meta.title)}</title><style>
@page { size: A4; margin: 20mm 20mm 20mm 20mm; @bottom-center { content: counter(page); font: 9pt Helvetica, Arial, sans-serif; color: #666; } }
body { font: 10.5pt/1.45 "Charter", "Georgia", serif; color: #191919; }
header { text-align: center; margin: 0 0 18pt; padding-bottom: 12pt; border-bottom: 1px solid #ccc; }
.title { font: 600 19pt/1.25 Helvetica, Arial, sans-serif; margin: 0 0 6pt; }
.subtitle { font: 11pt Helvetica, Arial, sans-serif; color: #444; margin: 0 0 8pt; }
.authors { font: 11pt Helvetica, Arial, sans-serif; margin: 0 0 2pt; }
.date { font: 10pt Helvetica, Arial, sans-serif; color: #666; margin: 0; }
header p { text-align: center; }
h2 { font: 600 13pt Helvetica, Arial, sans-serif; margin: 16pt 0 5pt; break-after: avoid; }
h3 { font: 600 11pt Helvetica, Arial, sans-serif; margin: 12pt 0 4pt; break-after: avoid; }
.newpage { break-before: page; }
p { margin: 0 0 6pt; text-align: justify; hyphens: auto; }
ul, ol { margin: 0 0 6pt; padding-left: 18pt; } li { margin-bottom: 3pt; text-align: left; }
.eq { text-align: center; font-style: italic; margin: 6pt 0 8pt; white-space: pre-wrap; font-family: "Cambria Math", "STIX Two Math", "Times New Roman", serif; }
code { font: 9pt Menlo, monospace; background: #f3f3f3; padding: 0 2px; border-radius: 2px; }
sub, sup { font-size: 70%; line-height: 0; }
figure { margin: 8pt 0 10pt; text-align: center; break-inside: avoid; }
figure img { display: block; margin: 0 auto 4pt; }
figcaption { font: 8.8pt/1.4 Helvetica, Arial, sans-serif; color: #444; text-align: left; }
table { border-collapse: collapse; width: 100%; font: 8.8pt/1.35 Helvetica, Arial, sans-serif; margin-bottom: 4pt; table-layout: fixed; }
th { text-align: left; font-weight: 600; border-bottom: 1.2px solid #191919; border-top: 1.2px solid #191919; padding: 3pt 4pt; vertical-align: bottom; }
td { text-align: left; border-bottom: 0.5px solid #ddd; padding: 3pt 4pt; vertical-align: top; }
tbody tr:last-child td { border-bottom: 1.2px solid #191919; }
</style></head><body>${body.join('\n')}</body></html>`;
}

// ---------- DOCX ----------
async function toDocx() {
  const d = require('docx');
  const { Document, Packer, Paragraph, TextRun, ImageRun, Table, TableRow, TableCell, WidthType, AlignmentType,
    HeadingLevel, LevelFormat, BorderStyle, ShadingType, Footer, PageNumber } = d;
  const SANS = 'Arial', SERIF = 'Georgia', MATH = 'Cambria Math';
  const runs = (text, o = {}) => parseInline(text).map((r) => new TextRun({
    text: r.text, bold: r.bold || o.bold, italics: r.italic || o.italic,
    subScript: r.sub, superScript: r.sup, font: r.code ? 'Menlo' : (o.font || SERIF),
    size: r.code ? (o.size || 21) - 3 : o.size, color: o.color,
  }));
  const CONTENT_W = 9026; // A4 width 11906 − 2 × 1440 margins
  const children = [];
  children.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 120 }, children: [new TextRun({ text: meta.title, font: SANS, size: 36, bold: true })] }));
  children.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 160 }, children: [new TextRun({ text: meta.subtitle, font: SANS, size: 22, color: '444444' })] }));
  children.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 40 }, children: [new TextRun({ text: meta.authors.join(' · '), font: SANS, size: 22 })] }));
  children.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 240 },
    border: { bottom: { style: BorderStyle.SINGLE, size: 6, color: 'CCCCCC', space: 8 } },
    children: [new TextRun({ text: meta.date, font: SANS, size: 20, color: '666666' })] }));
  const caption = (text) => new Paragraph({ spacing: { before: 60, after: 200 }, children: runs(text, { font: SANS, size: 17, color: '444444' }) });
  for (const [kind, v] of blocks) {
    if (kind === 'h1') children.push(new Paragraph({ heading: HeadingLevel.HEADING_1, pageBreakBefore: v.startsWith('Appendix A'), children: runs(v, { font: SANS, size: 26, bold: true }) }));
    else if (kind === 'h2') children.push(new Paragraph({ heading: HeadingLevel.HEADING_2, children: runs(v, { font: SANS, size: 22, bold: true }) }));
    else if (kind === 'p') children.push(new Paragraph({ alignment: AlignmentType.JUSTIFIED, spacing: { after: 120, line: 288 }, children: runs(v, { size: 21 }) }));
    else if (kind === 'eq') children.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { before: 80, after: 160 }, children: runs(v, { font: MATH, size: 21, italic: true }) }));
    else if (kind === 'ul' || kind === 'ol') {
      for (const item of v) children.push(new Paragraph({ numbering: { reference: kind === 'ul' ? 'bullets' : `num${children.length}`, level: 0 }, alignment: AlignmentType.JUSTIFIED, spacing: { after: 60, line: 288 }, children: runs(item, { size: 21 }) }));
      if (kind === 'ol') olRefs.push(`num${children.length - v.length}`);
    } else if (kind === 'fig') {
      const buf = fs.readFileSync(path.join(DIR, v.src));
      const w = buf.readUInt32BE(16), h = buf.readUInt32BE(20);
      const pxW = Math.round(6.27 * 96 * v.width); // content width 6.27 in at 96 px/in
      children.push(new Paragraph({ alignment: AlignmentType.CENTER, keepNext: true, spacing: { before: 120 },
        children: [new ImageRun({ type: 'png', data: buf, transformation: { width: pxW, height: Math.round(pxW * h / w) } })] }));
      children.push(caption(v.caption));
    } else if (kind === 'table') {
      const widths = v.widths.map((x) => Math.round(x * CONTENT_W));
      widths[widths.length - 1] += CONTENT_W - widths.reduce((a, b) => a + b, 0);
      const rule = { style: BorderStyle.SINGLE, size: 8, color: '191919' };
      const thin = { style: BorderStyle.SINGLE, size: 2, color: 'DDDDDD' };
      const none = { style: BorderStyle.NONE, size: 0, color: 'FFFFFF' };
      const cell = (text, i, head, last) => new TableCell({
        width: { size: widths[i], type: WidthType.DXA },
        margins: { top: 50, bottom: 50, left: 80, right: 80 },
        shading: head ? { type: ShadingType.CLEAR, fill: 'F3F3F3', color: 'auto' } : undefined,
        borders: { top: head ? rule : none, bottom: head || last ? rule : thin, left: none, right: none },
        children: [new Paragraph({ children: runs(text, { font: SANS, size: 17, bold: head }) })],
      });
      children.push(new Table({
        width: { size: CONTENT_W, type: WidthType.DXA }, columnWidths: widths,
        rows: [new TableRow({ tableHeader: true, children: v.head.map((h, i) => cell(h, i, true)) }),
          ...v.rows.map((r, ri) => new TableRow({ cantSplit: true, children: r.map((c, i) => cell(c, i, false, ri === v.rows.length - 1)) }))],
      }));
      children.push(caption(v.caption));
    }
  }
  const doc = new Document({
    creator: meta.authors.join(', '), title: meta.title,
    styles: {
      default: { document: { run: { font: SERIF, size: 21 } } },
      paragraphStyles: [
        { id: 'Heading1', name: 'Heading 1', basedOn: 'Normal', next: 'Normal', quickFormat: true, run: { font: SANS, size: 26, bold: true, color: '191919' }, paragraph: { spacing: { before: 320, after: 120 }, keepNext: true, outlineLevel: 0 } },
        { id: 'Heading2', name: 'Heading 2', basedOn: 'Normal', next: 'Normal', quickFormat: true, run: { font: SANS, size: 22, bold: true, color: '191919' }, paragraph: { spacing: { before: 220, after: 80 }, keepNext: true, outlineLevel: 1 } },
      ],
    },
    numbering: { config: [
      { reference: 'bullets', levels: [{ level: 0, format: LevelFormat.BULLET, text: '•', alignment: AlignmentType.LEFT, style: { paragraph: { indent: { left: 360, hanging: 260 } } } }] },
      ...olRefs.map((reference) => ({ reference, levels: [{ level: 0, format: LevelFormat.DECIMAL, text: '%1.', alignment: AlignmentType.LEFT, style: { paragraph: { indent: { left: 360, hanging: 260 } } } }] })),
    ] },
    sections: [{
      properties: { page: { size: { width: 11906, height: 16838 }, margin: { top: 1440, bottom: 1440, left: 1440, right: 1440 } } },
      footers: { default: new Footer({ children: [new Paragraph({ alignment: AlignmentType.CENTER, children: [new TextRun({ children: [PageNumber.CURRENT], font: SANS, size: 18, color: '666666' })] })] }) },
      children,
    }],
  });
  fs.writeFileSync(path.join(DIR, 'report.docx'), await Packer.toBuffer(doc));
}
const olRefs = [];

fs.writeFileSync(path.join(DIR, 'report.html'), toHtml());
toDocx().then(() => console.log('wrote report.html, report.docx'));
