// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Takuma Hayashi
//
// This file is part of ZenSim.
//
// This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
// General Public License as published by the Free Software Foundation; either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
// License for more details.
//
// You should have received a copy of the GNU Affero General Public License along with this program. If not, see
// <https://www.gnu.org/licenses/>.

// Draws an element of the page on a canvas as the browser shows it, for the panels in a headset
// (handPanels.js), where the page itself cannot be seen. The browser draws it from an SVG image that holds a
// copy of the element and the page's style sheets; a data: URL, because a canvas with such an image
// from a blob: URL may not be used as a texture.
const XHTML = 'http://www.w3.org/1999/xhtml';
const STEPPED = 'select, input[type=number]'; // opened or typed in on the page; in a headset, stepped (step)

let sheets = null;
const css = () => (sheets ??= [...document.styleSheets].flatMap(s => [...s.cssRules].map(r => r.cssText)).join('\n'));

const shown = el => (el instanceof HTMLSelectElement ? el.selectedOptions[0]?.text ?? '' : el.value);

/** The markup of `el` as it is now, with what the page keeps outside the markup: values and scrolling. */
function markup(el) {
  const copy = el.cloneNode(true);
  const olds = [el, ...el.querySelectorAll('*')];
  const news = [copy, ...copy.querySelectorAll('*')];
  olds.forEach((old, i) => {
    const now = news[i];
    if (old.matches(STEPPED)) {
      const box = document.createElement('span');
      box.className = 'stepped';
      box.style.width = `${old.offsetWidth}px`;
      if (old.disabled) box.style.opacity = 0.45;
      box.append(...['‹', shown(old), '›'].map(text => Object.assign(document.createElement('span'), {textContent: text})));
      now.replaceWith(box);
    } else if (old instanceof HTMLInputElement) {
      now.setAttribute('value', old.value);
      now.toggleAttribute('checked', old.checked);
    }
    if (old.scrollTop) {
      const inner = document.createElement('div');
      inner.style.marginTop = `${-old.scrollTop}px`;
      inner.style.display = 'flow-root';
      inner.append(...now.childNodes);
      now.append(inner);
    }
  });
  Object.assign(copy.style, {position: 'static', transform: 'none', boxSizing: 'border-box', maxWidth: 'none',
    width: `${el.offsetWidth}px`, height: `${el.offsetHeight}px`});
  return new XMLSerializer().serializeToString(copy);
}

/** Draws `el` on `canvas`, `density` pixels to one of the page's, unless it looks as in `last` (what this
 *  returned before). */
export async function paint(el, canvas, density, last) {
  const [w, h] = [el.offsetWidth, el.offsetHeight];
  const html = markup(el);
  const key = `${w} ${h} ${html}`;
  if (key === last) return last;
  const {font, color} = getComputedStyle(document.body);
  const style = document.createElementNS(XHTML, 'style');
  style.textContent = css();
  const base = document.createElementNS(XHTML, 'div');
  base.className = document.documentElement.className; // (the rules for a headset)
  Object.assign(base.style, {font, color});
  const [open, close] = new XMLSerializer().serializeToString(base).replace(/\/>$/, '></div>').split(/(?=<\/div>$)/);
  const svg = `<svg xmlns="http://www.w3.org/2000/svg" width="${w * density}" height="${h * density}" viewBox="0 0 ${w} ${h}">`
    + `<foreignObject width="${w}" height="${h}">${open}${new XMLSerializer().serializeToString(style)}${html}${close}</foreignObject></svg>`;
  const image = new Image();
  image.src = `data:image/svg+xml;charset=utf-8,${encodeURIComponent(svg)}`;
  await image.decode();
  canvas.width = w * density; // (clears it)
  canvas.height = h * density;
  canvas.getContext('2d').drawImage(image, 0, 0);
  return key;
}

/** The innermost element of `el` at a point of the page, whatever else the page shows there. */
export function elementAt(el, x, y) {
  for (const child of [...el.children].reverse()) {
    const r = child.getBoundingClientRect();
    if (x >= r.left && x < r.right && y >= r.top && y < r.bottom) return elementAt(child, x, y);
  }
  return el;
}

/** Whether `el` is worked by `step`. */
export const isStepped = el => el.matches(STEPPED);

/** The next (`by` 1) or previous (-1) value of a choice or a number. */
export function step(el, by) {
  if (el.disabled) return;
  if (el instanceof HTMLSelectElement) {
    el.selectedIndex = Math.min(Math.max(el.selectedIndex + by, 0), el.options.length - 1);
  } else if (by > 0) {
    el.stepUp();
  } else {
    el.stepDown();
  }
  el.dispatchEvent(new Event(el instanceof HTMLSelectElement ? 'change' : 'input', {bubbles: true}));
}

/** Put a slider at the point `x` of the page. */
export function slide(el, x) {
  if (el.disabled) return;
  const r = el.getBoundingClientRect();
  const f = Math.min(Math.max((x - r.left) / r.width, 0), 1);
  // the setter of the class: React watches the one of the element, and would take the value for its own
  Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value').set.call(el, Number(el.min) + f * (el.max - el.min));
  el.dispatchEvent(new Event('input', {bubbles: true}));
}
