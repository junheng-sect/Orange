'use strict';

// Intercept every request before navigating. No connection to a live ROS bridge or a desktop service.
const path = require('node:path');
const {execFileSync} = require('node:child_process');
const {chromium} = require('playwright');

function catalog() {
  return JSON.parse(execFileSync('python3', ['-B', '-c', [
    'import json, desktop, stack_model',
    'print(json.dumps([desktop.catalog(desktop.ROOT), stack_model.profile_catalog()]))',
  ].join('\n')], {cwd: __dirname}));
}

async function launch(t) {
  const browser = await chromium.launch({channel: 'chrome', chromiumSandbox: true});
  t.after(() => browser.close());
  const page = await browser.newPage({viewport: {width: 1440, height: 920}});
  page.setDefaultTimeout(7000);
  await page.routeWebSocket(/.*/, () => {});
  // More specific per-test handlers use route.fallback() for these static assets.
  await page.route('**/*', route => {
    const url = new URL(route.request().url());
    if (url.protocol === 'file:') return route.continue();
    const name = url.pathname;
    if (['/', '/stack', '/car'].includes(name)) {
      return route.fulfill({path: path.join(__dirname, 'web/index.html')});
    }
    if (['/monitor.js', '/monitor.css', '/console.css', '/stack.css', '/log_pages.css', '/scene.css'].includes(name)) {
      return route.fulfill({path: path.join(__dirname, 'web', name.slice(1))});
    }
    if (['/rosbridge.js', '/maps.js', '/app.js', '/winch.js', '/car.css'].includes(name)) {
      return route.fulfill({path: path.join(__dirname, '../car_web', name === '/car.css' ? 'style.css' : name.slice(1))});
    }
    if (name === '/drone-status') return route.fulfill({json: {
      lamp: {text: '就绪', level: 'ok'}, master: {ok: true}, flight: {connected: true, mode: 'POSCTL'},
      battery: {connected: true, voltage: 23.4, percent: 88}, checks: [],
    }});
    if (name === '/telemetry') return route.fulfill({json: {offline: true}});
    return route.fulfill({status: 404});
  });
  return page;
}

module.exports = {catalog, launch};
