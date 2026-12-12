'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const {buildSync} = require('esbuild');
const {chromium} = require('playwright');

test('离线回放 3D · 分段、拖动、固定航点与动态目标、切包清理', async t => {
  // Bundle the real scene and inspect its rendered objects without exposing any
  // test-only getters from the production player or starting a desktop server.
  const script = buildSync({
    stdin: {resolveDir: __dirname, contents: `
      import {Scene} from "three";
      import {createReplayScene} from "./replay_scene.js";
      Scene.prototype.onAfterRender = function(renderer, scene, camera) {
        window.world = this;
        window.camera = camera;
        const gl = renderer.getContext();
        if (gl.getError() !== gl.NO_ERROR) throw new Error("WebGL rendering failed");
      };
      window.createReplayScene = createReplayScene;
    `},
    bundle: true, format: 'iife', write: false,
  });
  const browser = await chromium.launch({
    channel: 'chrome', chromiumSandbox: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage({viewport: {width: 1100, height: 720}});
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('console', msg => { if (msg.type() === 'error') errors.push(msg.text()); });
  await page.routeWebSocket(/.*/, socket => errors.push(socket.url()));
  await page.route('**/*', route => {
    errors.push(route.request().url());
    return route.abort();
  });
  const ids = ['map-regions', 'map-layer-list', 'wall-list', 'point-count', 'map-layers',
    'scene-walls', 'show-all', 'wall-note'];
  await page.setContent('<style>#viewport{position:relative;height:600px}canvas{width:100%;height:100%}' +
    '.waypoint-overlay{position:absolute;inset:0;pointer-events:none}</style><div id="viewport"></div>' +
    ids.map(id => '<div id="' + id + '"></div>').join(''));
  await page.addScriptTag({content: script.outputFiles[0].text});
  const result = await page.evaluate(async () => {
    const scene = createReplayScene();
    const pos = (t, x, y, z, segment = 0) => [t, x, y, z, 0, 0, 0, 1, segment];
    const drone = [pos(0,0,0,.55), pos(1,0,0,1.4), pos(2,1,0,1.4),
      pos(3,2,0,1.4,1), pos(4,2,1,1.4,1), pos(5,2,1,.5,1)];
    const car = [pos(0,0,0,.2), pos(1,1,0,.2), pos(5,2,1,.2)];
    const target = [pos(0,0,0,1), pos(1,1,0,1), pos(4,2,1,1,1)];
    const data = {
      frame: 'drone_map', drone, car, target, ends: [[1,1,0,.35,0,0,1.4,0]],
      goals: [[0,1,1], [1,1,1], [1,1,2]],
      // A landing event in the segment gap has no trustworthy marker position.
      events: [{kind:'takeoff', t:.5}, {kind:'landing', t:2.5}, {kind:'phase', t:3}, {kind:'landing', t:5}],
    };
    const options = {drone:true, car:true, events:true, goals:true, future:true, tether:true};
    const frame = {t:1.5, drone:pos(1.5,.5,0,1.4), car:car[1], ends:data.ends[0], target:target[1]};
    const map = {id:'room', key:'room-1-1', bounds:[[-1,-1,-1],[3,2,3]], layers:{floor:new Float32Array([1,0,0])}};
    const next = () => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
    const line = name => world.getObjectByName(name);
    const labels = () => [...document.querySelectorAll('.replay-tag')]
      .filter(n => getComputedStyle(n).display !== 'none').map(n => n.dataset.kind).sort();
    const shown = () => {
      const names = [];
      world.traverseVisible(o => { if (o.isLine2) names.push(o.name); });
      return names.sort();
    };

    scene.setData(data);
    scene.setMap(map);
    scene.draw(frame, options);
    await next();
    const flight = line('drone-trail').geometry;
    const start = {
      labels: labels(), count: document.querySelector('#point-count').textContent,
      past: flight.instanceCount, tip: line('drone-trail-tip').visible,
      future: line('drone-trail-future').geometry.instanceCount,
      dashed: line('waypoint-route').material.dashed,
      target: line('target-trail').geometry.instanceCount,
    };
    for (const view of ['top', 'close', 'dual', 'room']) {
      scene.setView(view);
      await next();
      if (!camera.position.toArray().every(Number.isFinite)) throw Error('无效镜头位置');
    }
    scene.draw({...frame, t:5, drone:drone[5], car:car[2], target:target[2]}, options);
    await next();
    const end = {same: flight === line('drone-trail').geometry, past: flight.instanceCount,
      target: line('target-trail').geometry.instanceCount, future: line('drone-trail-future').visible};
    scene.draw({t:2.5}, {...options, car:false, goals:false, future:false});
    await next();
    const gap = {lines: shown(), past: flight.instanceCount};
    scene.draw({t:0}, {...options, events:false, goals:false, future:false});
    await next();
    const rewind = {lines: shown(), labels: labels()};

    scene.setData({frame:'drone_odom', drone:[pos(0,12,1,10)]});
    scene.setMap(map);
    scene.draw({t:0, drone:pos(0,12,1,10)}, options);
    await next();
    const reset = {lines: shown(), labels: labels(), count: document.querySelector('#point-count').textContent};
    scene.setData(data);
    scene.draw(frame, options);
    await next();
    return {start, end, gap, rewind, reset, goalNodes: document.querySelectorAll('[data-kind=goal]').length};
  });

  assert.deepEqual(errors, []);
  assert.deepEqual(result.start, {
    labels:['air','car','goal','goal','goal','landing','takeoff','target','tether'],
    count:'地图 1 点', past:1, tip:true, future:4, dashed:true, target:1,
  });
  assert.deepEqual(result.end, {same:true, past:4, target:1, future:false});
  assert.deepEqual(result.gap, {lines:['drone-trail'], past:2});
  assert.deepEqual(result.rewind, {lines:[], labels:[]});
  assert.deepEqual(result.reset, {lines:[], labels:['air'], count:''});
  assert.equal(result.goalNodes, 3);
});
