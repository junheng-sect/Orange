import test from 'node:test';
import assert from 'node:assert/strict';
import { se2Matrix, mulMat4, invertRigid, matrixToSe2, poseMatrix, carPoseToDroneMap, solveCoLocatedAlignment, computeRelativeTether, boardTetherGeometry, RadialVelocityEstimator } from './tether_math.js';
const near = (a, b, t = 1e-7) => assert.ok(Math.abs(a - b) < t, `${a} != ${b}`);
test('旧室内图离线配准方向和地面高度', () => {
  const drone = se2Matrix(1.06774, -1.25381, .1589, -90.53119),
    car = se2Matrix(.16030, -.59366, 0, -88.71600);
  const tf = mulMat4(invertRigid(drone), car),
    reverse = matrixToSe2(invertRigid(tf));
  near(reverse.x, .6803, .001);
  near(reverse.y, .8924, .001);
  near(reverse.yawDeg, -1.8151, .001);
  const point = carPoseToDroneMap(matrixToSe2(tf), {
    x: -.6099617,
    y: -.3682705,
    yawDeg: 88.715996
  }, .2);
  const common = matrixToSe2(mulMat4(drone, poseMatrix(point)));
  near(common.z, .2);
  near(common.x, -.222, .001);
});
test('非零相对航向和三轴装车偏移的同位反解', () => {
  const car = {
      x: -1.8,
      y: 2.2,
      yawDeg: 85
    },
    drone = {
      x: 4,
      y: 7,
      z: 9,
      yawDeg: -136
    };
  const offset = [.2, -.15, .45],
    height = .22,
    relativeYaw = 28;
  const tf = solveCoLocatedAlignment(drone, car, offset, height, relativeYaw);
  const actual = matrixToSe2(mulMat4(poseMatrix(carPoseToDroneMap(tf, car, height)), se2Matrix(...offset, relativeYaw)));
  for (const k of Object.keys(drone)) near(actual[k], drone[k]);
});
test('线端挂点、地图/车体分量、航向归一和无人机姿态', () => {
  const c = {
      x: 0,
      y: 0,
      z: 0,
      yawDeg: 90
    },
    d = {
      x: 3,
      y: 5,
      z: 2,
      yawDeg: -180
    };
  const g = computeRelativeTether(d, c, [0, 0, 0], [1, 0, 0]);
  near(g.horizM, 5);
  near(g.dist3dM, Math.sqrt(29));
  near(g.carForward, 4);
  near(g.carLeft, -3);
  near(g.relYawDeg, 90);
  const rolled = computeRelativeTether({
    ...d,
    quaternion: [Math.SQRT1_2, 0, 0, Math.SQRT1_2]
  }, c, [0, 0, 1], [0, 0, 0]);
  near(rolled.attachPos[1], 4);
  near(rolled.attachPos[2], 2);
});
test('半秒拟合、进出阈值、断流清空', () => {
  const e = new RadialVelocityEstimator();
  for (const [v, expected] of [[.1, 'paying_out'], [.02, 'paying_out'], [0, 'steady'], [-.1, 'reeling_in']]) {
    const t = e.samples.at(-1)?.[0] || 0,
      d = e.samples.at(-1)?.[1] || 2;
    for (let i = 1; i <= 12; i++) e.update(t + i * .05, d + v * i * .05);
    near(e.vr, v);
    assert.equal(e.trend, expected);
  }
  assert.equal(e.update(20, 2), null);
  assert.equal(e.vr, null);
});

test('板端 map 端点按飞扫图地面修正显示', () => {
  const geo = boardTetherGeometry([[1,2,.23], [1,2,.50]],
    {x:1,y:2,z:.156833,yawDeg:90}, 0, 90);
  near(geo.anchorPos[0], 0);
  near(geo.anchorPos[2], .23-.156833);
  near(geo.dist3dM, .27);
  near(geo.dz, .27);
});
