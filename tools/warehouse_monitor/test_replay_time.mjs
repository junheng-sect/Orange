import test from "node:test";
import assert from "node:assert/strict";
import {clock, sample, poseStats, relative, stepTime} from "./replay_time.mjs";

const rows = [[0,0,0,0,0,0,0,1,0], [1,0,1,0,0,0,1,0,0], [2,0,4,0,0,0,1,0,1]];

test("位置线性插值、航向球面插值、越过断点再拖回", () => {
  assert.equal(sample(rows, 1.2), null);
  assert.equal(sample(rows, 2.2), null);
  const pose = sample(rows, .5);
  const [,y,,yaw,speed] = poseStats(rows, pose);
  assert.equal(y,.5);
  assert.ok(Math.abs(yaw - 90) < 1e-6);
  assert.equal(speed,1);
  assert.deepEqual(sample(rows,.5), pose);
  assert.equal(sample([rows[0], [1,0,1,0,0,0,0,-1,0]], .6)[7], 1);
  assert.deepEqual(sample([], 0),null);
  assert.deepEqual(poseStats(rows,rows[2]).at(-1),null);
});

test("起止位置、逐帧和时间显示", () => {
  assert.equal(stepTime(rows,0,-1,3),0);
  assert.equal(stepTime(rows,1,-1,3),0);
  assert.equal(stepTime(rows,1.5,-1,3),1);
  assert.equal(stepTime(rows,1,1,3),2);
  assert.equal(stepTime(rows,2,1,3),3);
  assert.equal(clock(59.9999),"01:00.000");
});

test("系留端点与车机原点独立计算，缺帧不外推", () => {
  const ends = sample([[0,0,0,0,0,0,1,1], [1,0,0,0,2,0,1,1]],.5);
  assert.deepEqual(relative({drone:rows[0],car:rows[2],ends}),[4,0,Math.SQRT2,45]);
  assert.deepEqual(relative({drone:rows[1],car:null,ends:null}), [null,null,null,null]);
});
