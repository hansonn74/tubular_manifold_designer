import test from 'node:test';import assert from 'node:assert/strict';import {fitRoute} from '../src/geometry/route_fit.mjs';
import {CLR} from '../src/geometry/stock.mjs';
test('right angle fit',()=>{const p=fitRoute([[0,0,0],[100,0,0],[100,100,0]]);assert.equal(p.length,3);assert.ok(Math.abs(p[0].length-(100-CLR))<1e-7);assert.ok(Math.abs(p[1].sweep-90)<1e-7);assert.ok(Math.abs(p[2].length-(100-CLR))<1e-7);});
test('short segment rejected',()=>assert.throws(()=>fitRoute([[0,0,0],[30,0,0],[30,100,0]])));
test('straight route',()=>assert.equal(fitRoute([[0,0,0],[100,0,0]]).length,1));
