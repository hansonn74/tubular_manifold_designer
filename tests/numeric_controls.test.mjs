import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {angleInput,lengthInput,editedNumber,azimuthInput} from '../src/numeric_controls.mjs';
import {STOCK_SWEEP} from '../src/geometry/stock.mjs';
const sweep=v=>angleInput(v,1,STOCK_SWEEP,STOCK_SWEEP);
test('angle fields use bounded whole degrees even for long decimals or excessive entries',()=>{
 assert.equal(sweep(65.00000000000001),65);
 assert.equal(sweep(65.7),66);
 assert.equal(sweep(1e25),78);
 assert.equal(sweep(-1e25),1);
 assert.equal(sweep(STOCK_SWEEP),78);
 assert.equal(sweep(NaN),78);
 assert.equal(angleInput(-134.001),-134);
 assert.equal(angleInput(10.9,0,10),10);
 assert.equal(angleInput(0.5,0,10),1);
 assert.equal(azimuthInput(468),108);
});
test('applying another field does not quantise the untouched exact fit',()=>{
 assert.equal(editedNumber(78,STOCK_SWEEP,sweep),STOCK_SWEEP);
 assert.equal(editedNumber(77,STOCK_SWEEP,sweep),77);
 assert.equal(editedNumber(76,76.02941961265796,sweep),76.02941961265796);
 assert.equal(editedNumber(77,76.02941961265796,sweep),77);
 assert.equal(editedNumber(83.9,83.9,lengthInput),83.9);
 assert.equal(editedNumber(84,83.98503168675646,lengthInput),83.98503168675646);
 assert.equal(editedNumber(84.1,83.98503168675646,lengthInput),84.1);
 assert.equal(editedNumber(NaN,76.02941961265796,sweep),76.02941961265796);
});
test('all static manifold angular controls have a one-degree step and integer bounds',()=>{
 const html=readFileSync(new URL('../manifold.html',import.meta.url),'utf8');
 const ids=['max_joint','piece_sweep','piece_roll','piece_mitre','piece_mitre_roll','mouth_tilt','mouth_yaw','radial_tilt','hose_twist_angle',...Array.from({length:3},(_,i)=>['bend_roll_'+i,'bend_roll_num_'+i]).flat()];
 for(const id of ids){const input=html.match(new RegExp('<input[^>]*id="'+id+'"[^>]*>'))?.[0];assert.ok(input,id);assert.match(input,/step="1"/,id);for(const a of ['min','max'])assert.match(input,new RegExp(a+'="-?\\d+"'),id);}
});
