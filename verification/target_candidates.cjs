// Unconfirmed detections must never be offered as selectable scene positions.
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const source = fs.readFileSync(path.join(__dirname, '../dashboard/dashboard.js'), 'utf8');
const body = source.match(/function partitionTargets\(items\) \{[\s\S]*?\n\}/)?.[0];
assert.ok(body, 'Separate positioned targets from unconfirmed detection candidates');
const sandbox = {};
vm.runInNewContext(`const isPoint = p => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite);
${body}; this.partition = partitionTargets;`, sandbox);
const items = [
  {id:'cup',status:'needs_calibration',geometry:{target:[1,2,3]}},
  {id:'case',status:'unlocalized',views:['002.jpg']},
  {id:'bad',geometry:{target:[NaN,2,3]}},
  {id:'legacy',geometry:{target:[2,3,4]}},
  {id:'unconfirmed_with_stale_point',status:'unlocalized',geometry:{target:[1,2,3]}}
];
const result = sandbox.partition(items);
assert.deepEqual(Array.from(result.located, item => item.id), ['cup','legacy']);
assert.deepEqual(Array.from(result.unconfirmed, item => item.id), ['case','bad','unconfirmed_with_stale_point']);
assert.equal(sandbox.partition([]).located.length, 0);
console.log('Target candidate separation: 3 checks passed');
