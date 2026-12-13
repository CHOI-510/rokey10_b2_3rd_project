// Exercise the production JS service wrapper without a live rosbridge.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const crypto = require('node:crypto').webcrypto;
const path = require('node:path');
const source = fs.readFileSync(path.join(__dirname, '../../repair_web/web/app.js'), 'utf8');
const stored = new Map();
const sent = [];
function browser() {
  const dom = { textContent: '', classList: { add() {}, remove() {} } };
  const context = vm.createContext({
    URLSearchParams, crypto, setTimeout: () => 0, clearTimeout() {},
    location: { search: '' }, document: { getElementById: () => dom },
    localStorage: {
      getItem: key => stored.get(key), setItem: (key, id) => stored.set(key, id),
      removeItem: key => stored.delete(key),
    },
    ROSLIB: {
      Service: class {
        constructor(spec) { this.spec = spec; }
        callService(req, ok, error) { sent.push({ service: this.spec, req, ok, error }); }
      },
      ServiceRequest: function (req) { Object.assign(this, req); },
    },
  });
  new vm.Script(source); // Parse the entire deployed file.
  vm.runInContext(source.replace(/\nmain\(\);\s*$/, '\n') + '\nros = {isConnected: true};', context);
  return context;
}
const request = '{"items":[{"item":"part_A","count":1}],"workplace":"lift_1","robot_ids":[]}';
let tab = browser();
vm.runInContext(`call('work', ${request})`, tab);
assert.equal(sent[0].service.name, '/work/request_idempotent');
assert.equal(sent[0].service.serviceType, 'repair_interfaces/srv/IdempotentWorkRequest');
const id = sent[0].req.request_id;
assert.match(id, /^[0-9a-f]{32}$/);
sent[0].error('lost');
tab = browser(); // Page reload shares persistent storage.
vm.runInContext(`call('work', ${request})`, tab);
assert.equal(sent[1].req.request_id, id);
sent[1].ok({ accepted: true, task_id: 'T001' });
vm.runInContext(`call('work', ${request})`, tab);
assert.notEqual(sent[2].req.request_id, id);
sent[0].ok({ accepted: true, task_id: 'T001' });
vm.runInContext(`call('work', ${request})`, tab);
assert.equal(sent[3].req.request_id, sent[2].req.request_id);
console.log('PASS Web reply loss, reload, new submission and late acknowledgement');
