const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const context = vm.createContext({});
vm.runInContext(fs.readFileSync('dashboard/screen_awake.js', 'utf8') + '\nthis.ScreenAwake = ScreenAwake;', context);
const ScreenAwake = context.ScreenAwake;
function fixture(request) {
  let visible;
  const doc = {visibilityState:'visible', addEventListener:(_, f)=>{visible=f;}};
  const messages = [];
  const controller = new ScreenAwake({wakeLock:{request}}, doc, text=>messages.push(text));
  return {controller, doc, messages, visible:()=>visible()};
}
(async () => {
  let requests = 0, releases = 0;
  const lock = {release:async()=>{releases++;}, addEventListener:()=>{}};
  const f = fixture(async type=>{assert.equal(type,'screen');requests++;return lock;});
  await f.controller.update(true); await f.controller.update(true);
  assert.equal(requests,1);
  await f.controller.update(false);
  assert.equal(releases,1);
  f.doc.visibilityState='hidden'; await f.controller.update(true);
  assert.equal(requests,1); // No attempt to sustain operation in the background.
  f.doc.visibilityState='visible'; f.visible(); await new Promise(setImmediate);
  assert.equal(requests,2);
  await f.controller.update(false);

  let resolve;
  const g=fixture(()=>new Promise(r=>{resolve=r;}));
  const pending=g.controller.update(true);
  await g.controller.update(false); resolve(lock); await pending;
  assert.equal(g.controller.lock,null); // Completion while stopped releases late grants.
  assert.equal(releases,3);

  let failures=0;
  const h=fixture(async()=>{failures++;throw new Error('denied');});
  await h.controller.update(true); await h.controller.update(true);
  assert.equal(failures,1);
  assert.match(h.messages.at(-1),/无法保持屏幕常亮/);
  console.log('screen wake tests passed');
})().catch(error=>{console.error(error);process.exitCode=1;});
