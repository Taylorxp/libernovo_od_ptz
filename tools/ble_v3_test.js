/* 对照 BLE v3 协议文档，分别检查两个可离线部署的调试页。运行 node tools/ble_v3_test.js。 */
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const base = path.resolve(__dirname, '..');
const doc = fs.readFileSync(path.join(base, 'docs/PTZ_STAND_BLE_3AXIS.md'), 'utf8');
const frames = Array.from(doc.matchAll(/^(TX|RX)  (A5[ 0-9A-F]+)\r?$/gm));
assert.equal(frames.length, 100);

/* 从实际页面提取纯协议层，逐字节比对生成值和规范向量。 */
function checkPage(file) {
  const html = fs.readFileSync(path.join(base, 'tools', file), 'utf8');
  const core = html.match(/<script id="protocol-core">([\s\S]*?)<\/script>/)[1];
  const app = html.match(/<script id="app">([\s\S]*?)<\/script>/)[1];
  new vm.Script(app);
  const context = {};
  vm.runInNewContext(core, context);
  const p = context.BleDebugProtocol;
  p.selfTest();
  const limits = {1:382,2:16,4:382};
  const pieces = p.move({mask:3,mode:2,inputs:[[1000,100,0,0,-100,0,0],[2000,0,0,0,0,0,0]]});
  let tx = 0, rx = 0, fragments = 0;
  for (const [,direction,hex] of frames) {
    const bytes = p.parseHex(hex);
    const f = direction === 'RX' ? p.decode(bytes) : p.unpack(bytes);
    const b = Buffer.from(f.body);
    let body = f.body;
    if (direction === 'TX') {
      tx++;
      assert.throws(() => p.decode(bytes));
      if (f.cmd === p.C.MOVE) {
        const mode = b[0], mask = f.mask;
        const inputs = p.axes(mask).map((_, i) => mode === 1 ? b.readInt32LE(6 + 4*i) :
          mode === 3 ? b.readInt16LE(5 + 2*i) : 0);
        if (mode === 2) {
          body = pieces[b.readUInt16LE(3) / 24];
          fragments++;
        } else {
          body = p.move({mode, mask, limits, inputs, relative:b[1] === 1,
            ms:mode === 1 ? b.readUInt32LE(2) : mode === 3 ? b.readUInt32LE(1) : 0})[0];
        }
      }
      if (f.cmd === p.C.UPDATE) {
        const group = {mask:f.mask,mode:b[0],limits};
        const values = p.axes(f.mask).map((_, i) => b[0] === 3 ? b.readInt16LE(5 + i*2) : b.readInt32LE(5 + i*4));
        body = [b[0], ...p.u32(b.readUInt32LE(1)), ...p.values(group, values)];
      }
    } else {
      rx++;
      if (f.cmd === p.D.RESULT) body = [f.original,f.phase,f.reason,f.cause];
      if (f.cmd === p.D.STATE) body = f.axes.flatMap(a => [...p.i32(a.angle ?? 0), ...p.u32(a.owner), a.state]);
      if (f.kind === 1) body = [1,f.major,f.trackMask,f.points,...f.values.flatMap(p.u16)];
      if (f.kind === 2) body = [2,f.state,f.mode,f.group,f.flags,f.fault,...p.u32(f.owner),...p.i32(f.target ?? 0),
        ...p.i32(Math.round((f.speed ?? 0)*1000)),...p.u16(f.limit),...p.u32(f.remaining ?? 0),...p.u32(f.sample)];
    }
    assert.equal(p.hex(p.encode(f, body)), hex);
    bytes[bytes.length - 1] ^= 1;
    assert.throws(() => p.unpack(bytes));
  }
  assert.equal(tx,46);
  assert.equal(rx,54);
  assert.equal(fragments,4);
  const max = p.move({mode:2,mask:7,inputs:Array.from({length:8}, (_, i) => [i+1,...Array(9).fill(0)])});
  assert.equal(max.length,14);
  assert.equal(max.flatMap(chunk => chunk.slice(5)).length,321);
  assert.throws(() => p.move({mode:4,mask:5}));
  assert.throws(() => p.move({mode:3,mask:3,limits,ms:0,inputs:[1,17]}));
  assert.throws(() => p.move({mode:3,mask:1,limits,ms:0,inputs:[0]}));
  assert.throws(() => p.move({mode:2,mask:1,inputs:[[100,0,0,1]]}));
  assert.throws(() => p.move({mode:2,mask:1,inputs:[[100,0,0,0],[99,1,0,0]]}));
  assert.throws(() => p.i32(2147483648));
  const recover = p.decode(p.parseHex('A5 D0 0B 34 12 5B 00 00 00 01 C7 02 00 00 BC'));
  assert.equal(recover.original, p.C.RECOVER);
  assert.equal(recover.phase, 2);
  assert.equal(p.hex(p.encode({cmd:p.C.RECOVER,sid:4660,id:91,mask:1})), 'A5 C7 07 34 12 5B 00 00 00 01 89');
  console.log('%s passed: %d TX, %d RX, %d maximum-size fragments, C7 recover', file, tx, rx, max.length);
  return core;
}
/* 执行页面自己的收发、调度和状态机。只替换 DOM、单调时钟和蓝牙写端，无第三方依赖。 */
function controller(file) {
  const html = fs.readFileSync(path.join(base, 'tools', file), 'utf8');
  const app = html.match(/<script id="app">([\s\S]*?)<\/script>/)[1];
  const core = html.match(/<script id="protocol-core">([\s\S]*?)<\/script>/)[1];
  const nodes = new Map();
  const writes = [], timers = [];
  let now = 100, send = () => Promise.resolve();
  /* 空白节点只用于页面字段读写，运动输入默认设为 1。 */
  function node(id) {
    if (!nodes.has(id)) nodes.set(id, {value:'1', checked:false});
    return nodes.get(id);
  }
  const context = {window:{}, document:{getElementById:node}, performance:{now:() => now},
    setTimeout:(fn, delay) => delay ? timers.push(fn) : queueMicrotask(fn),
    write:bytes => { writes.push(context.window.BleDebugProtocol.unpack(bytes)); return send(); }};
  vm.runInNewContext(core, context);
  const init = app.indexOf('  makeCards();');
  assert.ok(init > 0);
  vm.runInNewContext(app.slice(0, init) + `
    tx = write;
    rx = {};
    window.test = {open, start, stop, close, tick, heartbeat, update, reset, blocked, requests, queries, archive,
      setLimit, recover, details, renderAxis, records, query, unknown, limitPending, ready, sendNotification(bytes) {
        rx.value = bytes;
        receive({target:rx});
      }};
  })();`, context);
  const p = context.window.BleDebugProtocol;
  const appTest = context.window.test;
  /* 按真实帧进入 receive，防止绕过编号和会话检查。 */
  function notify(header, body) {
    appTest.sendNotification(p.encode({sid:7,...header}, body));
  }
  /* D0 按发送时真实编号关联，允许测试 STOP 的实际范围。 */
  function result(r, phase, fields = {}) {
    notify({cmd:p.D.RESULT, id:r.id, mask:fields.mask ?? r.mask, sid:fields.sid ?? 7},
      [r.cmd,phase,fields.reason || 0,fields.cause || 0]);
  }
  /* 从微任务队列等待串行写完成。 */
  const flush = () => new Promise(resolve => setImmediate(resolve));
  /* D1 的心跳回显和可选运动占用。 */
  function state(beat, owners = [0,0,0]) {
    notify({cmd:p.D.STATE,id:beat,mask:7}, owners.flatMap(id => [...p.i32(0), ...p.u32(id), id ? 2 : 0]));
  }
  /* D2 单轴详情。 */
  function axis(id, bit, limit) {
    notify({cmd:p.D.DETAIL,id,mask:bit},
      [2,0,0,0,49,0,...p.u32(0),...p.u32(0),...p.u32(0),...p.u16(limit),...p.u32(0),...p.u32(0)]);
  }
  /* 完整 OPEN、首心跳、能力、三轴查询。 */
  async function handshake() {
    appTest.open();
    result(writes.at(-1), 2);
    notify({cmd:p.D.DETAIL,id:1,mask:7},
      [1,3,3,8,...[250,1000,1000,500,321,1,3000,1,21,1,3000].flatMap(p.u16)]);
    await flush();
    assert.equal(writes[1].cmd,p.C.BEAT);
    state(1);
    for (const r of writes.slice(2)) axis(r.id,r.mask,r.mask === 2 ? 16 : 382);
    assert.equal(appTest.details.size,3);
    assert.ok(appTest.ready());
  }
  /* 启动并确认一组，后续断言直接观察原请求。 */
  async function move(mask, mode = 3) {
    const item = appTest.start({mask,mode,ms:0,inputs:p.axes(mask).map(() => 1)});
    await flush();
    result(item,1);
    assert.ok(item.accepted);
    return item;
  }
  return {...appTest, p, node, notify, result, writes, flush, axis, state, handshake, move, timers,
    setWriter:fn => { send = fn; }, advance:ms => { now += ms; }};
}

/* 含空闲在内的 15 种三轴占用组合，各自遍历 7 种停止掩码。 */
async function checkMasks(file) {
  const sets = [[1],[2],[4],[3],[5],[6],[7],[1,2],[1,4],[2,4],[3,4],[5,2],[6,1],[1,2,4],[]];
  const c = controller(file);
  await c.handshake();
  for (const groups of sets) {
    for (let mask = 1; mask <= 7; ++mask) {
      const items = [];
      for (const group of groups) items.push(await c.move(group));
      c.stop(mask);
      const stop = c.writes.at(-1);
      const hit = items.filter(r => r.mask & mask);
      const actual = hit.reduce((bits,r) => bits | r.mask,0);
      assert.equal(c.blocked(),mask | actual);
      c.heartbeat();
      await c.flush();
      const keep = Buffer.from(c.writes.at(-1).body);
      assert.deepEqual(Array.from({length:keep.length/4}, (_,i) => keep.readUInt32LE(i*4)),
        items.filter(r => !(r.mask & mask)).map(r => r.id));
      for (const r of hit) c.result(r,5,{reason:23,cause:r.mask & mask});
      assert.equal(c.blocked(),mask | actual);
      c.result(stop,2,{mask:actual});
      assert.equal(c.blocked(),0);
      for (const r of items) if (!r.final) c.result(r,2);
    }
  }
}

/* 在写入尚未结束时排 STOP，随后模拟传输拒绝和关闭。 */
async function checkWrites(file) {
  for (const kind of ['heartbeat','sample','manual','close','fragment']) {
    const c = controller(file);
    await c.handshake();
    const roll = await c.move(4);
    const group = kind === 'fragment' ? null : await c.move(3,4);
    let fail;
    c.setWriter(() => new Promise((_,reject) => { fail = reject; }));
    if (kind === 'heartbeat') c.heartbeat();
    else if (kind === 'fragment') c.start({mode:2,mask:3,inputs:[[100,0,0,0,0,0,0],[200,0,0,0,0,0,0]]});
    else c.update(group);
    if (kind !== 'sample') c.stop(kind === 'manual' ? 7 : 2);
    if (kind === 'close') c.close(false);
    c.setWriter(() => Promise.resolve());
    fail(new Error('mock write rejected'));
    await c.flush();
    const stop = c.writes.at(kind === 'close' ? -2 : -1);
    assert.equal(stop.cmd,c.p.C.STOP);
    assert.equal(stop.mask,kind === 'manual' ? 7 : kind === 'sample' ? 3 : 2);
    if (kind === 'close') assert.equal(c.writes.at(-1).cmd,c.p.C.SESSION);
    if (kind !== 'manual' && kind !== 'close') {
      c.heartbeat();
      await c.flush();
      assert.equal(Buffer.from(c.writes.at(-1).body).readUInt32LE(),roll.id);
      assert.ok(c.ready());
    }
  }
}

/* 写入永久挂起时 CLOSE 不能掩盖回显超时，旧 STOP 禁止跨代发送。 */
async function checkBlockedWrite(file) {
  const c = controller(file);
  await c.handshake();
  const group = await c.move(3,4);
  let release;
  c.setWriter(() => new Promise(resolve => { release = resolve; }));
  c.update(group);
  c.stop(7);
  c.close(false);
  c.advance(1000);
  c.tick();
  assert.ok(c.archive.some(r => r.cmd === c.p.C.STOP && r.phase.includes('未确认')));
  assert.equal(group.phase,'UNKNOWN');
  const count = c.writes.length;
  c.reset();
  release();
  await c.flush();
  assert.equal(c.writes.length,count);
}

/* 不同原号、迟到结果、部分停机失败、断连归档均须相互隔离。 */
async function checkResults(file) {
  const c = controller(file);
  await c.handshake();
  const group = await c.move(3);
  c.stop(2);
  await c.flush();
  const first = c.writes.at(-1);
  c.stop(7);
  await c.flush();
  const second = c.writes.at(-1);
  c.unknown(c.requests.get(second.id));
  c.result(first,2,{mask:3});
  c.result(group,5,{reason:23,cause:2});
  c.result(group,1);
  assert.equal(group.phase,'CANCELLED');
  assert.equal(c.blocked(),7);
  c.query(3,second.id);
  assert.throws(() => c.query(3,second.id));
  c.result(c.writes.at(-1),3,{reason:6});
  assert.equal(c.blocked(),7);
  await c.flush();
  c.query(3,second.id);
  c.result(second,4,{reason:25,cause:2,mask:3});
  assert.equal(c.blocked(),2);
  await c.flush();
  c.stop(2);
  c.result(c.writes.at(-1),2,{mask:0});
  assert.equal(c.blocked(),0);
  const independent = await c.move(4);
  c.reset();
  c.records();
  assert.ok(c.archive.some(r => r.id === independent.id && r.phase === 'UNKNOWN'));
  assert.equal(c.requests.size,0);
  assert.ok(!c.node('records').innerHTML.includes('data-query'));
}

/* 写限速漏详情时只允许查询，不得按旧缓存继续调速。 */
async function checkLimits(file) {
  const c = controller(file);
  await c.handshake();
  c.setLimit(2,5);
  const write = c.writes.at(-1);
  c.result(write,2);
  await c.flush();
  c.axis(0,2,16);
  const speed = () => c.start({mode:3,mask:2,ms:0,inputs:[10]});
  assert.throws(speed);
  c.advance(501);
  c.tick();
  await c.flush();
  const query = c.writes.at(-1);
  assert.equal(query.cmd,c.p.C.QUERY);
  assert.equal(query.mask,2);
  c.axis(query.id,2,5);
  c.axis(write.id,2,16);
  assert.equal(c.details.get(2).limit,5);
  assert.throws(speed);
  c.renderAxis(2);
  assert.match(c.node('detail2').textContent,/快照/);
  c.state(2,[0,99,0]);
  c.renderAxis(2);
  assert.match(c.node('detail2').textContent,/刷新/);
  c.advance(999);
  c.tick();
  await c.flush();
  c.state(2,[0,99,0]);
  assert.ok(c.ready());
  c.advance(1);
  c.tick();
  assert.ok(!c.ready());
}

/* C7 恢复只发送轴掩码，收到 DONE 即结束本事务，最终状态由轴详情确认。 */
async function checkRecover(file) {
  const c = controller(file);
  await c.handshake();
  c.recover(7);
  await c.flush();
  const wire = c.writes.at(-1);
  assert.equal(wire.cmd,c.p.C.RECOVER);
  assert.equal(wire.mask,7);
  assert.equal(wire.body.length,0);
  c.result(wire,2);
  assert.equal(c.requests.get(wire.id).phase,'DONE');
  assert.throws(() => c.recover(0));
  assert.throws(() => c.recover(8));
}

/* 新 STOP 先确认时，旧事务后到的失败仍展示，但不能重新锁住已经确认的范围。 */
async function checkOutOfOrder(file) {
  const c = controller(file);
  await c.handshake();
  const group = await c.move(3);
  c.stop(2);
  await c.flush();
  const older = c.writes.at(-1);
  c.stop(7);
  await c.flush();
  c.result(c.writes.at(-1),2,{mask:0});
  c.result(older,4,{mask:3,cause:2,reason:25});
  c.result(group,4,{reason:25,cause:2});
  assert.equal(c.blocked(),0);
  assert.equal(c.requests.get(older.id).phase,'FAILED');
  c.setLimit(2,8);
  const rejected = c.writes.at(-1);
  c.result(rejected,3,{reason:2});
  await c.flush();
  assert.equal(c.details.get(2).limit,16);
  assert.equal(c.limitPending.size,0);
  c.setLimit(2,9);
  const changed = c.writes.at(-1);
  c.axis(changed.id,2,9);
  c.result(changed,2);
  assert.equal(c.details.get(2).limit,9);
  assert.equal(c.limitPending.size,0);
  // 同次订阅 CLOSE 之后重开，事务高水位保留。
  await c.flush();
  c.close(false);
  await c.flush();
  const close = c.writes.at(-1);
  c.result(close,2);
  c.open();
  const open = c.writes.at(-1);
  assert.ok(open.id > close.id);
  c.result(open,2,{sid:8});
  assert.ok(c.archive.some(r => r.id === older.id && r.phase === 'FAILED'));
  assert.equal(c.blocked(),0);
}

/* 桌面编排只允许当前组和明确全停中断动作，下一阶段不自动恢复被停轴。 */
async function checkChoreo() {
  const c = controller('ble_debug.html');
  await c.handshake();
  c.node('choreoHoldMs').value = '0';
  const running = c.node('btnBabyCharge').onclick();
  const step = c.writes.at(-1);
  assert.equal(step.mask,3);
  c.result(step,1);
  await c.flush();
  c.stop(4);
  assert.ok(!c.requests.get(step.id).stopping);
  c.result(step,2);
  c.timers.shift()();
  await running;
  assert.equal(c.writes.filter(f => f.cmd === c.p.C.MOVE).length,1);
  await c.flush();
  const active = c.node('btnBabyCharge').onclick();
  await c.flush();
  await c.node('btnChoreoStop').onclick();
  assert.equal(c.writes.at(-1).mask,3);
  c.timers.shift()();
  await active;
}

/* 两个入口分别走同一套故障注入用例。 */
async function main() {
  const files = ['ble_debug.html','ble_debug_ios.html'];
  assert.equal(checkPage(files[0]),checkPage(files[1]));
  for (const file of files) {
    await checkMasks(file);
    await checkWrites(file);
    await checkBlockedWrite(file);
    await checkResults(file);
    await checkLimits(file);
    await checkOutOfOrder(file);
    await checkRecover(file);
    console.log('%s passed: 105 stop combinations, queue errors, result locks, limits, snapshots, C7 recover',file);
  }
  await checkChoreo();
  console.log('Desktop choreography isolation passed');
}
main().catch(error => { console.error(error); process.exitCode = 1; });
