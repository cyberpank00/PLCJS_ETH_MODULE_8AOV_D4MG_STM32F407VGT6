#!/usr/bin/env node
// 8AOV factory calibration over Modbus TCP (TZ section 10).
// Node 18+, no dependencies.
//
//   node tools/calibrate.mjs status  --ip 169.254.x.y
//   node tools/calibrate.mjs calibrate --ip ... [--ch 0..7 | --all] [--serial N]
//   node tools/calibrate.mjs verify --ip ...          (0 / 5 / 10 V on every channel)
//
// For each channel the script enters service mode, sets DAC code 2765
// (~0.5 V) and 57000 (~10.3 V), asks for the multimeter reading at the
// channel terminals, stores both points, computes and checks the channel.
// Command 4 (save) runs once after all requested channels.
import net from 'node:net';
import readline from 'node:readline/promises';
import process from 'node:process';

const args = process.argv.slice(2);
const cmd = args[0] ?? 'status';
const opt = (name, def) => {
  const i = args.indexOf(`--${name}`);
  return i >= 0 ? args[i + 1] : def;
};
const IP = opt('ip', '192.168.1.10');
const PORT = Number(opt('port', '502'));
const UNIT = Number(opt('unit', '1'));

const HR = { KEY: 200, CH: 201, CODE: 202, SUM64: 203, UV: 205, CMD: 207, RESULT: 208, SERIAL: 209, DATE: 211 };
const KEY = 0xCA1B;
const RESULT_TEXT = ['OK', 'state', 'points missing', 'k_dac out of ±2 %', '|b_dac| > 50 mV',
  'k_adc out of ±5 %', '|b_adc| > 200 mV', 'Flash write failed', 'bad argument'];

class Modbus {
  constructor(sock) { this.sock = sock; this.tid = 1; this.buf = Buffer.alloc(0); this.waiters = []; 
    sock.on('data', (d) => { this.buf = Buffer.concat([this.buf, d]); this.pump(); }); }
  static connect(host, port) {
    return new Promise((res, rej) => { const s = net.connect(port, host, () => res(new Modbus(s))); s.once('error', rej); });
  }
  pump() {
    while (this.buf.length >= 7) {
      const len = this.buf.readUInt16BE(4);
      if (this.buf.length < 6 + len) return;
      const frame = this.buf.subarray(0, 6 + len);
      this.buf = this.buf.subarray(6 + len);
      const w = this.waiters.shift();
      if (w) w(frame);
    }
  }
  request(pdu) {
    const tid = this.tid++ & 0xFFFF;
    const h = Buffer.alloc(7);
    h.writeUInt16BE(tid, 0); h.writeUInt16BE(0, 2); h.writeUInt16BE(pdu.length + 1, 4); h.writeUInt8(UNIT, 6);
    return new Promise((res, rej) => {
      const t = setTimeout(() => rej(new Error('timeout')), 2000);
      this.waiters.push((f) => {
        clearTimeout(t);
        const fc = f[7];
        if (fc & 0x80) rej(new Error(`Modbus exception ${f[8]} (fc ${fc & 0x7F})`)); else res(f.subarray(7));
      });
      this.sock.write(Buffer.concat([h, pdu]));
    });
  }
  async read(fc, addr, n) {
    const p = Buffer.alloc(5); p[0] = fc; p.writeUInt16BE(addr, 1); p.writeUInt16BE(n, 3);
    const r = await this.request(p);
    return Array.from({ length: n }, (_, i) => r.readUInt16BE(2 + 2 * i));
  }
  hr(addr, n = 1) { return this.read(3, addr, n); }
  ir(addr, n = 1) { return this.read(4, addr, n); }
  async write(addr, values) {
    const v = Array.isArray(values) ? values : [values];
    const p = Buffer.alloc(6 + 2 * v.length);
    p[0] = 16; p.writeUInt16BE(addr, 1); p.writeUInt16BE(v.length, 3); p[5] = 2 * v.length;
    v.forEach((x, i) => p.writeUInt16BE(x & 0xFFFF, 6 + 2 * i));
    await this.request(p);
  }
  close() { this.sock.end(); }
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const s16 = (v) => (v > 32767 ? v - 65536 : v);
const u32 = (x) => [(x >>> 16) & 0xFFFF, x & 0xFFFF];

async function command(mb, c) {
  await mb.write(HR.CMD, c);
  for (let i = 0; i < 100; i++) {
    const [r] = await mb.hr(HR.RESULT);
    if (r !== 0xFFFF) return r;
    await sleep(50);
  }
  throw new Error('command timeout');
}

async function status(mb) {
  const mod = (await mb.ir(324))[0];
  const rb = (await mb.ir(300, 8)).map(s16);
  const act = (await mb.ir(308, 8)).map(s16);
  const st = await mb.ir(316, 8);
  const [dh, dl] = await mb.ir(327, 2);
  const [restarts] = await mb.ir(347);
  console.log(`module status 0x${mod.toString(16).padStart(4, '0')}, calibration date ${new Date(((dh << 16) | dl) * 1000).toISOString()}, DC/DC restarts ${restarts}`);
  for (let ch = 0; ch < 8; ch++) {
    console.log(`AO${ch}: set ${(act[ch] * 10 / 27648).toFixed(3)} V  readback ${(rb[ch] / 1000).toFixed(3)} V  status 0x${st[ch].toString(16)}`);
  }
}

async function calibrate(mb, rl) {
  const chans = args.includes('--all') ? [0, 1, 2, 3, 4, 5, 6, 7] : [Number(opt('ch', '0'))];
  await mb.write(HR.KEY, KEY);
  if ((await mb.hr(HR.KEY))[0] !== KEY) throw new Error('service mode refused');
  const serial = opt('serial');
  if (serial !== undefined) await mb.write(HR.SERIAL, u32(Number(serial)));
  await mb.write(HR.DATE, u32(Math.floor(Date.now() / 1000)));
  try {
    for (const ch of chans) {
      await mb.write(HR.CH, ch);
      for (const [point, code] of [[1, 2765], [2, 57000]]) {
        await mb.write(HR.CODE, code);
        await sleep(200);
        const txt = await rl.question(`AO${ch} point ${point} (code ${code}): multimeter reading, V = `);
        const uv = Math.round(Number(txt.replace(',', '.')) * 1e6);
        if (!Number.isFinite(uv)) throw new Error('not a number');
        await mb.write(HR.UV, u32(uv >>> 0));
        const r = await command(mb, point);
        if (r !== 0) throw new Error(`point ${point}: ${RESULT_TEXT[r] ?? r}`);
      }
      const r = await command(mb, 3);
      if (r !== 0) throw new Error(`AO${ch} rejected: ${RESULT_TEXT[r] ?? r}`);
      console.log(`AO${ch}: coefficients accepted`);
    }
    const r = await command(mb, 4);
    if (r !== 0) throw new Error(`save: ${RESULT_TEXT[r] ?? r}`);
    console.log('calibration saved');
  } catch (e) {
    await command(mb, 5).catch(() => {});
    throw e;
  } finally {
    await mb.write(HR.KEY, 0);
  }
}

async function verify(mb, rl) {
  for (const volts of [0, 5, 10]) {
    await mb.write(0, Array(8).fill(Math.round(volts * 2764.8)));
    await sleep(300);
    await rl.question(`All outputs at ${volts} V: check them with the multimeter (tolerance ±5 mV), Enter to continue `);
  }
  await mb.write(0, Array(8).fill(0));
}

const mb = await Modbus.connect(IP, PORT);
const rl = readline.createInterface({ input: process.stdin, output: process.stdout });
try {
  if (cmd === 'status') await status(mb);
  else if (cmd === 'calibrate') await calibrate(mb, rl);
  else if (cmd === 'verify') await verify(mb, rl);
  else console.log('usage: status | calibrate [--ch N | --all] [--serial N] | verify   (--ip, --port, --unit)');
} catch (e) {
  console.error(`error: ${e.message}`);
  process.exitCode = 1;
} finally {
  rl.close();
  mb.close();
}
