// Charge les moteurs dans Node.
const fs = require('fs'), path = require('path'), vm = require('vm');
function loadEV3(file) {
  const ctx = { console, Math, Float64Array, Uint8Array, Int16Array, Int32Array, Float32Array, Uint16Array, Map, Set, Array, Object, Number, String, Infinity, NaN, JSON, globalThis: null };
  ctx.globalThis = ctx;
  vm.createContext(ctx);
  vm.runInContext(fs.readFileSync(file, 'utf8'), ctx, { filename: file });
  return ctx.EV3;
}
function loadEM(file) {
  const ctx = { console, Math, window: {}, fetch: () => { throw new Error('no net'); }, setTimeout, Float32Array, Uint8Array, Int16Array, Int32Array, Float64Array, DataView, Map, Set, Array, Object, Number, String, JSON, Infinity, NaN, document: undefined };
  vm.createContext(ctx);
  vm.runInContext(fs.readFileSync(file, 'utf8'), ctx, { filename: file });
  return ctx.window.EM;
}
module.exports = { loadEV3, loadEM };
