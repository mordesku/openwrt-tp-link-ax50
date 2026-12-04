const fs = require('fs');
const assert = require('assert/strict');
const source = fs.readFileSync(require('path').join(__dirname, '../../target/linux/lantiq/xrx500/base-files/www/luci-static/resources/view/network/ax50_ports.js'), 'utf8');
const original = {
  br: {'.name':'br', '.type':'device',name:'br-lan',type:'bridge',ports:['lan1','lan2','lan3','lan4']},
  lan: {'.name':'lan','.type':'interface',device:'br-lan'},
  wan: {'.name':'wan','.type':'interface',device:'wan',proto:'dhcp'},
  wan6: {'.name':'wan6','.type':'interface',device:'wan',proto:'dhcpv6',auto:'0',disabled:'1'}
};
let state = structuredClone(original);
const uci = {
  get:(pkg,sid,key)=>key == null ? state[sid]?.['.type'] : state[sid]?.[key],
  sections:(pkg,type)=>Object.values(state).filter(s=>s['.type']===type),
  set:(pkg,sid,key,value)=>state[sid][key]=value,
  unset:(pkg,sid,key)=>delete state[sid][key],
  add:(pkg,type,sid)=>state[sid]={'.name':sid,'.type':type},
  remove:(pkg,sid)=>{ assert.ok(state[sid], 'Do not delete an absent UCI section'); delete state[sid]; }
};
const page = new Function('view','form','uci','rpc','L','_',source)(
  {extend:x=>x},{},uci,{declare:()=>()=>Promise.resolve({})},
  {toArray:v=>Array.isArray(v)?v:v?String(v).split(/\s+/):[]},s=>s);
page.setRole('lan');
assert.equal(page.getRole(),'lan');
assert.deepEqual(state.br.ports,['lan1','lan2','lan3','lan4','wan']);
assert.equal(state.wan.disabled,'1');
assert.equal(state.wan6.disabled,'1');
const once=structuredClone(state);
page.setRole('lan');
assert.deepEqual(state,once,'Repeated save must preserve original settings');
page.setRole('wan');
assert.deepEqual(state,original,'Restore missing keys and explicitly disabled WAN6');
state.br.ports.push('wan');
state.wan.auto='0'; state.wan.disabled='1';
page.setRole('wan');
assert.deepEqual(state.br.ports,original.br.ports,'Manually configured bridge must also restore');
assert.equal(state.wan.auto,undefined);
assert.equal(state.wan.disabled,undefined);
state=structuredClone(original);
state.wan.device='wan.35';
const custom=structuredClone(state);
assert.throws(()=>page.setRole('lan'),/Custom WAN/);
assert.deepEqual(state,custom,'Unsupported VLAN config must remain untouched');
assert.throws(()=>page.setRole('bad'));
console.log('PASS: LAN membership, WAN/WAN6 disable, repeat save, exact restore, custom VLAN rejection');
