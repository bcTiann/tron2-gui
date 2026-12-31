// Render the mobile controller with synthetic feedback only.
const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const script = fs.readFileSync(path.join(__dirname, "../src/tron2_pose_studio/station/mobile.js"), "utf8");

test("camera startup, telemetry and route details respect manual chassis and lift visibility", () => {
  const nodes = new Map(), sent = [];
  const element = () => ({
    hidden:false, validity:{valid:true}, style:{setProperty(){}}, classList:{add(){}, remove(){}, toggle(){}},
    setAttribute(k,v){ this[k] = v; }, before(el){ nodes.set(el.id, el); },
    addEventListener(k,fn){ this[k] = fn; }, querySelector:() => element(),
  });
  function get(id) {
    if (!nodes.has(id)) nodes.set(id, element());
    return nodes.get(id);
  }
  const steps = [-10,-1,1,10].map(mm=>({dataset:{mm}}));
  const kinds = ["position","velocity"].map(kind=>({...element(),dataset:{kind}}));
  const context = {
    config:{liftTravel:611},
    get, all:s=>s==="#pfSteps button" ? steps : s==="#pfKinds button" ? kinds : [], bi:s=>s, window:element(), lifecycle:new AbortController(),
    document:{...element(), createElement:element}, host:{append(el){ nodes.set(el.id, el); }},
    send:(key,value)=>sent.push([key,JSON.parse(JSON.stringify(value))]),
  };
  vm.runInNewContext(script,context);
  const panel = get("platformPanel"), tab = get("platformTab"), {draw} = context.mobilePanel;
  function visible(expected) {
    assert.equal(panel.hidden,!expected);
    assert.equal(tab["aria-expanded"],String(expected));
  }
  const robot = {current:"robot", robotAvailable:true, cameraAvailable:true, generation:1,
    mobile:{control:{ready:true}, base:{status:"ok",vx:0.12}, lift:{status:"ok",mm:220,travel:500}}};
  const lift = robot.mobile.lift, submit = get("pfSend"), input = get("pfTarget");
  for (const el of [input,get("pfTime"),get("pfSlider")]) {
    Object.defineProperty(el,"valueAsNumber",{get(){return this.value ? +this.value : NaN;}});
    el.reportValidity = () => true;
  }
  get("pfTime").value = "2000";
  robot.mobile.control.serial = 3;
  draw({current:"none",generation:0});
  get("pfToLift").onclick();
  assert.equal(get("pfSlider").max,"611");
  steps[0].onclick();
  assert.deepEqual(sent.pop(),["view",["liftTarget",0,601]]);
  assert.equal(submit.disabled,true);
  visible(true);
  draw(robot);
  visible(true);
  assert.equal(get("pfVX").textContent,"0.120");
  assert.equal(get("pfHeight").textContent,"220.0 mm");
  // A controller without a height sample must not leave a command armed on recovery.
  assert.equal(input.value,"220");
  assert.equal(get("pfSlider").max,"500");
  get("pfSlider").value = "250";
  get("pfSlider").oninput();
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,250]]);
  assert.equal(input.value,"250");
  submit.onclick();
  assert.match(submit.textContent, /250 mm/);
  robot.mobile.lift = {status:"empty"};
  draw(robot);
  assert.equal(submit.disabled,true);
  assert.match(get("pfNote").textContent,/fail_no_data/);
  assert.equal(get("pfVX").textContent,"0.120");
  assert.equal(get("pfHeight").textContent,"— mm");
  robot.mobile.lift = lift;
  draw(robot);
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,null]]);
  assert.equal(submit.disabled,true);
  steps[3].onclick();
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,230]]);
  assert.equal(submit.disabled,false);
  assert.match(submit.textContent,/Review/);
  assert.doesNotMatch(get("pfNote").textContent,/fail_no_data/);
  assert.deepEqual(sent,[]);
  get("indicator").click?.();
  get("info").hidden = false;
  visible(true);
  assert.equal(get("pfBaseGroup").hidden,true);
  get("pfMatch").onclick();
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,null]]);
  assert.equal(input.value,"220");
  input.value = "140";
  input.oninput();
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,140]]);
  submit.onclick();
  assert.deepEqual(sent,[]);
  submit.onclick();
  const [channel,op] = sent.pop();
  assert.equal(channel,"mobile");
  assert.equal(op.op,"position");
  assert.deepEqual(op.data,{position:140,duration:2000});
  robot.mobile.control.serial++;
  lift.mm = 170;
  draw(robot);
  assert.equal(input.value,"140");
  assert.match(get("pfDelta").textContent,/↓ 30/);
  lift.mm = 140;
  draw(robot);
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,null]]);
  steps[1].onclick();
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,139]]);
  kinds[1].onclick();
  assert.deepEqual(sent.pop(),["view",["liftTarget",1,null]]);
  assert.equal(get("pfPosition").hidden,true);
  get("pfToBase").onclick();
  assert.equal(get("pfLiftGroup").hidden,true);
  assert.equal(get("pfBody").scrollTop,0);
  assert.deepEqual(sent,[]);
  get("pfClose").onclick();
  draw({...robot,generation:2});
  visible(false);
  tab.onclick();
  draw(robot);
  visible(true);
  assert.equal(get("info").hidden,false);
  assert.deepEqual(sent.map(([channel,v])=>[channel,v.op]),[["mobile","cancel"]]);
});

test("direct stop stays visible with the panel collapsed, pairing is optional", () => {
  const nodes = new Map(), calls = [];
  const element = () => ({
    hidden:false, validity:{valid:true}, style:{setProperty(){}}, classList:{add(){}, remove(){}, toggle(){}},
    setAttribute(k,v){ this[k] = v; }, before(el){ nodes.set(el.id, el); },
    addEventListener(){}, querySelector:() => element(),
  });
  const get = id => {
    if (!nodes.has(id)) nodes.set(id, element());
    return nodes.get(id);
  };
  const context = {
    config:{liftTravel:611}, get, all:()=>[], bi:s=>s, window:element(), lifecycle:new AbortController(),
    document:{...element(), createElement:element}, host:{append(el){ nodes.set(el.id, el); }},
    send:(key,value)=>calls.push([key,value.op]),
  };
  vm.runInNewContext(script, context);
  const robot = {current:"robot", robotAvailable:true, cameraAvailable:true, generation:1,
    mobile:{control:{ready:true, paired:false},base:{status:"ok"}}};
  context.mobilePanel.draw(robot);
  get("pfClose").onclick();
  assert.equal(get("pfStopBase").hidden, false);
  get("pfStopBase").onpointerdown({button:0});
  get("pfStopBase").onclick({detail:1});
  assert.deepEqual(calls, [["mobile","cancel"],["mobile","stop"]]);
  assert.equal(get("pfAuthority").hidden,true);
  robot.mobile.control = {ready:true, paired:true, sender:"unconfirmed"};
  context.mobilePanel.draw(robot);
  assert.match(get("pfAuthority").textContent, /未确认自动控制停止/);
  robot.current = "none";
  robot.mobile.control = {ready:false};
  context.mobilePanel.draw(robot);
  assert.equal(get("pfStopBase").disabled,true);
});
