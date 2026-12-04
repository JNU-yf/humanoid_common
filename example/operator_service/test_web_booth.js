"use strict";
const assert = require("node:assert/strict");
const {mount, matchStep} = require("../../clients/web/booth_scenes.js");
const nodes = new Map();
function node() { return {children: [], replaceChildren(...list) { this.children = list; }}; }
const get = id => { if (!nodes.has(id)) nodes.set(id, node()); return nodes.get(id); };
let actions = 0, spoken = 0;
const ui = mount(get, node, async step => {
    assert.equal(step.id, "intro"); actions++;
    return {data: {request: {sequence: actions}, booth_ticket: "ticket"}};
}, async () => { spoken++; throw new Error("未启用"); }, async seq => { assert.equal(seq, 2); return "retry"; });
const profile = {title: "机器人展台", steps: [{id: "intro", action: "wave", label: "开场"}]};
async function forumLifecycle() {
    const {mount} = require("../../clients/web/forum.js");
    const savedInterval = global.setInterval, savedNow = Date.now, savedOption = global.Option;
    let poll, now = 100, actions = [], cancels = 0, phase = "playing", seq = 0;
    global.setInterval = fn => { poll = fn; };
    global.Option = class { constructor(label, value) { this.value = value; } };
    Date.now = () => now;
    try {
        const program = {policy:"demo", interval_s:5, steps:["a","b"].map(action => ({action, label:action}))};
        const state = {policy:"demo", actions:["a","b"], request:{}, interaction:{}};
        const render = mount(get, async () => ({program, playback:{connected:true, sequence:seq,
            action:actions.at(-1), phase}}), async a => { actions.push(a); return {data:{request:{sequence:++seq}}}; },
            () => cancels++);
        render(true, state, false); await poll(); get("forum-step").selectedIndex = 0;
        await get("forum-loop").onclick();
        state.request = {sequence:seq, phase:"completed"}; state.interaction = {action:"a", phase:"FINISHED"};
        now += 8000; await poll(); assert.deepEqual(actions, ["a"]);
        phase = "finished"; await poll(); now += 4999; await poll(); assert.deepEqual(actions, ["a"]);
        now += 1; await poll(); assert.deepEqual(actions, ["a","b"]);
        get("forum-stop").onclick(); now += 9000; await poll(); assert.deepEqual(actions, ["a","b"]);
        assert.equal(cancels, 1);
        await get("forum-once").onclick(); state.request.sequence = seq; await poll();
        now += 9000; await poll(); assert.deepEqual(actions, ["a","b","a"]);
        await get("forum-loop").onclick(); render(false, state, false); render(true, state, false);
        state.request.sequence = seq; await poll(); now += 9000; await poll();
        assert.equal(actions.length, 4, "regaining control must not resume a loop");
    } finally { global.setInterval = savedInterval; Date.now = savedNow; global.Option = savedOption; }
}
async function main() {
    await forumLifecycle();
    const {finished} = require("../../clients/web/forum.js");
    const req = {sequence:12, phase:"completed"}, done = {action:"intro", phase:"FINISHED"};
    const sound = {sequence:12, action:"intro", connected:true, phase:"finished"};
    assert.equal(finished(12, "intro", req, done, sound), true);
    for (const change of [{sequence:11}, {action:"other"}, {connected:false}, {phase:"playing"}, {phase:"failed"}])
        assert.equal(finished(12, "intro", req, done, {...sound,...change}), false);
    assert.equal(finished(12, "intro", req, {...done,phase:"PLAYING"},sound),false);
    const steps = [{id:"one", aliases:["介绍 K3"]}, {id:"two", aliases:["打个招呼"]}];
    assert.equal(matchStep(steps, "介绍 ｋ３！")?.id, "one");
    for (const text of ["不要介绍 K3", "介绍 K3 然后打个招呼", "你是谁", ""]) assert.equal(matchStep(steps, text), null);
    assert.equal(matchStep([...steps, {id:"three", aliases:["介绍K3"]}], "介绍 K3"), null);
    ui.update({steps}, true, true, {});
    const grant = ui.grant();
    ui.update(undefined, false, false, {});
    ui.update({steps}, true, true, {});
    assert.equal(ui.route("介绍 K3", grant), false);
    assert.equal(actions, 0);
    const render = (phase, sequence, enabled = true) => ui.update(profile, true, enabled, {phase, sequence});
    ui.update(undefined, false, false, {}); assert.equal(get("booth-scenes").hidden, true);
    render("idle", 0, false); assert.equal(get("booth-actions").children[0].disabled, true);
    render("idle", 0);
    const button = get("booth-actions").children[0];
    await button.onclick(); await button.onclick();
    assert.equal(actions, 1); assert.equal(spoken, 0);
    render("rejected", 1); assert.equal(spoken, 0);
    await button.onclick(); render("accepted", 2);
    assert.equal(spoken, 0); render("completed", 2); render("completed", 2);
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(actions, 2); assert.equal(spoken, 1);
    assert.match(get("booth-status").textContent, /动作已确认.*讲解未发送/);
    await get("booth-retry").onclick(); assert.equal(spoken, 2); assert.equal(actions, 2);
    render("idle", 2); await button.onclick();
    ui.update(profile, false, false, {}); render("completed", 3);
    assert.equal(spoken, 2, "connection loss must not replay narration");
}
main().catch(error => { console.error(error); process.exitCode = 1; });
