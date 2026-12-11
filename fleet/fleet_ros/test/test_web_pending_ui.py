"""Executes actual embedded panel JavaScript with fake DOM/fetch, no network."""
import ast
import json
import shutil
import subprocess
from pathlib import Path

import pytest

SOURCE = Path(__file__).resolve().parents[1] / 'fleet_ros' / 'web_server.py'
NODE = shutil.which('node')


def run_panel(scenario: str) -> None:
    """Runs the shipped script in an isolated Node VM and asserts UI transitions."""
    tree = ast.parse(SOURCE.read_text())
    html = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.AnnAssign)
                and isinstance(n.target, ast.Name) and n.target.id == 'INDEX_HTML')
    script = html.split('<script>', 1)[1].split('</script>', 1)[0]
    harness = r'''
const vm = require('node:vm');
const assert = require('node:assert/strict');
const elements = new Map(), intervals = [], replies = [], requests = [];
function element(id) {
  if (!elements.has(id)) elements.set(id, {textContent:'', className:'', disabled:false,
    style:{}, classList:{add(){},remove(){}}, addEventListener(){}, getContext(){return {};}});
  return elements.get(id);
}
const context = vm.createContext({console, AbortSignal,
  document:{getElementById:element, querySelectorAll:()=>[]},
  window:{addEventListener(){}},
  setInterval:(fn,ms)=>intervals.push({fn,ms}),
  fetch:async (url, options)=>{
    requests.push({url,options});
    const reply = replies.shift();
    if (!reply) throw Error('No fake response');
    return {ok:true,json:async()=>typeof reply === "function" ? await reply() : reply};
  },
});
vm.runInContext(SCRIPT, context);
vm.runInContext('drawArena=()=>{}; renderCubesList=()=>{};', context);
const state = ()=>vm.runInContext('({autoEnabled,localStop,stopLatched,controlToken})',context);
const call = code=>vm.runInContext(code,context);
const poll = ()=>intervals.find(i=>i.ms===250).fn();
const status = extra=>({robot_name:'phineas', cubes:[], pose_lost:false,
  control_token:'new', stop_latched:true, auto_enabled:false, mode_pending:true, ...extra});
(async()=>{SCENARIO})().catch(error=>{console.error(error);process.exitCode=1;});
'''.replace('SCRIPT', json.dumps(script)).replace('SCENARIO', scenario)
    result = subprocess.run(
        [NODE, '-'], input=harness, text=True, capture_output=True, timeout=10, check=False
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(NODE is None, reason='Node runtime unavailable; no installation allowed')
def test_pending_ack_does_not_claim_auto_and_stop_stays_available():
    run_panel('''
      replies.push(status({})); await call('enableMode(true)');
      assert.equal(state().autoEnabled,false);
      assert.equal(state().localStop,true);
      assert.match(element('stopFeedback').textContent,/pending|awaiting/i);
      assert.equal(element('stopBtn').disabled,false);
      replies.push(status({control_token:'stopped',mode_pending:false}));
      await call('sendStop()');
      assert.equal(requests.at(-1).url,'/api/stop');
      assert.equal(state().controlToken,'stopped');
    ''')


@pytest.mark.skipif(NODE is None, reason='Node runtime unavailable; no installation allowed')
def test_manual_owner_ack_unlocks_only_after_poll_and_rejection_is_visible():
    run_panel('''
      replies.push(status({})); await call('enableMode(false)');
      replies.push(status({mode_pending:false,stop_latched:false,mode_result:'ready'}));
      await poll();
      assert.equal(state().localStop,false);
      assert.equal(state().autoEnabled,false);
      replies.push(status({})); await call('enableMode(true)');
      replies.push(status({mode_pending:false,mode_result:'zone_unavailable'}));
      await poll();
      assert.equal(state().localStop,true);
      assert.equal(state().autoEnabled,false);
      assert.match(element('stopFeedback').textContent,/zone_unavailable/);
    ''')


@pytest.mark.skipif(NODE is None, reason='Node runtime unavailable; no installation allowed')
def test_older_pending_poll_cannot_overwrite_newer_owner_ack():
    run_panel('''
      replies.push(status({})); await call('enableMode(true)');
      let release;
      replies.push(()=>new Promise(resolve=>{release=resolve;}));
      const oldPoll=poll(); await Promise.resolve();
      replies.push(status({mode_pending:false,stop_latched:false,auto_enabled:true,
                           mode_result:'ready'}));
      await poll();
      assert.equal(state().autoEnabled,true);
      release(status({})); await oldPoll;
      assert.equal(state().autoEnabled,true);
      assert.equal(state().localStop,false);
    ''')


@pytest.mark.skipif(NODE is None, reason='Node runtime unavailable; no installation allowed')
def test_stop_wins_over_late_mode_post_and_preserves_latest_token():
    run_panel('''
      let release;
      replies.push(()=>new Promise(resolve=>{release=resolve;}));
      const mode=call('enableMode(true)'); await Promise.resolve(); await Promise.resolve();
      replies.push(status({control_token:'stopped',mode_pending:false}));
      await call('sendStop()');
      release(status({})); await mode;
      assert.equal(state().controlToken,'stopped');
      assert.equal(state().autoEnabled,false);
      assert.equal(state().localStop,true);
    ''')


def test_collector_entrypoint_and_worker_are_import_safe_structurally():
    """Checks shipped main guard and top-level pure worker target without importing ROS."""
    collector = SOURCE.with_name('collector_node.py')
    tree = ast.parse(collector.read_text())
    calls = [n for n in tree.body if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call)]
    assert not calls
    guarded = [n for n in tree.body if isinstance(n, ast.If)
               and ast.unparse(n.test) == "__name__ == '__main__'"]
    assert len(guarded) == 1
    assert ast.unparse(guarded[0].body[0]) == 'main()'
    root = SOURCE.parents[2]
    worker = root / 'fleet_core' / 'fleet_core' / 'planner_process.py'
    process = ast.parse(worker.read_text())
    assert any(isinstance(n, ast.FunctionDef) and n.name == '_serve' for n in process.body)
    imports = [n.module for n in process.body if isinstance(n, ast.ImportFrom)]
    assert not any(name and ('rclpy' in name or 'fleet_ros' in name) for name in imports)
