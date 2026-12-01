"""Process ownership / PID reuse checks independent of a running simulator."""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import time
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[4]/'scripts/sim_lifecycle.py'
spec=importlib.util.spec_from_file_location('sim_lifecycle', SCRIPT)
lifecycle=importlib.util.module_from_spec(spec)
spec.loader.exec_module(lifecycle)


def child(token, ignore=False):
    code='import signal,time; '
    if ignore:
        code+='signal.signal(signal.SIGTERM, signal.SIG_IGN); '
    code+='print("ready",flush=True); time.sleep(60)'
    process=subprocess.Popen(['python3','-c',code],env={**os.environ,'VERTIPORT_RUN_ID':token},stdout=subprocess.PIPE,text=True)
    assert process.stdout.readline().strip()=='ready'
    return process


def test_owned_process_discovery_excludes_unrelated():
    a,b=child('test_owned'),child('test_unrelated')
    try:
        found=lifecycle.processes('test_owned')
        assert a.pid in found and b.pid not in found
    finally:
        for p in (a,b):p.kill();p.wait()


def test_reused_pid_is_never_signaled():
    p=child('test_reuse')
    try:
        lifecycle.send(p.pid,'incorrect-starttime',signal.SIGKILL)
        assert p.poll() is None
    finally:p.kill();p.wait()


def test_cleanup_escalates_only_owned_process(tmp_path):
    p,other=child('test_cleanup',True),child('test_other')
    state=tmp_path/'state.json';state.write_text('{"token":"test_cleanup"}')
    original=lifecycle.processes
    try:
        with patch.object(lifecycle,'STATE',state), patch.object(lifecycle,'processes',side_effect=lambda token,legacy=False:original(token)):
            lifecycle.cleanup()
        p.wait(timeout=2)
        assert p.returncode == -signal.SIGKILL
        assert other.poll() is None
        assert not state.exists()
    finally:
        for proc in (p,other):
            if proc.poll() is None:proc.kill()
            proc.wait()


def test_telemetry_probe_rejects_stale_and_replayed_samples():
    probe_spec=importlib.util.spec_from_file_location('sim_readiness',SCRIPT.with_name('sim_readiness.py'))
    probe=importlib.util.module_from_spec(probe_spec)
    probe_spec.loader.exec_module(probe)
    fresh=[(i*.5, i+1) for i in range(5)]
    assert probe.receiving(fresh, 2.1)
    assert not probe.receiving(fresh, 3.1)
    assert not probe.receiving([(at, 1) for at,_ in fresh],2.1)
    assert not probe.receiving(fresh[:-1]+[(2.0,1)],2.1)
    assert not probe.receiving([],2.1)


def test_world_ready_requires_process_and_actual_scene():
    with patch.object(lifecycle,'processes',return_value={}), patch.object(lifecycle,'run') as command:
        assert not lifecycle.world_ready('test')
        command.assert_not_called()
    with patch.object(lifecycle,'processes',return_value={1:('123','gz sim -r world.sdf')}):
        for output, expected in [('Service call timed out',False),('',False),('model { name: "ground_plane" }',True)]:
            with patch.object(lifecycle,'run',return_value=subprocess.CompletedProcess([],0,output)):
                assert lifecycle.world_ready('test') is expected
