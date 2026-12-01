"""Own only marked project processes; serialize starts and verify real readiness."""
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import subprocess as sp
import sys
import time
import uuid
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
STATE = ROOT / 'logs/managed.json'


def processes(token=None, legacy=False):
    found = {}
    for p in Path('/proc').glob('[0-9]*'):
        try:
            if p.stat().st_uid != os.getuid() or int(p.name) == os.getpid():
                continue
            env = dict(x.split(b'=', 1) for x in (p/'environ').read_bytes().split(b'\0') if b'=' in x)
            cmd = (p/'cmdline').read_bytes().replace(b'\0', b' ').decode()
            owned = token and env.get(b'VERTIPORT_RUN_ID') == token.encode()
            old = legacy and env.get(b'REPO') == str(ROOT).encode() and b'TMUX' in env and env.get(b'WORLD_FILE') == str(ROOT/'sim/worlds/vertiport.sdf').encode()
            if (owned or old) and (p/'comm').read_text().strip() not in ('tmux: server', 'tmux'):
                # starttime protects against PID reuse between discovery and signaling.
                found[int(p.name)] = ((p/'stat').read_text().rsplit(')', 1)[1].split()[19], cmd)
        except (OSError, ValueError):
            pass
    return found


def send(pid, birth, sig):
    try:
        if Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19] == birth:
            os.kill(pid, sig)
    except (ProcessLookupError, FileNotFoundError):
        pass


def cleanup():
    state = json.loads(STATE.read_text()) if STATE.exists() else {}
    token = state.get('token')
    print('Starting cleanup of verified project processes...', flush=True)
    for sig, duration in ((signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        end = time.monotonic()+duration
        while True:
            remaining = processes(token, legacy=True)
            if not remaining:
                break
            for pid, (birth, cmd) in remaining.items():
                print(f'{sig.name}: {pid} {cmd[:120]}', flush=True)
                send(pid, birth, sig)
            if time.monotonic() >= end:
                break
            time.sleep(.5)
    if processes(token, legacy=True):
        raise RuntimeError('Managed processes survived cleanup')
    # A session is owned only when recorded by this supervisor.
    if state.get('session') and run(['tmux','show-option','-v','-t',state['session'],'@vertiport_run_id']).stdout.strip() == token:
        sp.run(['tmux', 'kill-session', '-t', state['session']], stdout=sp.DEVNULL, stderr=sp.DEVNULL)
    STATE.unlink(missing_ok=True)
    print('Verified: no managed process remains.', flush=True)


def run(args, timeout=10):
    return sp.run(args, text=True, stdout=sp.PIPE, stderr=sp.STDOUT, timeout=timeout)


def wait(check, label, seconds=60):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        try:
            if check():
                print('Ready: '+label, flush=True)
                return
        except (OSError, ValueError, sp.TimeoutExpired):
            pass
        time.sleep(.5)
    raise RuntimeError('Readiness timeout: '+label)


def world_ready(token):
    if not any('gz sim -r' in cmd for _,cmd in processes(token).values()):
        return False
    response=run(['gz','service','-s','/world/vertiport/scene/info',
                  '--reqtype','gz.msgs.Empty','--reptype','gz.msgs.Scene',
                  '--timeout','1500','--req',''],4)
    return response.returncode == 0 and 'name: "ground_plane"' in response.stdout


def start():
    cleanup()
    session = os.environ.get('VERTIPORT_SIM_SESSION', 'vp')
    if run(['tmux','has-session','-t',session]).returncode == 0:
        raise RuntimeError('Unowned tmux session exists: '+session)
    for name in ('px4','MicroXRCEAgent'):
        if run(['pgrep','-x',name]).returncode == 0:
            raise RuntimeError('Unmanaged process conflicts: '+name)
    for kind, port in ((socket.SOCK_DGRAM, 8888), (socket.SOCK_STREAM, 8080)):
        with socket.socket(socket.AF_INET, kind) as sock:
            if kind == socket.SOCK_STREAM:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(('0.0.0.0', port))
            if kind == socket.SOCK_STREAM:
                sock.listen(1)
    token = uuid.uuid4().hex
    os.environ.update(VERTIPORT_RUN_ID=token, GZ_PARTITION='vertiport_'+token,
                      ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID','0'), PX4_UXRCE_DDS_NS='', PX4_UXRCE_DDS_PORT='8888')
    logs = ROOT/'logs'/token
    logs.mkdir(parents=True)
    os.environ['VERTIPORT_SIM_LOG_DIR'] = str(logs)
    STATE.write_text(json.dumps({'token':token,'session':session,'logs':str(logs),'partition':os.environ['GZ_PARTITION']}))
    import shlex
    names = ('REPO PX4_DIR ROS_DISTRO WORLD_FILE HEADLESS DEMO SPAWN_X SPAWN_Y PX4_GZ_WORLD PX4_SIM_MODEL VERTIPORT_PAD_MODEL_PATH VERTIPORT_FOD_MODEL_PATH VERTIPORT_SIM_LOG_DIR DISPLAY XAUTHORITY VERTIPORT_RUN_ID GZ_PARTITION ROS_DOMAIN_ID PX4_UXRCE_DDS_NS PX4_UXRCE_DDS_PORT').split()
    prefix = ['env']+[f'{k}={os.environ[k]}' for k in names if k in os.environ]+['bash',str(ROOT/'scripts/sim_component.sh')]
    def launch(role):
        command = ['tmux','new-session','-d','-s',session] if role == 'gazebo' else ['tmux','new-window','-t',session]
        sp.run(command+['-n',role,shlex.join(prefix+[role])], check=True,
               env={k:v for k,v in os.environ.items() if k != 'VERTIPORT_RUN_ID'})
        if role == 'gazebo':
            sp.run(['tmux','set-option','-t',session,'@vertiport_run_id',token],check=True)
    try:
        launch('gazebo')
        wait(lambda: world_ready(token),'Gazebo scene service')
        # Clock probe reads two distinct simulation samples, not discovery advertisements.
        sp.run(['python3',str(ROOT/'scripts/sim_readiness.py'),'clock'], check=True, timeout=30)
        launch('agent')
        wait(lambda: any('MicroXRCEAgent udp4' in cmd for _,cmd in processes(token).values()),'Agent process')
        launch('px4')
        binary = str(Path(os.environ['PX4_DIR'])/'build/px4_sitl_default/bin/px4-uxrce_dds_client')
        wait(lambda: 'Running, connected' in run([binary,'status']).stdout,'PX4 DDS client')
        sp.run(['bash','-c',f'source /opt/ros/humble/setup.bash; source "{ROOT}/ros2_ws/install/setup.bash"; python3 "{ROOT}/scripts/sim_readiness.py" telemetry'],check=True,timeout=50)
        launch('ros')
        def healthy():
            with urllib.request.urlopen('http://127.0.0.1:8080/api/health', timeout=2) as r:
                h=json.load(r)
            return h.get('simulation_ready') and h.get('status')=='ok'
        wait(healthy,'HTTP health / simulation_ready',90)
        if os.environ.get('DEMO')=='1':
            launch('demo')
        state=json.loads(STATE.read_text())
        state['processes']={str(pid):{'starttime':birth,'command':cmd} for pid,(birth,cmd) in processes(token).items()}
        STATE.write_text(json.dumps(state,indent=2))
        print(f'Started {session}. Logs: {logs}',flush=True)
    except BaseException:
        print(f'ERROR: startup failed. Logs retained: {logs}',file=sys.stderr)
        for role in ('agent','px4','gazebo','ros'):
            p=logs/(role+'.log')
            print(role+': '+ ('\n'.join(p.read_text(errors='replace').splitlines()[-12:]) if p.exists() else 'not started'),file=sys.stderr)
        cleanup()
        raise


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    STATE.parent.mkdir(parents=True,exist_ok=True)
    with (STATE.parent/'lifecycle.lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        cleanup() if '--kill' in sys.argv else start()
