#!/usr/bin/env python3
"""
Data-collection runner. Normally called through ./collect.sh.

Campaigns are defined in experiments/configs/campaigns.yaml. Each campaign
has a trial target per goal; the runner counts the valid trials already on
disk and runs only what is missing, at most --max-trials per invocation
(behavior_path_planner degrades after ~18-36 trials on one Autoware process,
so restart Autoware between invocations). Re-running the same command
continues where the last one stopped.

A trial is valid when it recorded a bag, the vehicle started the route (and,
in a nominal campaign, reached the goal), and (for a fault campaign) the
fault armed. Before each trial the runner watches the MRM state for 20 s
while parked and stops if this Autoware launch is flapping (see
HEALTH_WINDOW_S). An invalid trial is moved to
data/<campaign>/_invalid/ so its slot is retried; by default the invocation
stops there too, since an invalid trial usually means Autoware needs a
restart.

Usage:
  run_experiments.py --status [CAMPAIGN ...]
  run_experiments.py CAMPAIGN [CAMPAIGN ...] [--max-trials N] [--goals g1,g2]
                     [--trials N] [--arm A|B] [--on-invalid stop|continue]
                     [--dry-run] [--yes]
  CAMPAIGN may be 'all' (every campaign, in file order).
"""

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from collections import OrderedDict

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'lib'))

from config import (  # noqa: E402
    BAG_STORAGE, CONFIG_DIR, DATA_DIR, LIB_DIR, SCRIPTS_DIR,
    TrialConfig, campaign_meta_dir, load_campaigns, load_goals, recording_topics,
)

DEFAULT_MAX_TRIALS = 12
INVALID_DIR = '_invalid'
# Hard cap on one trial. The longest routes (goal_012, goal_026, ~1.15 km)
# take ~310 s in nominal driving; a fault that slows the vehicle needs more.
TRIAL_TIMEOUT_S = 900.0
# Statuses where the vehicle never started the route: never a fault effect.
NOT_STARTED = ('setup_failed', 'recording_failed', 'engage_failed')
# Session health check before each trial: some Autoware launches come up
# with the MRM state flapping NORMAL -> MRM_OPERATING for ~0.1 s every
# 2-4 s, parked or driving (nominal 2026-11-22: 2 of 7 launches, 33-108
# triggers per trial). Driving is unaffected, but every MRM-based measure
# is meaningless, so that launch is not used.
HEALTH_WINDOW_S = 20.0
HEALTH_MAX_TRIGGERS = 1


# ── Bookkeeping (no ROS needed) ──────────────────────────────────────────────

def valid_trials(campaign: str, goal_id: str) -> list:
    """Trial directories with a result.json that is marked valid."""
    goal_dir = os.path.join(DATA_DIR, campaign, goal_id)
    if not os.path.isdir(goal_dir):
        return []
    out = []
    for entry in sorted(os.listdir(goal_dir)):
        rf = os.path.join(goal_dir, entry, 'result.json')
        try:
            with open(rf) as f:
                if json.load(f).get('valid', False):
                    out.append(entry)
        except (OSError, json.JSONDecodeError):
            continue
    return out


def leftover_dirs(campaign: str, goal_id: str) -> list:
    """Trial directories without a valid result.json (crashed mid-trial)."""
    goal_dir = os.path.join(DATA_DIR, campaign, goal_id)
    if not os.path.isdir(goal_dir):
        return []
    done = set(valid_trials(campaign, goal_id))
    return [os.path.join(goal_dir, e) for e in sorted(os.listdir(goal_dir)) if e not in done]


def next_trial_num(campaign: str, goal_id: str) -> int:
    """1 + the highest t<N> used for this goal, valid or in _invalid/, so a
    re-run slot never reuses a number."""
    names = []
    goal_dir = os.path.join(DATA_DIR, campaign, goal_id)
    if os.path.isdir(goal_dir):
        names += os.listdir(goal_dir)
    inv_dir = os.path.join(DATA_DIR, campaign, INVALID_DIR)
    if os.path.isdir(inv_dir):
        names += [e[len(goal_id) + 1:] for e in os.listdir(inv_dir) if e.startswith(goal_id + '_')]
    nums = [int(n[1:].split('_')[0]) for n in names if n.startswith('t') and n[1:].split('_')[0].isdigit()]
    return max(nums, default=0) + 1


def build_plan(campaigns, goals_filter=None, trials_override=None):
    """Remaining (campaign, goal_id, trial_num), campaign by campaign; inside
    a campaign trial 1 on every goal, then trial 2, ... so an interrupted
    run leaves the goals balanced."""
    plan = []
    for c in campaigns:
        goals = [g for g in c.goals if not goals_filter or g in goals_filter]
        target = trials_override or c.trials
        have = {g: len(valid_trials(c.name, g)) for g in goals}
        for k in range(1, target + 1):
            plan += [(c, g, k) for g in goals if k > have[g]]
    return plan


def print_status(campaigns, goals_filter=None, trials_override=None):
    total_have = total_target = 0
    print(f"{'campaign':<16} {'valid/target':>13}  {'invalid':>7}  per goal (valid)")
    for c in campaigns:
        goals = [g for g in c.goals if not goals_filter or g in goals_filter]
        target = trials_override or c.trials
        have = {g: min(len(valid_trials(c.name, g)), target) for g in goals}
        inv_dir = os.path.join(DATA_DIR, c.name, INVALID_DIR)
        n_inv = len(os.listdir(inv_dir)) if os.path.isdir(inv_dir) else 0
        h, t = sum(have.values()), target * len(goals)
        total_have += h
        total_target += t
        short = ' '.join(f"{g.replace('goal_', '')}:{n}" for g, n in have.items())
        if len(short) > 90:
            short = f'{sum(n == target for n in have.values())}/{len(goals)} goals complete'
        print(f'{c.name:<16} {h:>6}/{t:<6}  {n_inv:>7}  {short}')
        for g in goals:
            for d in leftover_dirs(c.name, g):
                print(f'    leftover (no valid result.json, delete it): {d}')
    print(f"{'total':<16} {total_have:>6}/{total_target:<6}")


# ── Processes ────────────────────────────────────────────────────────────────

def _start(script, args, name, log_path):
    """Output to a log file: an unread PIPE fills up and blocks the process
    (the injector logs every fault message)."""
    with open(log_path, 'a') as log:
        proc = subprocess.Popen(['python3', os.path.join(LIB_DIR, script)] + args,
                                stdout=log, stderr=subprocess.STDOUT)
    time.sleep(2.0)
    if proc.poll() is not None:
        with open(log_path) as f:
            tail = f.read()[-2000:]
        raise RuntimeError(f'{name} failed to start, see {log_path}:\n{tail}')
    print(f'{name} started (PID {proc.pid}), log: {log_path}')
    return proc


def _stop(proc, name):
    if proc is None:
        return
    try:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)
    except Exception:
        pass
    print(f'{name} stopped')


def start_fault_injector(campaign, log_file, arm):
    """Always runs: it is also the relay that feeds imu_data_faulted
    (gyro_odometer) and traffic_signals_faulted (behavior planning).
    Without a fault it passes everything through."""
    f = campaign.fault
    args = ['--log-file', log_file, '--arm', arm]
    if f:   # zones only matter when there is a fault to gate
        args += ['--zone-goals', ','.join(campaign.goals)]
    if f.get('tl_fault'):
        args += ['--tl-fault', f['tl_fault'], '--tl-params', json.dumps(f.get('tl_params', {}))]
    if f.get('imu_fault'):
        args += ['--imu-fault', f['imu_fault'], '--imu-params', json.dumps(f.get('imu_params', {}))]
    if f.get('duration_s'):
        args += ['--fault-duration', str(f['duration_s'])]
    return _start('fault_injector.py', args, 'Fault injector',
                  os.path.join(os.path.dirname(log_file), 'fault_injector.log'))


LIDAR_FAULTED_TOPIC = '/sensing/lidar/top/pointcloud_raw_ex_faulted'


def lidar_relay_mode() -> bool:
    """True if Autoware was launched to read the relay's faulted clouds
    (Run_Autoware_Headless.sh --lidar-relay): crop_box_filter_self then
    subscribes to pointcloud_raw_ex_faulted, before any relay exists."""
    try:
        out = subprocess.run(['ros2', 'topic', 'info', LIDAR_FAULTED_TOPIC], capture_output=True,
                             text=True, timeout=15).stdout
    except Exception:
        return False
    for line in out.splitlines():
        if line.startswith('Subscription count:'):
            return int(line.split(':')[1]) > 0
    return False


def start_lidar_injector(campaign, log_file, arm):
    """LiDAR relay (added 2026-11-28). Needed for every campaign while
    Autoware runs in relay mode (passthrough without a lidar fault)."""
    f = campaign.fault
    args = ['--log-file', log_file, '--arm', arm, '--zone-goals', ','.join(campaign.goals)]
    if f.get('lidar_fault'):
        args += ['--lidar-fault', f['lidar_fault'], '--lidar-params', json.dumps(f.get('lidar_params', {}))]
    return _start('lidar_fault_injector.py', args, 'LiDAR fault relay',
                  os.path.join(os.path.dirname(log_file), 'lidar_fault_injector.log'))


def set_lidar_injector_goal(goal_id):
    subprocess.run(['ros2', 'param', 'set', '/lidar_fault_injector', 'active_goal_id', goal_id],
                   capture_output=True, text=True, timeout=10)


def append_trial_log(campaign_log, trial_log, t0, t1):
    """Append another process's startup line + this trial's events (the
    LiDAR relay's log) to the trial's fault_log.jsonl."""
    if not os.path.exists(campaign_log):
        return
    with open(campaign_log) as f, open(trial_log, 'a') as out:
        for i, line in enumerate(f):
            try:
                e = json.loads(line)
            except json.JSONDecodeError:
                continue
            if i == 0 or t0 <= e.get('wall_time', 0.0) <= t1:
                out.write(line)


def lidar_issues(trial_log, configured: bool) -> list:
    """A configured LiDAR fault must arm, and the relay must not report a
    wiring error (the silent no-op guard)."""
    if not os.path.exists(trial_log):
        return ['lidar: fault_log.jsonl missing'] if configured else []
    ev = []
    for line in open(trial_log):
        try:
            ev.append(json.loads(line).get('event'))
        except json.JSONDecodeError:
            pass
    issues = []
    if configured and 'lidar_fault_on' not in ev:
        issues.append('lidar fault configured but never armed (no lidar_fault_on)')
    if 'lidar_wiring_error' in ev:
        issues.append('lidar relay wiring error: the faulted clouds did not reach crop_box_filter_self '
                      '(restart Autoware with ./Run_Autoware_Headless.sh --lidar-relay)')
    return issues


# ── live supervisor (2026-12-05) ────────────────────────────────────────────
SUPERVISED_IMU_TOPIC = '/sensing/imu/imu_data_supervised'


def supervisor_relay_mode() -> bool:
    """True if Autoware was launched with ./Run_Autoware_Headless.sh --supervisor: gyro_odometer then
    reads the response relay's output, so the relay must run for EVERY campaign (passthrough)."""
    try:
        out = subprocess.run(['ros2', 'topic', 'info', SUPERVISED_IMU_TOPIC], capture_output=True,
                             text=True, timeout=15).stdout
    except Exception:
        return False
    for line in out.splitlines():
        if line.startswith('Subscription count:'):
            return int(line.split(':')[1]) > 0
    return False


def start_response_relay(log_file):
    return _start('response_relay.py', ['--log', log_file], 'Response relay',
                  os.path.join(os.path.dirname(log_file), 'response_relay.log'))


def start_supervisor(campaign, log_file, timeout_s=180.0):
    sv = campaign.supervisor
    args = ['--mode', sv.get('mode', 'shadow'), '--plant', sv.get('plant', 'identified_planned'),
            '--pool', str(sv.get('pool', 6)), '--log-file', log_file]
    if sv.get('futures') is False:
        args.append('--no-futures')
    if sv.get('guard'):
        args += ['--guard', str(sv['guard'])]
    if sv.get('hold', 'correct') == 'correct':
        args += ['--hold-correct']
    args += ['--guard-release', str(sv.get('guard_release', 0.08))]
    if sv.get('ndt_fix'):
        args += ['--ndt-fix', sv['ndt_fix']]       # 'cloud' needs the LiDAR relay (--lidar-relay)
    proc = _start('live_supervisor.py', args, 'Live supervisor',
                  os.path.join(os.path.dirname(log_file), 'live_supervisor.log'))
    # the rollout pool (spawned workers, numba warm-up) is ready when the node logs its startup
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        if os.path.exists(log_file) and any('"supervisor_startup"' in l for l in open(log_file)):
            return proc
        if proc.poll() is not None:
            raise RuntimeError(f'live supervisor exited during startup, see {log_file}')
        time.sleep(2.0)
    raise RuntimeError(f'live supervisor not ready after {timeout_s:.0f} s, see {log_file}')


def set_supervisor_goal(goal_id):
    subprocess.run(['ros2', 'param', 'set', '/live_supervisor', 'active_goal_id', goal_id],
                   capture_output=True, text=True, timeout=10)


def clear_external_emergency():
    """A supervisor stop latches the gate's external emergency; clear it before every reset.
    The launch remaps the gate's ~/service/... names to /control/vehicle_cmd_gate/<name> (2026-12-09:
    the old name waited forever for a service that does not exist)."""
    try:
        r = subprocess.run(['ros2', 'service', 'call', '/control/vehicle_cmd_gate/clear_external_emergency_stop',
                            'std_srvs/srv/Trigger', '{}'], capture_output=True, text=True, timeout=15)
    except subprocess.TimeoutExpired:
        raise RuntimeError('clear_external_emergency_stop did not answer in 15 s: is the gate up? '
                           'run live_preflight.py --ros --expect active')
    if 'success=True' not in r.stdout:
        print(f'  WARNING: clear_external_emergency_stop: {r.stdout.strip()[-200:]} {r.stderr.strip()[-200:]}')


def supervisor_issues(trial_log, campaign, relay_running) -> list:
    """The relay must be wired (silent no-op guard), the supervisor must have armed and must not
    have hit an exception."""
    if not os.path.exists(trial_log):
        return ['supervisor: fault_log.jsonl missing']
    ev = []
    for line in open(trial_log):
        try:
            ev.append(json.loads(line).get('event'))
        except json.JSONDecodeError:
            pass
    issues = []
    if relay_running and 'relay_wiring_error' in ev:
        issues.append('response relay wiring error: Autoware does not read the relay outputs '
                      '(restart Autoware with ./Run_Autoware_Headless.sh --supervisor)')
    if campaign.supervisor:
        if 'supervisor_armed' not in ev:
            issues.append('supervisor never armed (no supervisor_armed)')
        if 'supervisor_error' in ev:
            issues.append('supervisor raised an exception (supervisor_error): fix before trusting the run')
    return issues


def start_object_relay(meta_dir):
    """Copies perception objects -> objects_filtered (what planning reads)."""
    return _start('object_relay.py', [], 'Object relay', os.path.join(meta_dir, 'object_relay.log'))


# ── step 2: scripted actor + object faults (2026-12-07) ─────────────────────

def start_hazard_director(campaign, log_file):
    """hazard_director.py spawns and moves the campaign's actor in AWSIM (scenario: block)."""
    return _start('hazard_director.py', ['--scenario', json.dumps(campaign.scenario), '--log-file', log_file,
                                         '--zone-goals', ','.join(campaign.goals)],
                  'Hazard director', os.path.join(os.path.dirname(log_file), 'hazard_director.log'))


def start_object_fault_injector(campaign, log_file):
    """Replaces object_relay.py when the fault block has object_fault: objects -> objects_filtered
    with the fault applied to the actor's track (object_faults.py)."""
    f = campaign.fault
    return _start('object_fault_injector.py', ['--object-fault', f['object_fault'],
                                               '--object-params', json.dumps(f.get('object_params', {})),
                                               '--log-file', log_file, '--zone-goals', ','.join(campaign.goals)],
                  'Object fault relay', os.path.join(os.path.dirname(log_file), 'object_fault_injector.log'))


def set_node_goal(node, goal_id):
    subprocess.run(['ros2', 'param', 'set', node, 'active_goal_id', goal_id],
                   capture_output=True, text=True, timeout=10)


def _events(trial_log):
    ev = []
    if os.path.exists(trial_log):
        for line in open(trial_log):
            try:
                ev.append(json.loads(line).get('event'))
            except json.JSONDecodeError:
                pass
    return ev


def hazard_issues(trial_log, campaign) -> list:
    """The actor must have spawned and been tracked; a configured object fault must have
    switched on, be wired, and have hit the actor's track (the silent no-op guards)."""
    ev, issues = _events(trial_log), []
    if campaign.scenario:
        if 'hazard_config_error' in ev:
            issues.append('hazard: scenario config error (see hazard_director.log)')
        if 'hazard_spawned' not in ev:
            issues.append('hazard: the actor never spawned (spawn window missed or no route progress)')
        if 'hazard_not_seen' in ev or ('hazard_spawned' in ev and 'hazard_seen' not in ev):
            issues.append('hazard: the tracker never saw the actor (AWSIM spawn failed or wrong pose)')
    if campaign.fault.get('object_fault'):
        if 'object_wiring_error' in ev:
            issues.append('object fault: wiring error (planning must read objects_filtered; '
                          'object_relay.py must not run alongside)')
        if 'object_fault_on' not in ev:
            issues.append('object fault configured but never switched on')
        if 'object_fault_noop' in ev:
            issues.append('object fault never matched the actor\'s track (no-op)')
    return issues


# ── risk supervisor (2026-12-07) ────────────────────────────────────────────
TRAJ_AUTOWARE_TOPIC = '/planning/trajectory_autoware'


def traj_relay_mode() -> bool:
    """True if Autoware was launched with ./Run_Autoware_Headless.sh --traj-relay: planning_validator
    then publishes /planning/trajectory_autoware and the relay must own /planning/trajectory."""
    try:
        out = subprocess.run(['ros2', 'topic', 'info', TRAJ_AUTOWARE_TOPIC], capture_output=True,
                             text=True, timeout=15).stdout
    except Exception:
        return False
    for line in out.splitlines():
        if line.startswith('Publisher count:'):
            return int(line.split(':')[1]) > 0
    return False


def start_trajectory_relay(log_file):
    return _start('trajectory_relay.py', ['--log-file', log_file], 'Trajectory relay',
                  os.path.join(os.path.dirname(log_file), 'trajectory_relay.log'))


def start_risk_supervisor(campaign, log_file, relay_mode):
    """Autoware's own plan: /planning/trajectory_autoware in a --traj-relay launch, else the normal
    /planning/trajectory (shadow runs on a stock launch)."""
    rs = campaign.risk_supervisor
    plan = TRAJ_AUTOWARE_TOPIC if relay_mode else '/planning/trajectory'
    return _start('risk_supervisor.py', ['--mode', rs.get('mode', 'shadow'), '--responses', rs.get('responses', 'edits'),
                                         '--scene-delay', str(rs.get('scene_delay_s', 0.0)), '--plan-topic', plan,
                                         '--log-file', log_file],
                  'Risk supervisor', os.path.join(os.path.dirname(log_file), 'risk_supervisor.log'))


def risk_issues(trial_log, campaign, relay_running) -> list:
    """Relay wired (silent no-op guard); the risk supervisor ran and decided without errors."""
    ev = _events(trial_log)
    issues = []
    if relay_running and 'traj_relay_wiring_error' in ev:
        issues.append('trajectory relay wiring error: the controller must read the relay '
                      '(./Run_Autoware_Headless.sh --traj-relay, nothing else on /planning/trajectory)')
    if campaign.risk_supervisor:
        if 'risk_error' in ev:
            issues.append('risk supervisor raised an exception (risk_error): fix before trusting the run')
        if 'risk_cycle' not in ev:
            issues.append('risk supervisor never decided (no risk_cycle)')
    return issues


def write_trial_fault_log(campaign_log, trial_log, t0, t1):
    """The injector's startup line plus this trial's events."""
    if not os.path.exists(campaign_log):
        return
    with open(campaign_log) as f, open(trial_log, 'w') as out:
        for i, line in enumerate(f):
            try:
                e = json.loads(line)
            except json.JSONDecodeError:
                continue
            if i == 0 or t0 <= e.get('wall_time', 0.0) <= t1:
                out.write(line)


# ── One trial ────────────────────────────────────────────────────────────────

class TrialRunner:
    def __init__(self, config: TrialConfig):
        self.config = config
        self.rosbag_process = None
        self.result = {'status': 'unknown', 'goal_reached': False,
                       'driving_time': 0.0, 'mrm_trigger_count': 0}

    def setup(self, max_init_wait=60.0) -> bool:
        print(f"\n{'=' * 60}\nTrial: {self.config.experiment_id}\n{'=' * 60}")
        self.config.create_directories()
        state, state_name = R.get_autoware_state()
        if state is None:
            print('ERROR: cannot get Autoware state')
            return False
        print(f'Autoware state: {state_name}')
        if state == R.AutowareState.INITIALIZING:
            print(f'Autoware is initializing, waiting up to {max_init_wait:.0f}s...')
            t0 = time.time()
            while time.time() - t0 < max_init_wait:
                time.sleep(2)
                state, state_name = R.get_autoware_state()
                if state is not None and state != R.AutowareState.INITIALIZING:
                    break
            else:
                print('ERROR: Autoware still initializing')
                return False
        if state in (R.AutowareState.DRIVING, R.AutowareState.PLANNING):
            print('WARNING: vehicle already driving/planning, clearing route...')
        # Always start from no route (2026-12-09): a route left from the previous trial (ARRIVED, or
        # SET after an early failure / the near-start reset path, which does not clear it) was
        # still being planned when the next goal was set on top of it; planning then went silent
        # and the trial ended engage_failed, or recovered only after the 60 s re-set.
        clear_route_and_wait()
        self.config.save_metadata()
        return True

    def start_recording(self) -> bool:
        topics = recording_topics(self.config.campaign.record)
        self.rosbag_process = R.start_rosbag_recording(
            self.config.rosbag_dir, topics, self.config.recorder_log_file, storage=BAG_STORAGE)
        if self.rosbag_process is None:
            print('ERROR: failed to start recording')
            return False
        print(f'Recording {len(topics)} topics to {self.config.rosbag_dir}')
        return True

    def stop_recording(self):
        if self.rosbag_process:
            print('Stopping recording...')
            R.stop_rosbag_recording(self.rosbag_process)
            self.rosbag_process = None

    def _set_goal(self) -> bool:
        g = self.config.goal
        return R.set_goal(g.position['x'], g.position['y'], g.position.get('z', 0.0),
                          g.orientation.get('z', 0.0), g.orientation.get('w', 1.0), timeout=60.0)

    def set_goal_and_engage(self) -> bool:
        g = self.config.goal
        print(f"Setting goal: ({g.position['x']:.2f}, {g.position['y']:.2f})")
        if not self._set_goal():
            print('ERROR: failed to set goal')
            return False

        mrm_state, _ = R.get_mrm_state()
        if mrm_state is not None and mrm_state != R.MrmState.NORMAL:
            print(f'WARNING: MRM state {mrm_state.name}, waiting for NORMAL...')
            t0 = time.time()
            while time.time() - t0 < 30:
                mrm_state, _ = R.get_mrm_state()
                if mrm_state == R.MrmState.NORMAL:
                    break
                time.sleep(1)
            else:
                print(f'ERROR: MRM state still {mrm_state} after 30s')
                return False

        # Engage only once planning publishes a trajectory: engaging earlier
        # trips the control gate timeout -> MRM. No trajectory in 60 s means a
        # contaminated post-MRM planner; one route re-set usually clears it.
        print('Waiting for planning trajectory before engage...')
        if not R.wait_for_trajectory(timeout=60.0):
            print('No trajectory after 60s, re-setting the route...')
            clear_route_and_wait()
            time.sleep(18.0)
            if not self._set_goal() or not R.wait_for_trajectory(timeout=90.0):
                print('ERROR: no trajectory after route re-set (engage_failed)')
                return False

        print('Engaging autonomous mode...')
        R.engage_autonomous()
        time.sleep(5)
        # A transient MRM_SUCCEEDED right after engage is the control gate
        # timeout before the first command; it clears by itself.
        mrm_state, _ = R.get_mrm_state()
        if mrm_state not in (None, R.MrmState.NORMAL):
            if mrm_state == R.MrmState.MRM_FAILED:
                print('ERROR: MRM_FAILED after engage')
                return False
            print(f'  Transient MRM ({mrm_state.name}) after engage, waiting...')
            if not R.wait_for_mrm_recovery(timeout=20.0):
                print('ERROR: MRM did not recover within 20s after engage')
                return False
        return True

    def wait_for_driving(self, timeout=30.0) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout:
            state, _ = R.get_autoware_state()
            if state in (R.AutowareState.DRIVING, R.AutowareState.ARRIVED_GOAL):
                return True
            time.sleep(0.5)
        print('WARNING: timeout waiting for DRIVING')
        return False

    def monitor(self) -> dict:
        timeout = self.config.stuck_timeout
        print(f'\nMonitoring (stuck timeout {timeout:.0f}s)...')
        t0 = last_moving = time.time()
        # Counted in the subscription callback: MRM flaps NORMAL<->OPERATING
        # in ~100 ms blips that a 1 Hz poll misses.
        R.reset_mrm_trigger_count()
        still = mrm_still = 0
        # stop and recover (2026-12-10): with the live supervisor active, an MRM from its emergency
        # stop is not the end of the trial; it is cleared when the fault is seen to have gone, and
        # the vehicle drives on. The trial then ends only at the stuck timeout (or the goal).
        sup = (getattr(self.config.campaign, 'supervisor', None) or {}).get('mode') == 'active'
        mrm_end_s = timeout if sup else 30
        was_mrm, resumed = False, 0
        while True:
            elapsed = time.time() - t0
            state, state_name = R.get_autoware_state()
            if state == R.AutowareState.ARRIVED_GOAL:
                print(f'\nGoal reached in {elapsed:.1f}s')
                return {'status': 'goal_reached', 'goal_reached': True, 'driving_time': elapsed,
                        'mrm_trigger_count': R.get_mrm_trigger_count()}
            mrm_state, mrm_behavior = R.get_mrm_state()
            if sup and was_mrm and mrm_state == R.MrmState.NORMAL and resumed < 3:
                # the supervisor cleared its stop: re-engage if Autoware left autonomous mode
                resumed += 1
                print(f'\n  MRM cleared after a supervisor stop: re-engaging ({resumed})')
                R.engage_autonomous()
            was_mrm = mrm_state not in (None, R.MrmState.NORMAL)
            if not was_mrm:
                mrm_still = 0
            if mrm_state in (R.MrmState.MRM_SUCCEEDED, R.MrmState.MRM_FAILED):
                # supervised runs use their own counter: sharing `still` with the velocity check
                # below counts each stopped second twice and ended supervisor-stop trials at half
                # the timeout, before the fault had gone. Stock runs keep the original rule.
                if sup:
                    mrm_still += 1
                else:
                    still += 1
                n_mrm = mrm_still if sup else still
                if n_mrm >= mrm_end_s:
                    b = mrm_behavior.name if mrm_behavior else 'UNKNOWN'
                    print(f'\nMRM completed ({mrm_state.name}, {b}), stopped {n_mrm}s')
                    return {'status': f'mrm_{mrm_state.name.lower()}', 'goal_reached': False,
                            'driving_time': elapsed, 'mrm_trigger_count': R.get_mrm_trigger_count(),
                            'mrm_final_state': mrm_state.name, 'mrm_final_behavior': b}
            v = R.get_velocity()
            if v is not None:
                if abs(v) > 0.1:
                    last_moving, still = time.time(), 0
                else:
                    still += 1
            if time.time() - last_moving > timeout:
                print(f'\nStuck: no movement for {time.time() - last_moving:.0f}s')
                return {'status': 'stuck', 'goal_reached': False, 'driving_time': elapsed,
                        'mrm_trigger_count': R.get_mrm_trigger_count(), 'final_velocity': v}
            if elapsed > TRIAL_TIMEOUT_S:
                print(f'\nSafety timeout ({elapsed:.0f}s)')
                return {'status': 'timeout', 'goal_reached': False, 'driving_time': elapsed,
                        'mrm_trigger_count': R.get_mrm_trigger_count()}
            n = R.get_mrm_trigger_count()
            print(f"\r[{elapsed:.0f}s] {state_name}{f' MRM:{n}' if n else ''}"
                  f"{f' v={v:.1f}' if v is not None else ''}{f' (stopped {still}s)' if still > 5 else ''}      ",
                  end='', flush=True)
            time.sleep(1.0)

    def run(self):
        try:
            if not self.setup():
                self.result['status'] = 'setup_failed'
                return
            if not self.start_recording():
                self.result['status'] = 'recording_failed'
                return
            R.reset_mrm_trigger_count()
            if not self.set_goal_and_engage() or not self.wait_for_driving():
                self.result['status'] = 'engage_failed'
                return
            if self.config.stabilization_delay > 0:
                time.sleep(self.config.stabilization_delay)
            # Before the vehicle has moved, no fault can be the cause; 1 is
            # the usual post-engage transient, more means a flapping launch.
            pre = R.get_mrm_trigger_count()
            self.result = self.monitor()
            self.result['pre_drive_mrm_triggers'] = pre
        except KeyboardInterrupt:
            print('\nInterrupted')
            self.result['status'] = 'interrupted'
            raise
        finally:
            self.stop_recording()
            print('\nCleaning up...')
            R.clear_route()
            mrm_state, _ = R.get_mrm_state()
            if mrm_state is not None and mrm_state != R.MrmState.NORMAL:
                R.recover_from_emergency(max_attempts=2)

    def validate(self, start_wall_time) -> list:
        """Issues that make this trial unusable (empty list = valid)."""
        c = self.config
        if self.result.get('status') == 'interrupted':
            return ['interrupted']
        if not os.path.exists(os.path.join(c.rosbag_dir, 'metadata.yaml')):
            return [f"no complete rosbag (status={self.result.get('status')!r}): "
                    f'failed before or during recording; see {c.recorder_log_file}']
        print(f'\nComputing metrics from {c.rosbag_dir}')
        try:
            m = compute_metrics_from_bag(
                c.rosbag_dir, goal_position=c.goal.position,
                fault_log_path=c.fault_log_file,
                tl_fault=c.campaign.fault.get('tl_fault'),
                imu_fault=c.campaign.fault.get('imu_fault'),
                trial_start_wall_time=start_wall_time)
        except Exception as e:
            return [f'metrics failed: {e}']
        save_metrics(m, c.metrics_file)
        r, fv = m.reliability, m.fault_validation
        print(f'  goal reached {r.goal_reached}, {r.driving_time:.0f}s, mean v {r.mean_velocity:.1f} m/s, '
              f'MRM triggers {m.fail_operational.mrm_trigger_count}')
        issues = []
        status = self.result.get('status')
        if status in NOT_STARTED:
            issues.append(f'{status}: the vehicle never started the route')
        elif (not c.campaign.fault or c.campaign.fault == {'relay_only': True}) and status != 'goal_reached' \
                and c.campaign.supervisor.get('mode') != 'active' \
                and c.campaign.risk_supervisor.get('mode') != 'active' \
                and not c.campaign.scenario:     # an active supervisor's stop / a blocking actor is an outcome
            issues.append(f'{status}: a nominal trial must reach the goal')
        if (fv.tl_fault_configured or fv.imu_fault_configured) and not fv.valid:
            issues += fv.issues or ['fault never armed']
        dist_m = r.distance_km * 1000
        if not r.goal_reached and dist_m < 50 and r.driving_time > 0.5 * c.stuck_timeout:
            issues.append(f'vehicle covered only {dist_m:.0f} m in {r.driving_time:.0f}s: Autoware '
                          f'stuck/unresponsive, not a fault effect')
        return issues


# ── Vehicle reset between trials ─────────────────────────────────────────────

_NEAR_START_M = 25.0


def _start_xy():
    with open(os.path.join(CONFIG_DIR, 'baseline.json')) as f:
        pos = json.load(f)['egoConfiguration']['egoPosition']
    return pos['x'], pos['y']


def clear_route_and_wait(timeout=15.0) -> bool:
    """Clear any route and wait until Autoware reports none (UNSET), then let planning settle."""
    st, name = R.get_route_state()
    if st == R.RouteState.UNSET:
        return True
    print(f'  Clearing the previous route (route state {name})...')
    t0 = time.time()
    while time.time() - t0 < timeout:
        R.clear_route()
        time.sleep(1.0)
        st, name = R.get_route_state()
        if st == R.RouteState.UNSET:
            time.sleep(2.0)           # planning drops the old path
            return True
    print(f'  WARNING: route still {name} after {timeout:.0f} s')
    return False


def reset_vehicle(max_retries=2) -> bool:
    """Back to the start pose. Near the start (e.g. an early MRM) only the
    route is cleared; otherwise AWSIM teleports and localization re-inits."""
    mrm_state, _ = R.get_mrm_state()
    if mrm_state is not None and mrm_state != R.MrmState.NORMAL:
        R.clear_route()
        time.sleep(2)
        R.wait_for_mrm_recovery(timeout=10.0)
    pos = R.get_vehicle_position()
    if pos is not None and math.hypot(pos[0] - _start_xy()[0], pos[1] - _start_xy()[1]) <= _NEAR_START_M:
        print('  Near start, skipping teleport; waiting for clean diagnostics')
        if R.wait_for_clean_diagnostics(timeout=60.0, stable_duration=5.0):
            return True
    for attempt in range(max_retries):
        try:
            res = subprocess.run(['python3', os.path.join(SCRIPTS_DIR, 'reset_vehicle.py'), '--wait'], timeout=90)
            if res.returncode == 0:
                time.sleep(2)
                mrm_state, _ = R.get_mrm_state()
                if mrm_state != R.MrmState.NORMAL:
                    R.recover_from_emergency(max_attempts=1)
                if R.wait_for_clean_diagnostics(timeout=60.0, stable_duration=5.0):
                    return True
                print('  Diagnostics did not clear after reset')
        except subprocess.TimeoutExpired:
            print(f'WARNING: reset timed out (attempt {attempt + 1}/{max_retries})')
        time.sleep(5)
    return False


def mrm_flapping(window=HEALTH_WINDOW_S) -> int:
    """MRM triggers seen while parked for `window` seconds; more than
    HEALTH_MAX_TRIGGERS means this Autoware launch is in the flapping state."""
    R.reset_mrm_trigger_count()
    time.sleep(window)
    return R.get_mrm_trigger_count()


def reset_with_retry():
    if reset_vehicle():
        return
    print('WARNING: reset failed, waiting 20s for diagnostics to settle...')
    time.sleep(20)
    if not reset_vehicle():
        print('ERROR: second reset failed; system likely needs an Autoware restart')


# ── Main ─────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('campaigns', nargs='*', help="campaign names from campaigns.yaml, or 'all'")
    ap.add_argument('--status', action='store_true', help='show progress and exit (no ROS needed)')
    ap.add_argument('--max-trials', type=int, default=DEFAULT_MAX_TRIALS,
                    help=f'trials per invocation, i.e. per Autoware restart (default {DEFAULT_MAX_TRIALS})')
    ap.add_argument('--goals', type=str, default=None, help='restrict to these goals (comma-separated)')
    ap.add_argument('--trials', type=int, default=None, help="override the campaign's trial target")
    ap.add_argument('--arm', choices=['A', 'B'], default='A',
                    help='diagnostic-gate configuration Autoware runs under (label only; '
                         'switch with experiments/scripts/switch_diagnostic_arm.sh + restart)')
    ap.add_argument('--on-invalid', choices=['stop', 'continue'], default='stop')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--yes', '-y', action='store_true', help='no "Press Enter" prompt')
    args = ap.parse_args()

    all_campaigns = load_campaigns()
    names = args.campaigns or (list(all_campaigns) if args.status else [])
    if names == ['all']:
        names = list(all_campaigns)
    unknown = [n for n in names if n not in all_campaigns]
    if unknown or not names:
        print(f"Unknown or missing campaign: {unknown or '(none)'}\nAvailable: {' '.join(all_campaigns)} all")
        return 2
    campaigns = [all_campaigns[n] for n in names]
    goals_filter = set(g.strip() for g in args.goals.split(',')) if args.goals else None
    if args.arm == 'B':
        print('NOTE: Arm B data goes under <campaign>_armB/')
        for c in campaigns:
            c.name = f'{c.name}_armB'

    if args.status:
        print_status(campaigns, goals_filter, args.trials)
        return 0

    plan = build_plan(campaigns, goals_filter, args.trials)
    batch = plan[:args.max_trials]
    print('=' * 60)
    print(f'{len(plan)} trials remaining; this run: {len(batch)} (--max-trials {args.max_trials})')
    for (c, g, k) in batch:
        print(f'  {c.name:<16} {g}  trial {k}')
    if not batch:
        print('Nothing to do.')
        return 0
    if args.dry_run:
        print('DRY RUN, not executing')
        return 0
    if sys.stdin.isatty() and not args.yes:
        input('Press Enter to start (Ctrl+C to cancel)...')

    global R, compute_metrics_from_bag, save_metrics
    import ros_utils as R                                       # noqa: E402
    from metrics import compute_metrics_from_bag, save_metrics  # noqa: E402
    goals = {g.id: g for g in load_goals()}

    groups = OrderedDict()
    for item in batch:
        groups.setdefault(item[0].name, []).append(item)

    results, stopped = [], False
    try:
        for cname, items in groups.items():
            campaign = items[0][0]
            meta = campaign_meta_dir(cname)
            os.makedirs(meta, exist_ok=True)
            campaign_log = os.path.join(meta, 'fault_log.jsonl')
            print(f"\n{'#' * 60}\n# Campaign {cname}: {campaign.description}\n{'#' * 60}")
            # Relays first: the reset below needs IMU and TL data flowing
            relay = injector = lidar = resp = sup = haz = trelay = risk = None
            trelay_log = os.path.join(meta, 'traj_relay_log.jsonl')
            risk_log = os.path.join(meta, 'risk_log.jsonl')
            lidar_log = os.path.join(meta, 'lidar_fault_log.jsonl')
            resp_log = os.path.join(meta, 'response_relay_log.jsonl')
            sup_log = os.path.join(meta, 'supervisor_log.jsonl')
            try:
                obj_log = os.path.join(meta, 'object_fault_log.jsonl')
                haz_log = os.path.join(meta, 'hazard_log.jsonl')
                haz = None
                if campaign.fault.get('object_fault'):
                    relay = start_object_fault_injector(campaign, obj_log)
                else:
                    relay = start_object_relay(meta)
                if campaign.scenario:
                    haz = start_hazard_director(campaign, haz_log)
                # risk supervisor (2026-12-07): the trajectory relay whenever Autoware writes to
                # /planning/trajectory_autoware (else the controller has no trajectory); an ACTIVE
                # risk campaign refuses to run without it (its edits would be a silent no-op)
                tr_mode = traj_relay_mode()
                if campaign.risk_supervisor.get('mode') == 'active' and not tr_mode:
                    print('\n' + '!' * 70 + f'\n! {cname} runs the risk supervisor ACTIVE but Autoware publishes '
                          f'/planning/trajectory directly,\n! so its edits would be a silent no-op. Restart '
                          f'Autoware with\n!   ./Run_Autoware_Headless.sh --traj-relay\n' + '!' * 70)
                    stopped = True
                    break
                if tr_mode:
                    trelay = start_trajectory_relay(trelay_log)
                if campaign.risk_supervisor:
                    risk = start_risk_supervisor(campaign, risk_log, tr_mode)
                injector = start_fault_injector(campaign, campaign_log, args.arm)
                # LiDAR relay (2026-11-28): only when Autoware reads the faulted
                # clouds; a LiDAR campaign refuses to run otherwise.
                relay_mode = lidar_relay_mode()
                if (campaign.fault.get('lidar_fault') or campaign.fault.get('relay_only')) and not relay_mode:
                    print('\n' + '!' * 70 + f'\n! {cname} is a LiDAR-fault campaign but Autoware reads AWSIM\'s clouds '
                          f'directly,\n! so the fault would be a silent no-op. Restart Autoware with\n'
                          f'!   ./Run_Autoware_Headless.sh --lidar-relay\n' + '!' * 70)
                    stopped = True
                    break
                if relay_mode:
                    lidar = start_lidar_injector(campaign, lidar_log, args.arm)
                # live supervisor (2026-12-05): the response relay whenever Autoware reads its
                # outputs; an ACTIVE campaign refuses to run otherwise (its commands would no-op)
                sv_mode = supervisor_relay_mode()
                if campaign.supervisor.get('mode') == 'active' and not sv_mode:
                    print('\n' + '!' * 70 + f'\n! {cname} runs the live supervisor in ACTIVE mode but Autoware reads '
                          f'the sensors directly,\n! so its responses would be a silent no-op. Restart Autoware with\n'
                          f'!   ./Run_Autoware_Headless.sh --supervisor   (plus --lidar-relay for LiDAR faults)\n'
                          + '!' * 70)
                    stopped = True
                    break
                if sv_mode:
                    resp = start_response_relay(resp_log)
                if campaign.supervisor:
                    sup = start_supervisor(campaign, sup_log)
                print('\nInitial vehicle reset...')
                reset_with_retry()
                time.sleep(3)
                for i, (_, gid, _) in enumerate(items):
                    # Restrict the injector's zone matching to this trial's goal
                    R.set_fault_injector_goal(gid)
                    if lidar is not None:
                        set_lidar_injector_goal(gid)
                    if sup is not None:
                        clear_external_emergency()
                        set_supervisor_goal(gid)
                    if haz is not None:
                        set_node_goal('/hazard_director', gid)
                    if campaign.fault.get('object_fault'):
                        set_node_goal('/object_fault_injector', gid)
                    config = TrialConfig(campaign=campaign, goal=goals[gid], trial_num=next_trial_num(cname, gid), arm=args.arm)
                    n_mrm = mrm_flapping()
                    if n_mrm > HEALTH_MAX_TRIGGERS:
                        print('\n' + '!' * 70 + f'\n! {n_mrm} MRM triggers in {HEALTH_WINDOW_S:.0f}s '
                              f'while parked: this Autoware launch is in the MRM-flapping state.'
                              f'\n! No trial recorded. Restart Autoware, then re-run the same command.'
                              + '\n' + '!' * 70)
                        stopped = True
                        break
                    t0 = time.time()
                    runner = TrialRunner(config)
                    runner.run()
                    t1 = time.time()
                    if sup is not None:
                        set_supervisor_goal('none')    # pause v3 before the reset (no core between trials)
                    write_trial_fault_log(campaign_log, config.fault_log_file, t0, t1)
                    if lidar is not None:
                        append_trial_log(lidar_log, config.fault_log_file, t0, t1)
                    if resp is not None:
                        append_trial_log(resp_log, config.fault_log_file, t0, t1)
                    if sup is not None:
                        append_trial_log(sup_log, config.fault_log_file, t0, t1)
                    if haz is not None:
                        append_trial_log(haz_log, config.fault_log_file, t0, t1)
                    if trelay is not None:
                        append_trial_log(trelay_log, config.fault_log_file, t0, t1)
                    if risk is not None:
                        append_trial_log(risk_log, config.fault_log_file, t0, t1)
                    if campaign.fault.get('object_fault'):
                        append_trial_log(obj_log, config.fault_log_file, t0, t1)
                    issues = runner.validate(t0)
                    if resp is not None or sup is not None:
                        issues += supervisor_issues(config.fault_log_file, campaign, resp is not None)
                    if campaign.scenario or campaign.fault.get('object_fault'):
                        issues += hazard_issues(config.fault_log_file, campaign)
                    if trelay is not None or campaign.risk_supervisor:
                        issues += risk_issues(config.fault_log_file, campaign, trelay is not None)
                    if lidar is not None or campaign.fault.get('lidar_fault'):
                        issues += lidar_issues(config.fault_log_file, bool(campaign.fault.get('lidar_fault')))
                    runner.result.update({'valid': not issues, 'issues': issues})
                    config.save_result(runner.result)
                    results.append((config, runner.result))
                    if issues:
                        inv = os.path.join(DATA_DIR, cname, INVALID_DIR)
                        os.makedirs(inv, exist_ok=True)
                        dest = os.path.join(inv, f'{gid}_{os.path.basename(config.data_dir)}')
                        shutil.move(config.data_dir, dest)
                        print('\n' + '!' * 70 + f'\n! INVALID trial, moved to {dest}')
                        for s in issues:
                            print(f'!   - {s}')
                        print('!' * 70)
                        if args.on_invalid == 'stop':
                            stopped = True
                            break
                    if i < len(items) - 1 or cname != list(groups)[-1]:
                        print('\nResetting vehicle...')
                        reset_with_retry()
                        time.sleep(5)
            finally:
                _stop(relay, 'Object relay')
                _stop(haz, 'Hazard director')
                _stop(risk, 'Risk supervisor')
                _stop(trelay, 'Trajectory relay')
                _stop(injector, 'Fault injector')
                _stop(lidar, 'LiDAR fault relay')
                _stop(sup, 'Live supervisor')
                _stop(resp, 'Response relay')
                if sup is not None:
                    clear_external_emergency()
            if stopped:
                break
    except KeyboardInterrupt:
        print('\nStopped by user.')
        stopped = True

    print('\n' + '=' * 60 + '\nSUMMARY\n' + '=' * 60)
    for config, r in results:
        tag = 'valid  ' if r.get('valid') else 'INVALID'
        print(f"  {tag} {config.experiment_id}: {r.get('status')} "
              f"(MRM {r.get('mrm_trigger_count', 0)}, {r.get('driving_time', 0):.0f}s)")
    left = len(build_plan(campaigns, goals_filter, args.trials))
    print(f'\n{left} trials still to run for: {" ".join(names)}')
    if left:
        print('Restart Autoware (Terminal 2), then re-run the same command.')
    if stopped:
        print('Stopped early (invalid trial or Ctrl+C): check the messages above first.')
    return 1 if stopped else 0


if __name__ == '__main__':
    exit_code = 1
    try:
        exit_code = main()
    finally:
        if 'ros_utils' in sys.modules:
            try:
                sys.modules['ros_utils'].shutdown_ros()
            except Exception:
                pass
    # rclpy destructors throw on the normal exit path ("terminate called
    # without an active exception"); os._exit skips them, so flush first.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(exit_code)
