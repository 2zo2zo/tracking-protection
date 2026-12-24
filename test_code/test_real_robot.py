"""Raspbot V2 physical test runner (install in test_code).

옵션 없이 실행하면 카메라로 보고 스스로 끼어들기 시작: python3 test_code/test_real_robot.py
Run from the repository root: python3 test_code/test_real_robot.py --preflight
python3 test_code/test_real_robot.py --mq-guard-test --mq-seconds 30
python test_real_robot.py --demo
python3 test_code/test_real_robot.py --ultrasonic-test
python3 test_code/test_real_robot.py --rear-camera --weights yolov8n.pt
python test_real_robot.py --guard-drive --manual-world-x --guided-setup --weights <local.pt> --motor-ids <FL RL FR RR> --wheel-signs <FL RL FR RR>
python test_real_robot.py --input frames.jsonl
python test_real_robot.py --input -
python test_real_robot.py --camera-view
python test_real_robot.py --camera --coordinate-calib calib_pan90_tilt10.npz --lane-only
python test_real_robot.py --camera --weights yolov8n.pt

The demo/replay CLI never imports a motor driver or sends PWM.
--motor-check and --hardware are separate supervised physical modes.
Real-data mode requires
verified config; demo uses synthetic geometry and an ideal discrete plant.
StationaryGuardTest.step() can be called by the existing behavior_manager
for a supervised, separately validated test. It returns a proposal, NOT a
motor authorization. The manager must own the drive, stop and watchdog.
"""
import argparse
import importlib.util
import signal
import subprocess
import csv
import json
import math
import sys
import time
from pathlib import Path

if __name__ == "__main__":
    print("[test_real_robot] Starting; loading project modules...", flush=True)

# test_code is a sibling of avoidance_side in the Git repository.
HERE = Path(__file__).resolve().parent
ALGORITHM_DIR = HERE if (HERE / "config.py").is_file() else HERE.parent / "avoidance_side"
sys.path.insert(0, str(ALGORITHM_DIR.parent))
sys.path.insert(0, str(ALGORITHM_DIR))

import config as cfg
from coordinate_transform import (CoordinateResultBridge, resolve_front_calibration,
                                  load_front_calibration, load_coordinate_provider,
                                  load_rear_calibration, project_rear_pixel,
                                  rear_display_to_calibration_pixel, MQGuardAdapter, TeamMQReader, team_payload_preview)
from prediction_side import PredictionSide, PredictionResult, CUTIN_DISTANCE
from cutin_side import CutinSide

ZERO = (0, 0, 0)
APPROACH_DISTANCE = cfg.APPROACH_DISTANCE


def finite(value):
    v = float(value)
    if not math.isfinite(v):
        raise ValueError("non-finite value")
    return v


class StationaryGuardTest:
    """One visible worker only; one trial; no NORMAL/LKAS movement.

    Input frame (proposal, not a new network protocol):
      {"t": acquisition timestamp, "area_clear": bool,
       "robot": {"t": same timestamp, "ok": true, "y": lane-relative m,
                 "world_x": measured track x in m, "psi_deg": heading error,
                 "lane_width": m, "lane_mode": "both"},
       "workers": [{"id":int,"x":robot-relative forward m,
                    "y":robot-relative left m,"vx":m/s,"vy":m/s,
                    "dist_to_line":signed work-side distance m,
                    "zone":"observe|approach|block",
                    "move":"to_line|away|along|still",
                    "enter_prob":0..1,"visible":bool}]}
    t and now_ts must share a clock. world_x is independently measured, not
    estimated by integrating PWM. Frame: x forward, y left, psi left-positive.
    """
    def __init__(self, demo=False):
        self.demo = bool(demo)
        if demo:
            line, side = cfg.LEFT_TAPE_OUTER_Y, 1
            # Synthetic geometry ONLY; not operating safety settings.
            p = PredictionSide(line, side, cfg.CLEAR_DISTANCE, cfg.CLEAR_HOLD, cfg.MAX_AGE)
            c = CutinSide(line_y=line, road_side=side,
                          robot_length=cfg.ROBOT_LENGTH, robot_width=cfg.ROBOT_WIDTH,
                          worker_radius=.010, margin=.005, allowance=.002)
            self.bridge = CoordinateResultBridge(p, c, max_alignment_deg=0., frame_verified=True)
        else:
            self.bridge = CoordinateResultBridge.from_config()
            if not self.bridge.frame_verified or self.bridge.max_alignment_deg is None:
                raise ValueError('confirm camera/coordinate frame and alignment')
            # This test assumes the confirmed 60 cm region is centred at lane y=0.
            if not math.isclose(cfg.AREA_WIDTH, .60, abs_tol=1e-9):
                raise ValueError("confirm AREA_WIDTH=0.60 for this specific test layout")
            for key in ('STOP_DELAY', 'STOP_DISTANCE'):
                val = getattr(cfg, key, None)
                if val is None or finite(val) < 0:
                    raise ValueError(f"measure {key} before real-data test")
            if self.bridge.controller.allowance < cfg.STOP_DISTANCE:
                raise ValueError("PATH_ALLOWANCE must cover measured stopping distance plus other uncertainty")
        self.cut = self.bridge.controller
        self.line, self.side = self.cut.line, self.cut.side
        self.rows = []
        self.last_t = None
        self.fault = False
        self.stop_reason = None
        self.done = False
        self.first_id = None
        self.started = False
        self.start_position = None

    def _stop(self, reason):
        self.fault = True
        self.stop_reason = reason
        self.cut.fault = True
        return dict(mode='STOP', cmd=ZERO, target=None, reason=reason,
                    selected_id=None, distance=None, tracking_error=None)

    def step(self, frame, *, now_ts):
        """Evaluate one fresh frame. No direct actuation. STOP remains latched."""
        if self.fault:
            return self._stop('latched_stop')
        if self.done:
            return dict(mode='RELEASE', cmd=ZERO, target=None, reason='trial_complete',
                        selected_id=self.first_id, distance=None, tracking_error=None)
        try:
            t, now = finite(frame['t']), finite(now_ts)
            if not 0 <= now-t <= cfg.MAX_AGE + 1e-9:
                raise ValueError('stale_frame')
            if self.last_t is not None and not 0 < t-self.last_t <= cfg.MAX_AGE + 1e-9:
                raise ValueError('timestamp_gap_or_duplicate')
            self.last_t = t
            robot = dict(frame['robot'])
            if abs(finite(robot['t'])-t) > 1e-9:
                raise ValueError('unsynchronized_robot_pose')
            rx, ry = finite(robot['world_x']), finite(robot['y'])
            psi = finite(robot['psi_deg'])
            limit = finite(self.bridge.max_alignment_deg)
            if abs(psi) > limit:
                raise ValueError('robot_not_aligned')
            # Use existing fixed-heading route planner only for near-aligned robot.
            if frame.get('area_clear') is not True or robot.get('ok') is not True:
                raise ValueError('blocked_or_invalid_pose')
            workers = frame['workers']
            if not isinstance(workers, list) or len(workers) != 1:
                raise ValueError('single_worker_trial_required')
            w = workers[0]
            wid = w['id']
            if type(wid) is not int or w['visible'] is not True:
                raise ValueError('worker_not_visible_or_invalid_id')
            if self.first_id is not None and wid != self.first_id:
                raise ValueError('worker_id_changed')
            self.first_id = wid
            x, y = finite(w['x']), finite(w['y'])
            finite(w['vx']); finite(w['vy'])
            d = finite(w['dist_to_line'])
            prob = finite(w['enter_prob'])
            zone, move = w['zone'], w['move']
            if not 0 <= prob <= 1 or zone not in ('observe','approach','block') or move not in ('to_line','away','along','still'):
                raise ValueError('invalid_worker_state')
            # The test adapter maps robot axes into the existing common lane frame.
            a = math.radians(psi)
            lx = x*math.cos(a) - y*math.sin(a)
            ly = ry + x*math.sin(a) + y*math.cos(a)
            if abs(self.side*(self.line-ly)-d) > self.cut.allowance + 1e-9:
                raise ValueError('distance_or_coordinate_frame_mismatch')
            # Approach is a test-policy trigger, NOT a calibrated probability.
            # enter_prob is logged, never treated as an absolute probability.
            forecast = (zone == 'approach' and move == 'to_line'
                        and 0 < d <= APPROACH_DISTANCE + 1e-9)
            # Trial must begin safely outside approach region, from rest.
            if self.start_position is None:
                if d <= APPROACH_DISTANCE or forecast or zone != 'observe':
                    raise ValueError('start_outside_45cm_required')
                self.start_position = (rx, ry)
            # Check the whole robot stays inside the 1.8 x 0.6 test region.
            # Reserve configured extra allowance at all edges.
            pad = self.cut.allowance
            hx = self.cut.length/2 + pad
            hy = self.cut.width/2 + pad
            if not (hx <= rx <= 1.8-hx and -.30+hy <= ry <= .30-hy):
                raise ValueError('test_region_boundary')
            obs = dict(t=t, id=wid, x=lx, y=ly, distance=d,
                       will_enter_20cm=forecast, valid=True, src='meas')
            decision = self.bridge.update([obs], robot, now_ts=now, area_clear=True)
            c = decision.control
            cmd = tuple(c.cmd) if c.mode == 'CUT_IN' else ZERO
            reason = c.reason
            mode = c.mode
            # Check nominal next segment against experiment edges as well.
            # Real braking, slip and timing still require external supervision.
            if cmd != ZERO:
                sx, sy = cmd_speed(cmd)
                nx, ny = rx+sx*cfg.DT, ry+sy*cfg.DT
                if not (hx <= nx <= 1.8-hx and -.30+hy <= ny <= .30-hy):
                    mode, cmd, reason = 'STOP', ZERO, 'next_step_outside_test_region'
            if mode == 'STOP' or not decision.valid:
                self.fault = True
                self.cut.fault = True
                mode, cmd = 'STOP', ZERO
                if not decision.valid:
                    reason = decision.reason
                self.stop_reason = reason
            # Signed disk-to-rectangle gap and road clearance, measured pose.
            qx, qy = abs(lx)-self.cut.length/2, abs(ly-ry)-self.cut.width/2
            worker_gap = math.hypot(max(qx,0.),max(qy,0.)) + min(max(qx,qy),0.) - self.cut.radius
            road_gap = self.side*(self.line-ry)-self.cut.width/2
            if min(worker_gap,road_gap) < self.cut.margin+self.cut.allowance-1e-9:
                self.fault = self.cut.fault = True
                mode, cmd, reason = 'STOP', ZERO, 'measured_clearance_violation'
                self.stop_reason = reason
            target = None if c.target is None else (rx+c.target[0], c.target[1])
            error = None if target is None else math.dist((rx,ry), target)
            if mode == 'CUT_IN':
                self.started = True
            if self.started and mode == 'RELEASE':
                self.done = True
            row = dict(t=t, selected_id=wid, distance=d, zone=zone, move=move,
                       enter_prob=prob, worker_x=rx+lx, worker_y=ly,
                       robot_x=rx, robot_y=ry, target_x=None if target is None else target[0],
                       target_y=None if target is None else target[1], mode=mode,
                       pwm_x=cmd[0], pwm_y=cmd[1], pwm_z=cmd[2], reason=reason,
                       tracking_error=error, worker_gap=worker_gap, road_gap=road_gap)
            self.rows.append(row)
            return dict(mode=mode,cmd=cmd,target=target,reason=reason,
                        selected_id=wid,distance=d,tracking_error=error)
        except (ValueError, TypeError, KeyError, OverflowError, IndexError) as exc:
            return self._stop(str(exc))

    def checks(self):
        rows = self.rows
        entries = [i for i,r in enumerate(rows) if r['mode']=='CUT_IN']
        holds = [i for i,r in enumerate(rows) if r['mode']=='HOLD']
        releases = [i for i,r in enumerate(rows) if r['mode']=='RELEASE']
        first = entries[0] if entries else None
        pre = rows[:first] if first is not None else rows
        # Require real/fixture measured robot displacement, not just PWM output.
        held_positions = [(rows[i]['robot_x'],rows[i]['robot_y']) for i in holds]
        initial = self.start_position
        return {
            'Stationary before approach': bool(pre and initial and
                pre[-1]['t']-pre[0]['t'] >= 1.0-1e-9 and
                all(r['mode']=='NORMAL' and r['pwm_x']==r['pwm_y']==r['pwm_z']==0
                    and math.dist(initial,(r['robot_x'],r['robot_y'])) <= self.cut.tolerance for r in pre)),
            'Early CUT_IN (before 20 cm)': bool(first is not None and rows[first]['distance']>.20),
            'Guard target reached': bool(first is not None and holds and first<holds[0]),
            'Measured following displacement': bool(held_positions and
                held_positions[-1][0]-held_positions[0][0] > .03 and
                rows[holds[-1]]['worker_x']-rows[holds[0]]['worker_x'] > .03 and
                any(r['move']=='along' for r in rows[holds[0]:holds[-1]+1])),
            'Measured clearance in sampled frames': bool(rows and all(
                min(r['worker_gap'],r['road_gap']) >= self.cut.margin+self.cut.allowance-1e-9 for r in rows)),
            'HOLD error within configured tolerance': bool(holds and all(
                rows[i]['tracking_error'] is not None and rows[i]['tracking_error'] <= self.cut.tolerance+1e-9 for i in holds)),
            'RELEASE after HOLD': bool(holds and releases and holds[-1]<releases[-1]),
            'No unexpected STOP': not self.fault,
            'No rotation or mixed axis': bool(rows and all(r['pwm_z']==0 and not(r['pwm_x'] and r['pwm_y']) for r in rows)),
        }


def cmd_speed(cmd):
    x,y,z = cmd
    if z or (x and y) or max(abs(x),abs(y)) > cfg.MOTOR_COMMAND_LIMIT:
        raise ValueError('invalid_pwm')
    if not x and not y:
        return 0.,0.
    table = ((cfg.FORWARD_SPEED_CALIBRATION if x>0 else cfg.BACKWARD_SPEED_CALIBRATION)
             if x else (cfg.LEFT_SPEED_CALIBRATION if y>0 else cfg.RIGHT_SPEED_CALIBRATION))
    value = x or y
    speed = dict(table).get(abs(value),0.)
    if not 0 < speed <= cfg.GUARD_SPEED_REFERENCE+1e-9:
        raise ValueError('unmeasured_or_excess_pwm')
    speed = math.copysign(speed,value)
    return (speed,0.) if x else (0.,speed)


def demo_frames(test):
    """Synthetic demonstration only: no actual motor/camera accesses."""
    rx,ry = .45,0.
    previous = (.9, test.line-.49)
    for k in range(round(32./cfg.DT)+1):
        t = round(k*cfg.DT,9)
        # Remain outside 45 cm for 2 s; approach slowly; then walk along line.
        if t<2:
            d,wx,move = .49,.9,'still'
        elif t<14:
            d,wx,move = .49-(t-2)*(.292/12),.9,'to_line'
        elif t<23:
            d,wx,move = .198,.9+(t-14)*.025,'along'
        else:
            d,wx,move = min(.49,.198+(t-23)*.05),1.125,'away'
        wy = test.line-d
        zone = 'block' if d<=.20 else 'approach' if d<=.45 and move=='to_line' else 'observe'
        w = dict(id=1,x=wx-rx,y=wy-ry,vx=(wx-previous[0])/cfg.DT if k else 0.,
                 vy=(wy-previous[1])/cfg.DT if k else 0.,dist_to_line=d,zone=zone,
                 move=move,enter_prob=0.8 if move=='to_line' else 0.1,visible=True)
        previous = wx,wy
        frame=dict(t=t,area_clear=True,robot=dict(t=t,ok=True,y=ry,world_x=rx,
                   psi_deg=0.,lane_width=cfg.LANE_WIDTH,lane_mode='both'),workers=[w])
        result=test.step(frame,now_ts=t)
        if result['mode']=='STOP' or test.done:
            break
        vx,vy=cmd_speed(result['cmd'])
        rx+=vx*cfg.DT; ry+=vy*cfg.DT
    return test



class DirectMotor:
    """Direct manufacturer library; only supervised finite pulses.

    Order: front-left, rear-left, front-right, rear-right. IDs and forward
    signs MUST be verified on the supported robot before floor operation.
    Python cleanup is not a hardware watchdog or emergency stop.
    """
    def __init__(self, ids, signs, *, driver=None):
        if len(ids)!=4 or len(signs)!=4 or sorted(ids) not in ([0,1,2,3],[1,2,3,4]) or any(v not in (-1,1) for v in signs):
            raise ValueError('invalid motor IDs or signs')
        self.ids, self.signs = tuple(ids), tuple(signs)
        if driver is None:
            from Raspbot_Lib import Raspbot
            driver = Raspbot()
        self.bot = driver
        self.stop()

    def stop(self):
        errors = []
        for i in self.ids:
            try:
                self.bot.Ctrl_Muto(i, 0)
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError('stop command failed: use physical power cutoff: ' + '; '.join(errors))

    def pulse(self, values, duration):
        if len(values)!=4 or any(type(v) is not int or abs(v)>12 for v in values):
            raise ValueError('trial PWM limit exceeded')
        if not 0 < duration <= .1:
            raise ValueError('trial pulse must be <=0.1s')
        self.stop()
        try:
            for i,sign,v in zip(self.ids,self.signs,values):
                self.bot.Ctrl_Muto(i,sign*v)
            time.sleep(duration)
        finally:
            self.stop()

    def axis(self, cmd, duration):
        cmd_speed(cmd)  # reuse calibrated command validation
        x,y,z = cmd
        if z or (x and y) or x<0:
            raise ValueError('manual trial permits forward/sideways only')
        self.pulse((x-y,x+y,x+y,x-y),duration)


def read_number(prompt, minimum, inclusive=True):
    value=finite(input(prompt))
    if value<minimum or (not inclusive and value==minimum):
        raise ValueError('invalid measurement')
    return value


def motor_check(args):
    print('WHEEL CHECK ONLY: lift and support robot, nobody near wheels, physical cutoff ready.')
    if input('Type LIFTED to proceed: ').strip()!='LIFTED': return 2
    motor=DirectMotor(args.motor_ids,args.wheel_signs)
    try:
        for k,label in enumerate(('front-left','rear-left','front-right','rear-right')):
            if input(f'{label}, ID {motor.ids[k]}: type GO for one +PWM pulse: ').strip()!='GO':
                return 2
            values=[0]*4; values[k]=7
            motor.pulse(tuple(values),.1)
            if input('Correct wheel and forward sign? Type YES: ').strip()!='YES':
                print('STOP: correct the mapping/sign before any floor test.'); return 2
        print('Individual wheel direction check completed. Verify left/right chassis motion separately in an empty test area.')
        return 0
    finally:
        motor.stop()


def manual_hardware(args, live=None):
    """Physically drive short supervised pulses from real measured snapshots.

    Deliberately NOT camera tracking, and NOT the timed live-input bridge.
    Motors are stopped during measurements. Fresh operator observations are
    used one at a time, so no synthetic sensor timestamps are generated.
    """
    print('MQ-ASSISTED STEP TEST: calibrated upstream detection + independent measurements.'
          if live else 'MANUAL STEP TEST: independent measurements.', flush=True)
    print('Use a stationary movable dummy, NOT a person; no LKAS or autonomous continuous motor output.', flush=True)
    print('Coordinates in cm: x from track start (0..180), y from lane centre (-30..30), left positive.')
    if not math.isclose(cfg.AREA_WIDTH,.60,abs_tol=1e-9):
        raise ValueError('AREA_WIDTH must be 0.60 in config.py')
    if input('Verified wheel direction, clear enclosed area, observer at physical power cutoff? Type READY: ').strip()!='READY':
        return 2
    side_raw=input('Traffic side / tape outer edge (+Y left or -Y right) [L/R]: ').strip().upper()
    if side_raw not in ('L','R'): raise ValueError('select L or R')
    side=1 if side_raw=='L' else -1
    line=side*.30
    if live is not None and side != live.side:
        raise ValueError("select the same traffic edge as --side")
    if live is not None:
        if input("Upstream metric coordinates verified against tape measurements, no other controller publishing motor commands? Type VERIFIED: ").strip() != "VERIFIED":
            return 2
    # Require experiment-specific measurements; never copy simulation margins.
    radius=read_number('Dummy ground occupancy radius (cm, >0): ',0,False)/100
    margin=read_number('Required clearance on each side (cm, >0): ',0,False)/100
    stop_dist=read_number('Measured worst stop distance at test PWM (cm): ',0)/100
    stop_delay=read_number('Measured worst stop delay at test PWM (s): ',0)
    allowance=read_number('Extra clearance including stopping distance, pose error, drift (cm): ',0,False)/100
    if allowance<=stop_dist:
        raise ValueError('allowance must exceed stopping distance to account for measurement/drift error')
    if cfg.DT>.1:
        raise ValueError('test step duration exceeds 0.1s')
    cut=CutinSide(line_y=line,road_side=side,robot_length=cfg.ROBOT_LENGTH,
                  robot_width=cfg.ROBOT_WIDTH,worker_radius=radius,margin=margin,
                  allowance=allowance,command_limit=min(12,cfg.MOTOR_COMMAND_LIMIT),dt=cfg.DT)
    min_space=cut.width+radius+2*(margin+allowance)
    print(f'Geometry minimum = {100*min_space:.2f} cm (not a dynamic safety limit).')
    print(f'Left clearance (robot to lane) = {100*(margin+allowance):.2f} cm, limit 20.00 cm')
    if margin+allowance> CUTIN_DISTANCE:
        raise ValueError('left clearance (margin+allowance) must be 20cm or less')
    motor=DirectMotor(args.motor_ids,args.wheel_signs)
    rows=[]; active=False; previous=None; fault=True; outcome='INCOMPLETE'
    initial=None; first_move=False; held=False; followed=False; first_hold_x=None
    locked_id=None
    t0=time.monotonic()
    try:
        for k in range(300):
            motor.stop()
            raw=input('\nrx ry wx wy in cm (or Q to stop): ').strip()
            if raw.upper()=='Q': break
            rx,ry,wx,wy=(finite(v)/100 for v in raw.split())
            if not (0<=wx<=1.8 and -.30<=wy<=.30):
                raise ValueError('dummy outside measured test region')
            d=side*(line-wy)
            sample=None
            if live is not None:
                sample=live.verify_measured(rx,ry,wx,wy,allowance)
                if locked_id is None:
                    locked_id=sample["id"]
                elif locked_id!=sample["id"]:
                    raise ValueError("worker ID changed; stop and restart")
                print(f'LIVE VERIFIED | id={locked_id} | sensor={sample["right_cm"]:.1f}cm | vy={sample["vy"]:.3f}m/s',flush=True)
            # Current robot-to-worker and road clearances are checked even in NORMAL.
            qx,qy=abs(wx-rx)-cut.length/2,abs(wy-ry)-cut.width/2
            gap=math.hypot(max(qx,0.),max(qy,0.))+min(max(qx,qy),0.)-radius
            road=side*(line-ry)-cut.width/2
            hx,hy=cut.length/2+allowance,cut.width/2+allowance
            def in_bounds(x,y): return hx<=x<=1.8-hx and -.30+hy<=y<=.30-hy
            if not in_bounds(rx,ry) or min(gap,road)<margin+allowance:
                raise ValueError('unsafe current clearance/boundary')
            if initial is None:
                if d<=.45: raise ValueError('start with dummy outside 45cm')
                initial=(rx,ry)
            move='still' if previous is None else ('to_line' if d<previous-.001 else 'away' if d>previous+.001 else 'along')
            previous=d
            # Test-only conservative trigger from measured movement, not enter_prob.
            request=(move=='to_line' and 0<d<=.45) or (0<d<=.20)
            # Keep protecting at along-motion outside 20cm. Release only when
            # dummy has retreated outside 45cm; not the production clear timer.
            clear=active and d>.45 and move=='away'
            # Do not ask the robot to move with a dummy closer than the team's
            # provisional 25 cm reference. This trial stays outside that zone.
            if d<.25 or d<=min_space:
                raise ValueError('dummy too close for supervised movement trial')
            pred=PredictionResult(d,request,clear,False,
                                  'mq_verified_measurement' if live else 'manual_measurement',
                                  (wx-rx,wy),1 if locked_id is None else locked_id)
            c=cut.update(pred,(0.,ry),robot_valid=True,area_clear=True)
            mode=c.mode; cmd=tuple(c.cmd) if mode=='CUT_IN' else ZERO
            target=None if c.target is None else (rx+c.target[0],c.target[1])
            active=cut.active
            print(f'{mode} | d={100*d:.1f}cm | target={target} | PWM={cmd} | {c.reason}')
            rows.append(dict(t=time.monotonic()-t0,robot_x=rx,robot_y=ry,worker_x=wx,worker_y=wy,
                             distance=d,move=move,mode=mode,pwm_x=cmd[0],pwm_y=cmd[1],
                             target_x=None if target is None else target[0],target_y=None if target is None else target[1],
                             worker_gap=gap,road_gap=road,reason=c.reason,executed=0))
            if mode=='STOP': raise ValueError(c.reason)
            if mode=='HOLD':
                held=True
                if first_hold_x is None: first_hold_x=rx
                if rx-first_hold_x>.03: followed=True
            if mode=='RELEASE':
                outcome='PASS' if first_move and held and followed else 'INCOMPLETE'
                fault=False
                break
            if cmd!=ZERO:
                sx,sy=cmd_speed(cmd)
                nx,ny=rx+sx*cfg.DT,ry+sy*cfg.DT
                if not in_bounds(nx,ny): raise ValueError('next step outside test area')
                print('Dummy and robot must remain still until this one pulse; keep path clear.')
                ready_at=time.monotonic()
                if input('Confirm measured pose/current clear path, type GO (other input stops): ').strip()!='GO': break
                if time.monotonic()-ready_at>5.: raise ValueError('manual observation expired; restart from stopped safe state')
                if live is not None:
                    latest=live.verify_measured(rx,ry,wx,wy,allowance)
                    if latest["id"]!=locked_id:
                        raise ValueError("worker ID changed before pulse")
                motor.axis(cmd,cfg.DT)
                rows[-1]['executed']=1
                first_move=True
                # Never keep a command active while waiting for next measurement.
                time.sleep(stop_delay)
        return 0 if outcome=='PASS' else 1
    except (ValueError,TypeError,KeyboardInterrupt,EOFError) as exc:
        print('STOP:',exc)
        return 1
    finally:
        motor.stop()
        if rows:
            path=Path(args.csv); path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('w',newline='',encoding='utf-8') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        print('Manual physical trial:',outcome,'| motor stop requested')
        print('Supervised step test only; not continuous autonomous tracking or dynamic safety validation.')


# ---------- Marker-free dual-camera experiment ----------
# Yellow tape colour range from supplied coordinate.py notes. It is a starting
# estimate; real lighting and distortion must be calibrated and verified.

def open_camera(which, args):
    import cv2
    width,height = (args.width,args.height) if which=='front' else (args.rear_width,args.rear_height)
    if which=='front' or args.rear_source!='picam':
        source=args.front_source if which=='front' else args.rear_source
        source=int(source) if str(source).isdigit() else source
        c=cv2.VideoCapture(source)
        c.set(cv2.CAP_PROP_FRAME_WIDTH,width)
        c.set(cv2.CAP_PROP_FRAME_HEIGHT,height)
        c.set(cv2.CAP_PROP_BUFFERSIZE,1)
        if not c.isOpened():
            c.release(); raise RuntimeError(f'{which} USB camera unavailable')
        return c
    from picamera2 import Picamera2
    c=Picamera2()
    c.configure(c.create_video_configuration(main={'size':(width,height),'format':'RGB888'}))
    c.start(); return c


def read_camera(c):
    # Timestamp here bounds local processing, not the sensor exposure age.
    t=time.monotonic()
    if hasattr(c,'capture_array'):
        frame=c.capture_array('main')
    else:
        ok,frame=c.read()
        if not ok: raise RuntimeError('camera read failed')
    if frame is None or frame.ndim!=3 or frame.shape[2]!=3:
        raise RuntimeError('invalid camera image')
    return frame,t


def close_camera(c):
    if hasattr(c,'capture_array'):
        try: c.stop()
        finally: c.close()
    else: c.release()


def camera_view(args):
    """Camera reception only: no calibration, YOLO or motor driver required."""
    import cv2
    cams=[]
    try:
        cams.append(open_camera('front',args))
        if not args.front_only: cams.append(open_camera('rear',args))
        while True:
            for name,c in zip(('front','rear'),cams):
                frame,_=read_camera(c)
                if name=='rear': frame=cv2.rotate(frame,cv2.ROTATE_180)
                cv2.imshow(name,frame)
            if cv2.waitKey(1)&255 in (ord('q'),27): return 0
    finally:
        for c in cams: close_camera(c)
        cv2.destroyAllWindows()


# Resolve from the repository, independent of the TigerVNC terminal cwd.
# The screenshot shows a manual/mode1_team (font may read as model_team)
# folder. Support both spellings, and the previous coordinate/ location.
REPO_ROOT = ALGORITHM_DIR.parent


def resolve_test_calibration(which, override=None):
    """Find exactly the named camera file; never use a front file for rear."""
    if which not in ("front", "rear"):
        raise ValueError("unknown calibration camera")
    filename = cfg.FRONT_CALIBRATION if which == "front" else cfg.REAR_CALIBRATION
    if override is not None:
        path = Path(override).expanduser()
        candidates = [path] if path.is_absolute() else [REPO_ROOT / path, Path.cwd() / path]
        if not path.is_absolute() and len(path.parts) == 1:
            candidates.extend([REPO_ROOT / "manual" / "mode1_team" / path,
                               REPO_ROOT / "manual" / "model_team" / path,
                               REPO_ROOT / "coordinate" / path, ALGORITHM_DIR / path])
            if which == "rear":
                candidates.append(REPO_ROOT / "avoidance_rear" / path)
    else:
        name = Path(filename)
        if name.is_absolute():
            candidates = [name]
        elif len(name.parts) > 1:
            candidates = [REPO_ROOT / name]
        else:
            candidates = [
                REPO_ROOT / "manual" / "mode1_team" / name,
                REPO_ROOT / "manual" / "model_team" / name,
                REPO_ROOT / "coordinate" / name,
                ALGORITHM_DIR / name,
            ]
            if which == "rear":
                candidates.append(REPO_ROOT / "avoidance_rear" / name)
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    flag = "--coordinate-calib" if which == "front" else "--rear-calib"
    raise FileNotFoundError(
        f"{which} calibration missing: {filename}; searched "
        + "; ".join(str(c) for c in candidates)
        + f". Set {flag} to the correct NPZ path.")


def calibration_inspect(path=None):
    """Inspect the active calibration (no camera or motor)."""
    return load_front_calibration(resolve_test_calibration("front", path))


def load_test_rear_calibration(path=None):
    return load_rear_calibration(resolve_test_calibration("rear", path))


def inspect_calibrations(args):
    path = resolve_test_calibration("front", args.coordinate_calib)
    h, size = load_front_calibration(path)
    print("FRONT:", path, size, h, flush=True)
    if args.front_only:
        print("Front-only calibration check: rear not requested.", flush=True)
        return
    rear = load_test_rear_calibration(args.rear_calib)
    print("REAR:", rear.path, rear.image_size)
    print("H (ground):", rear.H)
    print("H_worker (worker-foot diagnostic):", rear.H_worker)
    print("Rear camera frame has not been registered to the guard frame.")


def draw_rear_diagnostic(frame, calibration, model=None, args=None):
    """Display rear-only calibration-local ground view. Never returns commands."""
    import cv2
    import numpy as np
    size = (frame.shape[1], frame.shape[0])
    if size != calibration.image_size:
        raise ValueError(f"rear image {size} != calibration {calibration.image_size}")
    # A diagnostic grid in the supplied H's local axes, not a road/global map.
    scale = 200.0
    x_min, x_max, y_min, y_max = -.6, .6, .10, 2.5
    A = np.array([[scale, 0, -x_min*scale],
                  [0, -scale, y_max*scale], [0, 0, 1]], dtype=float)
    bev = cv2.warpPerspective(frame, A @ calibration.H,
        (round((x_max-x_min)*scale), round((y_max-y_min)*scale)))
    # Detection/display uses upright image; H and H_worker use original raw pixels.
    image = cv2.rotate(frame, cv2.ROTATE_180)
    if model is not None:
        result = model.predict(image, classes=[args.person_class], conf=args.confidence,
                               imgsz=320, verbose=False)[0]
        boxes = result.boxes
        if boxes is not None:
            for x1,y1,x2,y2 in boxes.xyxy.cpu().numpy():
                u, v = float((x1+x2)/2), float(y2)
                cv2.rectangle(image,(int(x1),int(y1)),(int(x2),int(y2)),(0,255,0),2)
                if v >= size[1]-2:
                    continue  # clipped feet do not provide trustworthy ground point
                try:
                    raw_u,raw_v = rear_display_to_calibration_pixel(u,v,frame_size=size)
                    a,b = project_rear_pixel(calibration,raw_u,raw_v,frame_size=size,worker=True)
                    label=f"local ({a:.2f}, {b:.2f}) m"
                    cv2.putText(image,label,(int(x1),max(20,int(y1)-8)),
                                cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,0),2)
                    print("REAR H_worker (local):",a,b,flush=True)
                except ValueError:
                    pass
    cv2.putText(image,"REAR: LOCAL FRAME / NOT USED FOR CONTROL",(10,25),
                cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,255),2)
    cv2.imshow("Rear calibrated image",image)
    cv2.imshow("Rear BEV (raw H, local axes)",bev)


def rear_camera_test(args):
    """Standalone rear calibrated preview, with optional local YOLO; no motors."""
    import cv2
    calibration = load_test_rear_calibration(args.rear_calib)
    if (args.rear_width,args.rear_height) != calibration.image_size:
        raise ValueError("rear capture must match 1280x720 calibration")
    model = None
    if args.weights:
        from ultralytics import YOLO
        if not Path(args.weights).is_file():
            raise ValueError("provide local YOLO weights")
        model = YOLO(args.weights)
    camera = None
    try:
        camera = open_camera("rear",args)
        while True:
            frame,_ = read_camera(camera)
            draw_rear_diagnostic(frame,calibration,model,args)
            if cv2.waitKey(1)&255 in (ord("q"),27):
                return 0
    finally:
        if camera is not None:
            close_camera(camera)
        cv2.destroyAllWindows()


def guided_guard_setup():
    """Collect measured geometry/stop values for this supervised trial only.

    No guessed defaults, no config.py modification, no actuation in setup.
    A confirmed camera-origin transform and physical cutoff are prerequisites.
    """
    print("GUIDED CAMERA GUARD SETUP: measurements only, motors must be disabled.")
    print("All distances below use the actual 1.8 m x 0.60 m model.")
    if input("Front camera pan90/tilt10, 640x480, ground coordinate accuracy and robot axes verified? Type VERIFIED: ").strip() != "VERIFIED":
        raise ValueError("front camera alignment and metric accuracy not verified")
    side_text = input("Traffic side / outer tape edge [L/R]: ").strip().upper()
    if side_text not in ("L", "R"):
        raise ValueError("select L or R")
    side = 1 if side_text == "L" else -1
    radius = read_number("Dummy ground occupancy radius (cm, >0): ", 0, False)/100.0
    margin = read_number("Required clearance on each side (cm, >0): ", 0, False)/100.0
    stop_distance = read_number("Measured worst stopping distance at trial PWM (cm): ", 0)/100.0
    stop_delay = read_number("Measured worst stopping delay at trial PWM (s): ", 0)
    allowance = read_number("Extra allowance incl. braking distance, camera error, drift (cm, >0): ", 0, False)/100.0
    if allowance <= stop_distance:
        raise ValueError("allowance must exceed measured stopping distance")
    dx = finite(input("Verified front camera origin from chassis centre, lane X offset (cm; forward+): "))/100.0
    dy = finite(input("Verified front camera origin from chassis centre, lane Y offset (cm; left+): "))/100.0
    alignment = read_number("Validated max heading error (deg, 0..2): ", 0)
    if alignment > 2.0:
        raise ValueError("fixed-heading trial limit is 2 degrees")
    space = cfg.ROBOT_WIDTH + radius + 2*(margin+allowance)
    print(f"Measured guard-space requirement: {100*space:.2f} cm; left clearance {100*(margin+allowance):.2f} cm, limit 20.00 cm")
    if margin+allowance > CUTIN_DISTANCE:
        raise ValueError("left clearance (margin+allowance) must be 20cm or less")
    if input("Wheel map, stopping performance, obstacle-free enclosed corridor and physical cutoff observer verified? Type ENABLE: ").strip() != "ENABLE":
        raise ValueError("motion authorization not confirmed")
    cfg.ROAD_SIDE, cfg.ROAD_LINE = side, side*cfg.BOARD_WIDTH/2
    cfg.WORKER_RADIUS, cfg.MIN_MARGIN, cfg.PATH_ALLOWANCE = radius, margin, allowance
    cfg.STOP_DISTANCE, cfg.STOP_DELAY = stop_distance, stop_delay
    cfg.FRONT_ORIGIN_OFFSET_LANE = (dx, dy)
    cfg.COORDINATE_MAX_ALIGNMENT_DEG = alignment
    cfg.COORDINATE_ORIGIN_VERIFIED = cfg.COORDINATE_FRAME_VERIFIED = True
    cfg.HARDWARE_CONTROL_ENABLED = True
    print("Trial-local measured configuration accepted. No permanent config changes.")


def camera_run(args, drive=False):
    """Use the supplied FRONT CoordinateProcessor, raw rear preview only.

    The new pan90/tilt10 NPZ is the active front calibration. Rear has its
    own calibration, but is diagnostic-only until frame registration. No
    absolute chassis X is available from coordinate.py. Supervised pulses
    optionally accept independently measured world X; no synthetic odometry.
    """
    import cv2
    import numpy as np
    provider = load_coordinate_provider()
    from coordinate_transform import adapt_coordinate_result
    from prediction_side import select_most_dangerous
    path=resolve_test_calibration("front", args.coordinate_calib)
    if drive and path != resolve_test_calibration("front"):
        raise ValueError("physical trial must use the configured active front calibration")
    H,size=calibration_inspect(path)
    if not math.isclose(provider.BOARD_WIDTH,cfg.BOARD_WIDTH,abs_tol=1e-9) or not math.isclose(provider.LANE_WIDTH,cfg.LANE_WIDTH,abs_tol=1e-9):
        raise ValueError('coordinate.py and config.py lane geometry mismatch')
    if drive and args.guided_setup:
        if args.motor_ids is None or args.wheel_signs is None or not args.manual_world_x:
            raise ValueError("explicit motor map and --manual-world-x required")
        guided_guard_setup()
    if drive and cfg.HARDWARE_CONTROL_ENABLED is not True:
        raise ValueError('camera drive disabled in config; complete physical validation first')
    if drive and args.lane_only: raise ValueError('YOLO detection required for drive')
    if drive and not args.manual_world_x:
        raise ValueError('coordinate.py does not provide absolute X; use --camera for automatic coordinates or --camera-drive --manual-world-x for supervised pulses')
    if not args.lane_only:
        from ultralytics import YOLO
        if not args.weights or not Path(args.weights).exists(): raise ValueError('provide local YOLO weights with --weights')
        model=YOLO(args.weights)
    else: model=None
    proc=provider.CoordinateProcessor(H=H,img_size=size)
    # Do not use upstream primary: our own selector evaluates all workers.
    if drive:
        trial=StationaryGuardTest(demo=False);cut=trial.cut
        if not cfg.COORDINATE_ORIGIN_VERIFIED or cfg.FRONT_ORIGIN_OFFSET_LANE is None:
            raise ValueError('measure and verify front camera origin offset relative to chassis')
        offset=tuple(cfg.FRONT_ORIGIN_OFFSET_LANE)
        if args.motor_ids is None or args.wheel_signs is None: raise ValueError('explicit motor IDs and signs required')
        if args.front_only: raise ValueError('rear visual supervision required for this drive trial')
        if cfg.DT>.1: raise ValueError('pulse duration exceeds trial limit')
        cut.limit=min(cut.limit,12)
        if cut.margin+cut.allowance>CUTIN_DISTANCE:
            raise ValueError('left clearance (margin+allowance) must be 20cm or less')
        if input('Dummy only, calibrated front mount, motor mapping and stopping verified, physical cutoff observer present? Type READY: ').strip()!='READY': return 2
    else:
        cut=StationaryGuardTest(demo=True).cut
        if args.side=='right':cut.line=-.30;cut.side=-1
        offset=(0.,0.) if cfg.FRONT_ORIGIN_OFFSET_LANE is None else tuple(cfg.FRONT_ORIGIN_OFFSET_LANE)
        print('PREVIEW ONLY: front calibration camera-origin coordinates, synthetic clearance settings; no motor.')
    if size!=(args.width,args.height): raise ValueError('set --width 640 --height 480 to match active front calibration')
    print(f'FRONT calibration: {path}; {size}')
    rear_calibration = None
    if not args.front_only:
        rear_calibration = load_test_rear_calibration(args.rear_calib)
        if (args.rear_width,args.rear_height) != rear_calibration.image_size:
            raise ValueError('rear capture resolution does not match calibration')
        print(f'REAR calibration: {rear_calibration.path}; {rear_calibration.image_size}; diagnostic only')
    front=rear=motor=sonar=None; rows=[]; active=False; locked_id=None; finished=False
    moved=False; held=False; right_warning=None
    try:
        front=open_camera('front',args)
        if not args.front_only: rear=open_camera('rear',args)
        if args.right_ultrasonic:
            from cutin_side import RightUltrasonicSensor, RightProximityWarning
            sonar=RightUltrasonicSensor()
            right_warning=RightProximityWarning()
        if drive: motor=DirectMotor(args.motor_ids,args.wheel_signs)
        time.sleep(1.)
        while True:
            rx=None
            if motor:
                motor.stop()
                raw=input('Measured chassis X from track start in cm, or Q: ').strip()
                if raw.upper()=='Q': break
                rx=finite(raw)/100
                if input('Current corridor clear, dummy still during pulse? Type GO: ').strip()!='GO':break
            # Read only while motors are stopped. Sensor has no safety rating.
            # Saturation or invalid return cannot establish a clear corridor.
            us=None
            if sonar is not None:
                us=right_warning.update(sonar.read_cm())
                print(f'RIGHT ULTRASONIC: {us}',flush=True)
                if drive and (not us.sensor_valid or us.proximity_detected):
                    cut.fault=True
                    print('STOP: right ultrasonic near or unknown; no pulse')
                    break
            # Process rear diagnostics before capturing the front control frame;
            # never extend a stale front frame's permitted lifetime.
            if rear is not None:
                rear_frame,_=read_camera(rear)
                # Extra rear YOLO only in diagnostic mode; no rear detections enter PWM.
                draw_rear_diagnostic(rear_frame,rear_calibration,None if drive else model,args)
            frame,t=read_camera(front)
            if (frame.shape[1],frame.shape[0])!=size:raise ValueError('front image size not identical to calibration')
            boxes=[]
            if model is not None:
                result=model.predict(frame,classes=[args.person_class],conf=args.confidence,imgsz=320,verbose=False)[0]
                boxes=provider.from_ultralytics(result)
            output=proc.process(frame,boxes if model is not None else None,t=t)
            visual=provider.draw_on_image(frame.copy(),output.lane,proc.H,lane_debug=True)
            for d in boxes:
                cv2.rectangle(visual,(int(d.x1),int(d.y1)),(int(d.x2),int(d.y2)),(0,255,0),2)
            cv2.imshow('Front coordinate.py',visual)
            bev=provider.draw_bev(output.lane)
            if bev is not None:cv2.imshow('Front BEV',bev)
            if cv2.waitKey(1)&255 in (ord('q'),27):break
            if model is None:
                print('LANE ONLY',output.robot,flush=True);continue
            try:
                observations,robot=adapt_coordinate_result(output,line_y=cut.line,road_side=cut.side,
                    camera_origin_offset=offset)
                now=time.monotonic()
                print('Camera observations:',observations,'robot:',robot,flush=True)
                if abs(robot['psi_deg'])> (min(2.,finite(cfg.COORDINATE_MAX_ALIGNMENT_DEG)) if drive else 10.):
                    raise ValueError('heading exceeds fixed-axis limit')
                if abs(robot['lane_width']-cfg.LANE_WIDTH)>cfg.LANE_WIDTH*cfg.COORDINATE_LANE_WIDTH_TOL:
                    raise ValueError('lane width mismatch')
                if drive and len(observations)!=1:raise ValueError('one measured dummy required in supervised drive')
                # Camera and inference age is real, not simulator time. A slow
                # frame may still display boxes but never generates a command.
                selected,all_workers=select_most_dangerous(observations,now_ts=now,max_age=cfg.MAX_AGE,snapshot_t=t)
                d=selected.distance;ry=robot['y'];wx,wy=selected.x,selected.y
                source=next(w for w in observations if w['id']==selected.id)
                if locked_id is not None and selected.id!=locked_id:raise ValueError('active worker changed')
                if drive and not rows and d<=cfg.APPROACH_DISTANCE:raise ValueError('start outside approach region')
                if drive and d<.25:raise ValueError('dummy too close for supervised movement')
                request=selected.will_enter_20cm or 0<d<=.20 or (active and 0<d<=cfg.APPROACH_DISTANCE)
                clear=active and d>cfg.APPROACH_DISTANCE and source['move']=='away'
                # Test policy uses supplied velocity only; no fabricated enter_prob.
                pred=PredictionResult(d,request,clear,d<=0,'front_camera_test',(wx,wy),selected.id)
                c=cut.update(pred,(0.,ry),robot_valid=True,area_clear=True,
                             other_workers=tuple((w.x,w.y) for w in all_workers if w.id!=selected.id))
                active=cut.active
                locked_id=selected.id if active else None
                cmd=tuple(c.cmd) if c.mode=='CUT_IN' else ZERO
                row=dict(t=t,worker_id=selected.id,worker_relative_x=wx,worker_y=wy,distance=d,
                         robot_x=rx,robot_y=ry,psi_deg=robot['psi_deg'],zone=source['zone'],move=source['move'],
                         mode=c.mode,pwm_x=cmd[0],pwm_y=cmd[1],target_relative_x=None if c.target is None else c.target[0],
                         target_y=None if c.target is None else c.target[1],age=now-t,reason=c.reason,executed=0,
                         right_distance_cm=None if us is None else us.distance_cm,
                         right_sensor_valid=None if us is None else us.sensor_valid,
                         buzzer_on=None if us is None else us.buzzer_on,
                         red_led_on=None if us is None else us.red_led_on)
                rows.append(row);print(row,flush=True)
                if c.mode=='STOP':raise ValueError(c.reason)
                if motor:
                    if c.mode=='HOLD': held=True
                    hx=cut.length/2+cut.allowance;hy=cut.width/2+cut.allowance
                    def in_bounds(x,y):return hx<=x<=cfg.STRAIGHT_TEST_LENGTH-hx and -cfg.AREA_WIDTH/2+hy<=y<=cfg.AREA_WIDTH/2-hy
                    qx,qy=abs(wx)-cut.length/2,abs(wy-ry)-cut.width/2
                    gap=math.hypot(max(qx,0),max(qy,0))+min(max(qx,qy),0)-cut.radius
                    road=cut.side*(cut.line-ry)-cut.width/2
                    if not in_bounds(rx,ry) or min(gap,road)<cut.margin+cut.allowance:raise ValueError('current measured clearance invalid')
                    if cmd!=ZERO:
                        sx,sy=cmd_speed(cmd)
                        if not in_bounds(rx+sx*cfg.DT,ry+sy*cfg.DT):raise ValueError('next step outside test area')
                        if time.monotonic()-t>cfg.MAX_AGE:raise ValueError('expired frame')
                        motor.axis(cmd,cfg.DT);rows[-1]['executed']=1;moved=True;time.sleep(cfg.STOP_DELAY)
                    if c.mode=='RELEASE':
                        finished=moved and held
                        print('PHYSICAL GUARD TRIAL:', 'SEQUENCE COMPLETE' if finished else 'INCOMPLETE')
                        break
            except (ValueError,TypeError,OverflowError) as exc:
                print('CAMERA STOP / no PWM:',exc,flush=True)
                if drive or active:cut.fault=True;break
        return 0 if not drive or finished else 1
    finally:
        try:
            if motor:motor.stop()
        finally:
            if sonar is not None: sonar.close()
            if front:close_camera(front)
            if rear:close_camera(rear)
            cv2.destroyAllWindows()
            if rows:
                path=Path(args.csv);path.parent.mkdir(parents=True,exist_ok=True)
                with path.open('w',newline='',encoding='utf-8') as f:
                    writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


def preflight(args):
    """Read-only readiness inspection; never imports or instantiates motor hardware."""
    root = ALGORITHM_DIR
    core = ('config.py', 'prediction_side.py', 'coordinate_transform.py',
            'target_position.py', 'cutin_side.py')
    print('=== RASPBOT V2 / READ-ONLY PREFLIGHT ===')
    bad = []
    for name in core:
        ok = (root/name).is_file()
        print(f'{name:32} {"OK" if ok else "MISSING"}')
        if not ok: bad.append(name)
    for name in ('numpy','cv2','ultralytics','picamera2','Raspbot_Lib','gpiozero'):
        try: ok = importlib.util.find_spec(name) is not None
        except (ImportError, ValueError): ok = False
        print(f'{name:32} {"FOUND" if ok else "NOT FOUND"} (module discovery only)')
    for name in (cfg.FRONT_CALIBRATION,):
        try:
            resolved = resolve_test_calibration("front", args.coordinate_calib)
            _, size = calibration_inspect(resolved)
            print(f'{name:32} OK {size} | {resolved}')
        except (OSError, ValueError, KeyError, ImportError) as exc:
            print(f'{name:32} NOT READY: {exc}')
    if args.front_only:
        print("Rear calibration not requested (--front-only).")
    else:
        try:
            rear = load_test_rear_calibration(args.rear_calib)
            print(f'{cfg.REAR_CALIBRATION:32} OK {rear.image_size} (H and H_worker) | {rear.path}')
        except (OSError, ValueError, KeyError, ImportError) as exc:
            print(f'{cfg.REAR_CALIBRATION:32} NOT READY: {exc}')
    print('Rear coordinate frame verified:',cfg.REAR_COORDINATE_FRAME_VERIFIED)
    print(f'Board: {cfg.STRAIGHT_TEST_LENGTH:.2f} x {cfg.AREA_WIDTH:.2f} m')
    print(f'Robot: {cfg.ROBOT_LENGTH:.5f} x {cfg.ROBOT_WIDTH:.5f} m')
    print('Risk: 0.20 m, early approach:',cfg.APPROACH_DISTANCE,'m')
    pending = []
    required = ('ROAD_LINE','ROAD_SIDE','WORKER_RADIUS','MIN_MARGIN',
                'PATH_ALLOWANCE','STOP_DELAY','STOP_DISTANCE',
                'FRONT_ORIGIN_OFFSET_LANE','COORDINATE_MAX_ALIGNMENT_DEG')
    for key in required:
        value = getattr(cfg,key,None)
        print(f'{key:32} {value if value is not None else "MEASURE / CONFIRM"}')
        if value is None: pending.append(key)
    for key in ('COORDINATE_FRAME_VERIFIED','COORDINATE_ORIGIN_VERIFIED',
                'HARDWARE_CONTROL_ENABLED'):
        value=getattr(cfg,key,False)
        print(f'{key:32} {value}')
        if value is not True: pending.append(key)
    try:
        space = cfg.ROBOT_WIDTH+cfg.WORKER_RADIUS+2*(cfg.MIN_MARGIN+cfg.PATH_ALLOWANCE)
        left = cfg.MIN_MARGIN+cfg.PATH_ALLOWANCE
        print(f'Guard space {100*space:.2f} cm from lane to dummy; left clearance {100*left:.2f} cm, limit 20.00 cm')
        if left > CUTIN_DISTANCE:
            pending.append('left clearance over 20 cm')
    except TypeError:
        print('20 cm guard geometry: not yet measurable with current settings')
    if not cfg.BACKWARD_SPEED_CALIBRATION:
        print('Reverse is unmeasured and prohibited in physical tests.')
    if pending:
        print('CAMERA DRIVE BLOCKED: '+', '.join(pending))
    else:
        print('All listed settings supplied; still requires physical validation.')
    print('No motor output. Team MQ/behavior_manager not connected in this test.')
    return 2 if bad else 0


def axis_check(args):
    """One finite calibrated pulse, empty test area, not a guard trial."""
    direction = args.axis
    table = {'forward': cfg.FORWARD_SPEED_CALIBRATION,
             'left': cfg.LEFT_SPEED_CALIBRATION,
             'right': cfg.RIGHT_SPEED_CALIBRATION}[direction]
    choices = [(p,s) for p,s in table if 0<p<=min(12,cfg.MOTOR_COMMAND_LIMIT)
               and 0<s<=cfg.GUARD_SPEED_REFERENCE+1e-9]
    if not choices:
        raise ValueError('no measured low-speed PWM for this direction')
    pwm, speed = min(choices)
    cmd = {'forward': (pwm,0,0), 'left': (0,pwm,0),
           'right': (0,-pwm,0)}[direction]
    cmd_speed(cmd)
    print('ONE PULSE ONLY: empty enclosed level area, no person/dummy inside.')
    print('Wheel mapping and polarity must already be checked with wheels lifted.')
    print('Keep observer beside independently accessible power cutoff.')
    print(f'Axis={direction}; PWM={cmd}; duration=0.1 s; measured nominal speed={speed:.3f} m/s')
    if input('All conditions checked, all other motor programs stopped? Type READY: ').strip()!='READY':
        return 2
    motor=DirectMotor(args.motor_ids,args.wheel_signs)
    try:
        if input('Type GO for a single pulse (anything else cancels): ').strip()!='GO':
            return 2
        motor.axis(cmd,.1)
        print('Stop command sent. Verify actual stop and displacement visually.')
        confirmed = input('Correct direction and fully stopped? Type YES: ').strip()=='YES'
        print('AXIS CHECK:', 'OBSERVED OK' if confirmed else 'NOT VERIFIED')
        print('Not a calibrated stopping-distance result; record independent measurements.')
        return 0 if confirmed else 1
    finally:
        motor.stop()


def mq_interface_check():
    """Inspect the installed team's API; no MQ connection or motor output."""
    from communication.MQ import MQ
    from communication import interface, topics
    print("MQ class:", MQ)
    print("recv callable:",callable(getattr(interface,"recv",None)))
    print("send callable in interface:",callable(getattr(interface,"send",None)))
    for key in ("MQ_WORKER_TOPIC_NAME","MQ_FRONT_WORKER_TOPIC_NAME",
                "MQ_REAR_WORKER_TOPIC_NAME","MQ_ROBOT_TOPIC_NAME",
                "MQ_ULTRASONIC_TOPIC_NAME","MQ_GUARD_OUTPUT_TOPIC_NAME"):
        name=getattr(cfg,key,None)
        print(key, name, "FOUND" if name is not None and hasattr(topics,name) else "UNCONFIRMED")
    print("Schema check callable:",callable(getattr(topics,"check",None)))
    print("No connection or output created. Current schema has no guard output topic.")
    return 0


class LiveGuardInputs:
    """Current team's strict schema; no local calibration, GPIO or camera opens.

    Publication age is not exposure age. For physical pulses use independent
    operator measurements, fixed ID and explicit clear-path confirmation.
    """
    def __init__(self, args):
        from communication.MQ import MQ
        from communication.interface import recv
        from communication import topics
        self.side=1 if args.side=="left" else -1
        self.line=self.side*cfg.BOARD_WIDTH/2
        self.names=("WORKERS","LANE","TARGET","ULTRASONICS")
        self.topics={name:getattr(topics,name) for name in self.names}
        schema_check=topics.check
        self.mq=MQ(topics=tuple(self.topics.values()))
        self.reader=TeamMQReader(self.mq,{},recv,check_fn=schema_check)

    def close(self):
        self.mq.close()

    @staticmethod
    def sample_from_states(states, side):
        def data(name):
            state=states.get(name,{})
            if state.get("fresh") is not True or state.get("schema_valid") is not True:
                raise ValueError("waiting for fresh/schema-valid "+name)
            value=state.get("data")
            if not isinstance(value,dict):
                raise ValueError("missing "+name)
            return value
        def num(v):
            if not isinstance(v,(int,float)) or isinstance(v,bool):
                raise ValueError("unknown or nonnumeric position/sensor")
            return finite(v)
        workers=data("WORKERS").get("workers")
        if not isinstance(workers,list) or len(workers)!=1:
            raise ValueError("test requires exactly one visible dummy")
        w=workers[0]
        if type(w.get("id")) is not int:
            raise ValueError("unknown worker ID")
        lane=data("LANE")
        if lane.get("lane_detected") is not True:
            raise ValueError("lane not detected")
        ry=num(lane.get("robot_y"))
        wx,wy=num(w.get("x")),num(w.get("y"))
        target=data("TARGET")
        if target.get("target_id")!=w["id"] or target.get("target_src")!="meas":
            raise ValueError("TARGET is missing, predicted or a different ID")
        tx,ty=num(target.get("target_x")),num(target.get("target_y"))
        vx,vy=num(target.get("target_vx")),num(target.get("target_vy"))
        right=num(data("ULTRASONICS").get("side_d"))
        if not .05 < right < 3.99:
            raise ValueError("right sensor near/unknown/out of range; no movement")
        d=side*(side*cfg.BOARD_WIDTH/2-wy)
        return dict(id=w["id"],x=wx,y=wy,robot_y=ry,target_x=tx,target_y=ty,
                    vx=vx,vy=vy,distance=d,right_cm=right*100)

    def states(self):
        return {name:self.reader.read(topic) for name,topic in self.topics.items()}

    def read(self):
        return self.sample_from_states(self.states(),self.side)

    def wait(self, seconds):
        if not math.isfinite(seconds) or seconds<=0:
            raise ValueError("positive --mq-seconds required")
        start=time.monotonic()
        last=""
        while time.monotonic()-start<seconds:
            try:
                sample=self.read()
                print("LIVE INPUT READY:",sample,flush=True)
                return sample
            except (ValueError,TypeError,KeyError) as exc:
                text=str(exc)
                print(f"WAIT {time.monotonic()-start:.1f}s: {text}",flush=True)
                last=text
            time.sleep(.25)
        raise ValueError("MQ wait timeout: "+last+"; check broker and topic producers")

    def verify_measured(self,rx,ry,wx,wy,allowance):
        sample=self.read()
        # Do not equate message publication with actual sensor capture.
        # The independently measured stopped pose must agree with both streams.
        eps=min(allowance,.01)
        if (math.dist((wx-rx,wy),(sample["x"],sample["y"]))>eps or
            math.dist((wx-rx,wy),(sample["target_x"],sample["target_y"]))>eps or
            abs(ry-sample["robot_y"])>eps):
            raise ValueError("MQ coordinates disagree with independent measurements (> verified tolerance)")
        return sample


def mq_guard_test(args, *, drive=False):
    print("MQ GUARD TEST: no local calibration file; using team publishers.",flush=True)
    print("If no data arrives, start only verified sensor/vision publishers and broker.",flush=True)
    live=LiveGuardInputs(args)
    try:
        if drive:
            live.wait(args.mq_seconds)
            return manual_hardware(args,live=live)
        start=time.monotonic()
        found=False
        if not math.isfinite(args.mq_seconds) or args.mq_seconds<=0:
            raise ValueError("positive --mq-seconds required")
        while time.monotonic()-start<args.mq_seconds:
            states=live.states()
            try:
                r=live.sample_from_states(states,live.side)
                found=True
                d=r["distance"]
                approaching=live.side*r["vy"]>cfg.APPROACH_MIN_SPEED
                state=("CROSSED / STOP" if d<=0 else
                       "INSIDE 20cm / STOP" if d<=CUTIN_DISTANCE else
                       "APPROACH / proposed CUT_IN" if d<=cfg.APPROACH_DISTANCE and approaching
                       else "OBSERVE")
                print(f'{state} | ID={r["id"]} | distance={d*100:.1f}cm | '
                      f'vy={r["vy"]:.3f}m/s | robot_y={r["robot_y"]:.3f}m | '
                      f'right={r["right_cm"]:.1f}cm | MOTOR=OFF',flush=True)
            except (ValueError,KeyError,TypeError) as exc:
                partial=team_payload_preview(states,line_y=live.line,road_side=live.side)
                print(f"WAIT {time.monotonic()-start:.1f}s: {exc} | MOTOR=OFF "
                      f"| workers={partial['workers']} | right_cm={partial['right_reported_distance_cm']}",flush=True)
            time.sleep(.25)
        return 0 if found else 1
    finally:
        live.close()


def mq_monitor(args):
    """Passive live subscriber using the supplied MQ/topics/interface modules."""
    from communication.MQ import MQ
    from communication.interface import recv
    from communication import topics
    names = cfg.MQ_MONITOR_TOPIC_NAMES
    subscriptions = [getattr(topics, name) for name in names]
    mq = MQ(topics=subscriptions)
    reader = TeamMQReader(mq, {}, recv, check_fn=topics.check)
    started = time.monotonic()
    seen = set()
    print("MQ receive only: existing broker required; no output or motor commands.")
    try:
        while time.monotonic() - started < args.mq_seconds:
            states = {name: reader.read(topic)
                      for name, topic in zip(names, subscriptions)}
            seen.update(name for name, state in states.items()
                        if state["fresh"] and state["schema_valid"] is True)
            preview=team_payload_preview(states,line_y=cfg.ROAD_LINE,road_side=cfg.ROAD_SIDE)
            print(json.dumps(dict(topics=states,preview=preview),
                             ensure_ascii=False,allow_nan=False),flush=True)
            time.sleep(.2)
    finally:
        mq.close()
    print("Fresh, schema-valid topics observed:", ", ".join(sorted(seen)) or "NONE")
    return 0 if seen else 1


def mq_replay(args):
    """Replay recorded snapshots using injected recv; never imports MQ/GPIO/motors.

    JSONL: {now_ts, worker, robot, ultrasonic, area_clear}. Worker may be a
    synchronized workers list envelope; robot and ultrasonic keep source t.
    Use --demo-geometry only for synthetic offline examples.
    """
    bridge=StationaryGuardTest(demo=args.demo_geometry).bridge
    cache={}
    def recv_mock(mq,cache,topic):
        return cache.get(topic)
    adapter=MQGuardAdapter(bridge,mq=None,cache=cache,recv_fn=recv_mock,
                          worker_topic="worker",robot_topic="robot",
                          ultrasonic_topic="ultrasonic")
    source=sys.stdin if args.mq_replay=="-" else open(args.mq_replay,encoding="utf-8")
    rows=[]
    try:
        for line in source:
            if not line.strip(): continue
            frame=json.loads(line)
            cache.clear()
            cache.update(worker=frame.get("worker"),robot=frame.get("robot"),
                         ultrasonic=frame.get("ultrasonic"))
            output=adapter.step(now_ts=frame.get("now_ts"),area_clear=frame.get("area_clear"))
            rows.append(output)
            print(json.dumps(output,ensure_ascii=False,allow_nan=False),flush=True)
            if output["mode"]=="STOP": break
    finally:
        if source is not sys.stdin: source.close()
        if rows:
            path=Path(args.csv);path.parent.mkdir(parents=True,exist_ok=True)
            with path.open("w",newline="",encoding="utf-8") as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print("MQ REPLAY: no live transport or motor output")
    return 0 if rows and rows[-1]["mode"]!="STOP" else 1


# ---------- 옵션 없이 실행: 카메라로 보고 스스로 끼어들기 (cutin.py) ----------
MAIN = ALGORITHM_DIR.parent / "main" / "main.py"      # 카메라와 초음파를 읽어 ZeroMQ로 보내는 프로그램


class MqRobot:
    """카메라와 초음파 값은 main.py가 보내는 것을 recv로 받고, 바퀴만 직접 움직임."""
    led = None                                        # 로봇의 LED
    pwm = 0
    rear = True                                       # 후면 카메라도 씀 (coordinate/calib_rear.npz)
    lane_y = cfg.LEFT_TAPE_CENTER_Y                   # 왼쪽 테이프 y (가운데가 0)

    def __init__(self):
        from Raspbot_Lib import Raspbot
        from communication.MQ import MQ
        from communication.topics import LANE, REAR_WORKERS, ULTRASONICS, WORKERS
        self.topics = WORKERS, LANE, ULTRASONICS, REAR_WORKERS
        self.rear_stamp = self.behind = None          # 마지막으로 쓴 후면 메시지의 시간, 새로 받은 뒤쪽 사람 (None = 새 값 없음)
        self.bot, self.mq, self.cache, self.main = Raspbot(), MQ(self.topics), {}, None
        self.stamp = self.side_d = None               # 마지막으로 쓴 차선 메시지의 시간, 오른쪽 초음파 거리 [m]
        self.t0 = time.monotonic()
        self.wheels([0.0]*4)

    def receive(self):
        from communication.interface import recv
        return [recv(self.mq, self.cache, topic) for topic in self.topics]

    def start_main(self):
        """main.py가 이미 켜져 있으면 그대로 쓰고, 아니면 켬."""
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            if self.receive()[2] is not None:
                return
            time.sleep(0.05)
        print("main.py를 켬 (카메라, 초음파)", flush=True)
        self.main = subprocess.Popen([sys.executable, str(MAIN)], start_new_session=True)      # Ctrl+C는 이 파일이 받아서 차례로 끔

    def read(self):
        """새 차선 값이 올 때까지 기다려 (시간, 로봇 y, 로봇 각도, 작업자들 {번호: (x, y)}). main.py가 꺼졌으면 None."""
        warn = time.monotonic() + 2.0
        while True:
            workers, lane, sonar, rear = self.receive()
            if lane is None or sonar is None:         # 값이 안 들어옴 → 정지하고 기다림
                self.wheels([0.0]*4)
                if self.main is not None and self.main.poll() is not None:
                    print("main.py가 꺼짐 → 끝", flush=True)
                    return None
                if time.monotonic() >= warn:
                    warn += 2.0
                    print("기다리는 중:", "차선 값 (main.py 화면 창이 떠야 카메라가 켜짐)" if lane is None else "초음파 값", flush=True)
            elif self.cache[self.topics[1]]["timestamp"] != self.stamp:
                break
            time.sleep(0.005)
        self.stamp, self.side_d = self.cache[self.topics[1]]["timestamp"], sonar["side_d"]
        t, y = self.stamp - self.t0, lane["robot_y"] if lane["lane_detected"] else None
        from cutin_test import REAR_ID
        self.behind, seen = None, [(0, w) for w in (workers or {"workers": []})["workers"]]
        if rear is not None:
            if self.cache[self.topics[3]]["timestamp"] != self.rear_stamp:
                self.rear_stamp = self.cache[self.topics[3]]["timestamp"]
                self.behind = [(w["x"], w["y"]) for w in rear["workers"]]
            if rear["lane_detected"]:                 # 후면에서 차선을 못 찾으면 막을 사람으로는 안 씀 (후진 확인에는 씀)
                seen += [(REAR_ID, w) for w in rear["workers"]]
        people = {add + w["id"]: (w["x"], w["y"]) for add, w in seen
                  if None not in (w["id"], w["x"], w["y"]) and abs(w["x"]) <= 2.5 and abs(w["y"]) <= cfg.BOARD_WIDTH/2}
        return t, y, 0.0, {} if y is None else people      # LANE에 로봇 각도가 없어서 0으로 둠

    def rear_people(self):
        return self.behind

    def side(self):
        return self.side_d

    def wheels(self, speeds):
        from manual.cutin.wheels import wheel_pwm
        values = wheel_pwm(speeds)
        self.pwm = max(map(abs, values))
        for motor, v in enumerate(values):
            self.bot.Ctrl_Muto(motor, v)

    def why_none(self):
        return "", "테이프나 작업자가 안 보임 (main.py 화면 확인)"

    def show(self, *_):
        return ""                                     # 화면은 main.py가 보여줌

    def close(self):
        try:
            self.wheels([0.0]*4)
        finally:
            self.mq.close()
            if self.main is not None and self.main.poll() is None:
                self.main.send_signal(signal.SIGTERM if sys.platform == "win32" else signal.SIGINT)      # main.py가 스스로 정리하고 꺼지게
                try:
                    self.main.wait(8)
                except subprocess.TimeoutExpired:
                    self.main.kill()


def auto_cutin():
    """바로 시작. 끝낼 때는 Ctrl+C. 로봇이 아니면(PC) 가상으로만 실행."""
    import cutin_test
    if importlib.util.find_spec("Raspbot_Lib") is None:
        print("로봇이 아님 → 가상 실행 (바퀴 안 움직임)")
        ok = True
        for rear in (False, True):
            states = cutin_test.run(cutin_test.Sim(0.05, rear=rear))
            print("작업자가 뒤에 있을 때:" if rear else "작업자가 앞에 있을 때:", " → ".join(states), flush=True)
            ok &= states[:3] == ["IDLE", "CUTIN", "GUARD"] and states[-1] == "IDLE"
        print("결과:", "정상" if ok else "예상과 다름")
        return 0 if ok else 1
    for name in ("SIGTERM", "SIGHUP"):                # 터미널 창을 닫아도 정지하게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    dev = MqRobot()
    try:
        dev.start_main()
    except BaseException:
        dev.close()
        raise
    print("시작: 앞이나 뒤의 작업자가 왼쪽 차선 20cm 이내로 들어오면 끼어듦 (정지: Ctrl+C)", flush=True)
    cutin_test.run(dev)
    return 0


def main():
    p=argparse.ArgumentParser(description=__doc__)
    group=p.add_mutually_exclusive_group()
    group.add_argument('--preflight',action='store_true',help='Inspect configuration and dependencies without motion (default)')
    group.add_argument('--axis-check',action='store_true',help='Single supervised empty-area calibrated axis pulse')
    group.add_argument('--demo',action='store_true')
    group.add_argument('--motor-check',action='store_true',help='Supervised lifted-wheel direction check')
    group.add_argument('--hardware',action='store_true',help='Supervised manual measured-position pulse test')
    group.add_argument('--camera-view',action='store_true',help='Show dual camera video only, no motor')
    group.add_argument('--rear-camera',action='store_true',help='Rear calibration diagnostic, optional YOLO, no motor')
    group.add_argument('--inspect-calib',action='store_true',help='Validate provided calibration files, no camera')
    group.add_argument('--camera',action='store_true',help='Front coordinate.py YOLO + rear visual monitoring, no motor')
    group.add_argument('--camera-drive','--guard-drive',dest='camera_drive',action='store_true',
                       help='Actual supervised camera-based guard pulse with independently measured chassis X')
    group.add_argument('--ultrasonic-test',action='store_true',help='BCM 23/24 sensor warning diagnostic, no motor')
    group.add_argument('--mq-guard-test',action='store_true',help='Live stationary approach diagnostic, no motor')
    group.add_argument('--mq-guard-drive',action='store_true',help='Supervised MQ-assisted dummy test; independent measurements and GO for each pulse')
    group.add_argument('--mq-monitor',action='store_true',help='Passive live subscriber, no motor or publish')
    p.add_argument('--mq-seconds',type=float,default=10.0,help='MQ monitor duration in seconds')
    group.add_argument('--mq-check',action='store_true',help='Inspect installed team communication API without connecting')
    group.add_argument('--mq-replay',help='Replay MQ-shaped JSONL snapshots (no motor)')
    p.add_argument('--demo-geometry',action='store_true',help='Synthetic geometry for MQ replay only')
    p.add_argument('--guided-setup',action='store_true',help='Collect verified measurements for this camera drive trial only')
    p.add_argument('--right-ultrasonic',action='store_true',help='Read right sensor; in physical camera drive block pulses when near or invalid')
    p.add_argument('--axis',choices=('forward','left','right'),default='forward')
    p.add_argument('--front-source',default='0')
    p.add_argument('--rear-source',default='picam')
    p.add_argument('--rear-width',type=int,default=cfg.REAR_COORDINATE_IMAGE_SIZE[0])
    p.add_argument('--rear-height',type=int,default=cfg.REAR_COORDINATE_IMAGE_SIZE[1])
    p.add_argument('--rear-calib',help='Rear calibration override; default calib_rear.npz')
    p.add_argument('--width',type=int,default=cfg.COORDINATE_IMAGE_SIZE[0])
    p.add_argument('--height',type=int,default=cfg.COORDINATE_IMAGE_SIZE[1])
    p.add_argument('--coordinate-calib',help='Front calibration path override; searches manual/mode1_team first')
    p.add_argument('--lane-only',action='store_true',help='Preview red tape lane without YOLO')
    p.add_argument('--front-only',action='store_true',help='Front calibration/preview only; skip rear file and camera')
    p.add_argument('--manual-world-x',action='store_true',help='Supervised camera-drive: independently measure chassis X before each pulse')
    p.add_argument('--weights',help='Local installed YOLO detection model path')
    p.add_argument('--person-class',type=int,default=0)
    p.add_argument('--confidence',type=float,default=.5)
    p.add_argument('--side',choices=('left','right'),default='left',help='Preview traffic side only; drive uses real config')
    p.add_argument('--motor-ids',nargs=4,type=int,metavar=('FL','RL','FR','RR'),help='Confirmed motor IDs in wheel order')
    p.add_argument('--wheel-signs',nargs=4,type=int,metavar=('FL','RL','FR','RR'),help='Confirmed forward polarity per wheel')
    group.add_argument('--input',help='Recorded JSONL frames; - for stdin. Replay, no motor output.')
    p.add_argument('--csv',default='results/stationary_guard.csv')
    if len(sys.argv)==1:
        try:
            return auto_cutin()
        except KeyboardInterrupt:
            print('정지')
            return 0
    args=p.parse_args()
    if args.demo_geometry and not args.mq_replay:
        p.error("--demo-geometry applies only to --mq-replay")
    if args.mq_guard_test or args.mq_guard_drive:
        if args.mq_guard_drive and (args.motor_ids is None or args.wheel_signs is None):
            p.error("--mq-guard-drive requires verified --motor-ids and --wheel-signs")
        try:
            return mq_guard_test(args,drive=args.mq_guard_drive)
        except (ImportError,RuntimeError,OSError,ValueError,TypeError,KeyError,AttributeError,KeyboardInterrupt,EOFError) as exc:
            print("MQ GUARD TEST STOP:",repr(exc),file=sys.stderr,flush=True)
            return 2
    if args.mq_check or args.mq_replay or args.mq_monitor:
        try:
            if args.mq_monitor:
                if not math.isfinite(args.mq_seconds) or args.mq_seconds <= 0:
                    raise ValueError("positive finite --mq-seconds required")
                return mq_monitor(args)
            return mq_interface_check() if args.mq_check else mq_replay(args)
        except (ImportError,RuntimeError,OSError,ValueError,TypeError,KeyError) as exc:
            print("MQ TEST STOP:",exc,file=sys.stderr)
            return 2
    if args.guided_setup and not args.camera_drive:
        p.error("--guided-setup applies only to --guard-drive")
    if args.right_ultrasonic and not (args.camera or args.camera_drive):
        p.error("--right-ultrasonic applies only to --camera or --guard-drive")
    if args.ultrasonic_test:
        try:
            from cutin_side import test_right_ultrasonic
            return test_right_ultrasonic()
        except (ImportError, RuntimeError, OSError, ValueError) as exc:
            print("ULTRASONIC TEST STOP:", exc, file=sys.stderr)
            return 2
    if args.preflight or not any((args.demo,args.motor_check,args.axis_check,args.hardware,args.camera_view,args.rear_camera,args.inspect_calib,args.camera,args.camera_drive,args.input)):
        print("No motor mode selected. Use --mq-guard-test for live approach diagnostics; --help for modes.",flush=True)
        return preflight(args)
    if args.inspect_calib or args.camera_view or args.rear_camera or args.camera or args.camera_drive:
        try:
            if args.inspect_calib:
                inspect_calibrations(args)
                return 0
            if args.camera_view: return camera_view(args)
            if args.rear_camera: return rear_camera_test(args)
            return camera_run(args,drive=args.camera_drive)
        except (ValueError,TypeError,KeyError,ImportError,RuntimeError,OSError,KeyboardInterrupt,EOFError) as exc:
            print('CAMERA STOP:',exc,file=sys.stderr);return 2
    if args.hardware or args.motor_check or args.axis_check:
        if args.motor_ids is None or args.wheel_signs is None:
            p.error('physical modes require explicit --motor-ids and --wheel-signs')
        try:
            return motor_check(args) if args.motor_check else axis_check(args) if args.axis_check else manual_hardware(args)
        except (ValueError,TypeError,ImportError,RuntimeError,KeyboardInterrupt,EOFError) as exc:
            print('PHYSICAL TEST STOP:',exc,file=sys.stderr)
            return 2
    try:
        test=StationaryGuardTest(demo=args.demo)
    except (TypeError,ValueError) as exc:
        print('CONFIGURATION STOP:',exc,file=sys.stderr)
        return 2
    if args.demo:
        demo_frames(test)
    else:
        source=sys.stdin if args.input=='-' else open(args.input,encoding='utf-8')
        try:
            for line in source:
                if not line.strip(): continue
                try:
                    f=json.loads(line)
                    # recorded reception timestamp must use acquisition clock;
                    # not wall clock now, because CLI is replay-only.
                    q=test.step(f,now_ts=f['received_t'])
                except (ValueError,TypeError,KeyError) as exc:
                    q=test._stop(str(exc))
                print(q)
                if q['mode']=='STOP' or test.done: break
        finally:
            if source is not sys.stdin: source.close()
    print('SYNTHETIC DEMO' if args.demo else 'RECORDED DATA REPLAY (no motor output)')
    prev=None
    for r in test.rows:
        if r['mode']!=prev:
            print(f"{r['t']:5.1f}s | {r['mode']:7} | distance={r['distance']:.3f} m | {r['reason']}")
            prev=r['mode']
    if test.stop_reason:
        print('STOP reason:', test.stop_reason)
    checks=test.checks()
    for key,value in checks.items(): print(f"{key:45} {'PASS' if value else 'FAIL'}")
    if test.rows:
        path=Path(args.csv); path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=list(test.rows[0])); w.writeheader(); w.writerows(test.rows)
    overall=all(checks.values())
    print('OVERALL:', 'PASS' if overall else 'FAIL')
    print('No motor output. Not a physical safety certification.')
    return 0 if overall else 1


if __name__=='__main__':
    # Allows normal Python cleanup on SIGTERM; not a motor-board watchdog.
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    raise SystemExit(main())
