"""Raspbot V2 physical test runner (install in test_code).


옵션 없이 실행/F5: 로봇 환경에서는 VNC 승인형 SideGuard 시험.
PC에서는 기존 무구동 사전 점검. --preflight는 항상 읽기 전용.
명시적으로 VNC 실행: python3 test_code/test_real_robot.py --vnc
전방 카메라만 쓰는 감독형 실차 시험: python3 test_code/test_real_robot.py --vnc --front-only
--vnc는 별도 미리보기 없이 모델을 자동 선택하고 실측 설정 후 구동 경로로 진입합니다.
--cutin-drive는 manual/cutin 동작 중 전방 방호에 필요한 부분만 이 파일에서 실행합니다.
카메라 미리보기만이면 --camera를 사용하세요.
SideGuard 펄스는 READY와 독립 X 입력, CutIn 펄스는 READY 확인 후 실행됩니다.
Run from the repository root: python3 test_code/test_real_robot.py --preflight
python3 test_code/test_real_robot.py --mq-guard-test --mq-seconds 30
python test_real_robot.py --demo
python test_code/test_real_robot.py --team-sim  # team simulation GUI, no hardware
python3 test_code/test_real_robot.py --ultrasonic-test
python3 test_code/test_real_robot.py --cutin-drive --front-only --guided-setup --right-ultrasonic
python3 test_code/test_real_robot.py --rear-camera --weights yolov8n.pt
python test_real_robot.py --guard-drive --manual-world-x --guided-setup --right-ultrasonic --weights <local.pt> --motor-ids <FL RL FR RR> --wheel-signs <FL RL FR RR>
python test_real_robot.py --input frames.jsonl
python test_real_robot.py --input -
python test_real_robot.py --camera-view
python test_real_robot.py --camera --coordinate-calib calib_front.npz --lane-only
python test_real_robot.py --camera --weights yolov8n.pt

The demo/replay CLI never imports a motor driver or sends PWM.
--motor-check and --hardware are separate supervised physical modes.
Both detected tape edges must contain the entire chassis plus clearance.
Risk release ends the trial at its current position; no return or LKAS command.
Real-data mode requires
verified config; demo uses synthetic geometry and an ideal discrete plant.
StationaryGuardTest.step() can be called by the existing behavior_manager
for a supervised, separately validated test. It returns a proposal, NOT a
motor authorization. The manager must own the drive, stop and watchdog.
"""
import argparse
from copy import copy
from dataclasses import dataclass
import importlib.util
import signal
import csv
import json
import math
import sys
import time
from pathlib import Path

if __name__ == "__main__":
    print("[test_real_robot] Starting; loading project modules...", flush=True)

# Support the dev layout and the older avoidance_side branch layout.
HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
ALGORITHM_DIR = next(
    (p for p in (REPO_ROOT / "auto" / "avoidance_side",
                 REPO_ROOT / "avoidance_side", HERE)
     if (p / "config.py").is_file()),
    REPO_ROOT / "auto" / "avoidance_side",
)
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(ALGORITHM_DIR))

import config as cfg
from coordinate_transform import (CoordinateResultBridge, resolve_front_calibration,
                                  load_front_calibration, load_coordinate_provider,
                                  load_rear_calibration, project_rear_pixel,
                                  rear_display_to_calibration_pixel, MQGuardAdapter, TeamMQReader, team_payload_preview,
                                  tracking_payload_preview)
from prediction_side import PredictionSide, PredictionResult, CUTIN_DISTANCE
from cutin_side import CutinSide, guard_warning_led
from guard import SideGuard

ZERO = (0, 0, 0)
ZERO_WHEELS = (0, 0, 0, 0)
# Matches main/control.py: motor_values() returns FL, RL, FR, RR and
# Control.wheels() sends those values to Ctrl_Muto IDs 0, 1, 2, 3 unchanged.
CONTROL_WHEEL_IDS = (0, 1, 2, 3)
CONTROL_WHEEL_SIGNS = (1, 1, 1, 1)
APPROACH_DISTANCE = cfg.APPROACH_DISTANCE


def finite(value):
    v = float(value)
    if not math.isfinite(v):
        raise ValueError("non-finite value")
    return v


def lane_envelope(robot, cut):
    """Both detected tape edges, with chassis projection and safety reserve."""
    if robot.get("ok") is not True or robot.get("lane_mode") != "both":
        raise ValueError("both_lane_edges_required")
    width = finite(robot["lane_width"])
    if width <= 0 or abs(width-cfg.LANE_WIDTH) > cfg.LANE_WIDTH*cfg.COORDINATE_LANE_WIDTH_TOL:
        raise ValueError("lane_width_mismatch")
    # The provider measures between tape centres. Use outer edges, capped
    # at the known physical board width; never expand the measured corridor.
    edge = min(cfg.BOARD_WIDTH, width+cfg.TAPE_WIDTH)/2
    a = math.radians(finite(robot["psi_deg"]))
    pad = cut.margin + cut.allowance
    hx = abs(math.cos(a))*cut.length/2 + abs(math.sin(a))*cut.width/2 + pad
    hy = abs(math.sin(a))*cut.length/2 + abs(math.cos(a))*cut.width/2 + pad
    if hy >= edge or 2*hx >= cfg.STRAIGHT_TEST_LENGTH:
        raise ValueError("insufficient_lane_space")
    return edge, hx, hy


def lane_clearance(y, envelope):
    """Remaining lateral clearance after reserving margin and allowance."""
    edge, _, hy = envelope
    return edge - abs(finite(y)) - hy


def require_in_lane(x, y, envelope, reason):
    _, hx, _ = envelope
    if lane_clearance(y, envelope) < -1e-9:
        raise ValueError(reason)
    if x is not None and not hx-1e-9 <= finite(x) <= cfg.STRAIGHT_TEST_LENGTH-hx+1e-9:
        raise ValueError(reason)


def check_lane_motion(robot, cut, cmd=ZERO, target=None, *, world_x=None):
    """Reject unsafe current footprint, target, or nominal pulse; no motor I/O."""
    envelope = lane_envelope(robot, cut)
    ry = finite(robot["y"])
    require_in_lane(world_x, ry, envelope, "current_outside_detected_lane")
    if target is not None:
        tx, ty = map(finite, target)
        require_in_lane(None if world_x is None else world_x+tx, ty,
                        envelope, "target_outside_detected_lane")
    if tuple(cmd) != ZERO:
        if cmd[2]:
            raise ValueError("yaw_guard_command_unsupported")
        sx, sy = cmd_speed(cmd)
        a = math.radians(finite(robot["psi_deg"]))
        # Convert a calibrated axis pulse to the lane frame before checking
        # the next footprint; lateral motion remains bounded by both tape edges.
        dx = (sx*math.cos(a)-sy*math.sin(a))*cfg.DT
        dy = (sx*math.sin(a)+sy*math.cos(a))*cfg.DT
        require_in_lane(None if world_x is None else world_x+dx, ry+dy,
                        envelope, "next_step_outside_detected_lane")
    return envelope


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
            return dict(mode='RELEASE', cmd=ZERO, target=None, reason='risk_cleared_stop_no_return',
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
            # Current chassis must fit between both detected tape edges.
            envelope = check_lane_motion(robot, self.cut, world_x=rx)
            obs = dict(t=t, id=wid, x=lx, y=ly, distance=d,
                       will_enter_20cm=forecast, valid=True, src='meas')
            decision = self.bridge.update([obs], robot, now_ts=now, area_clear=True)
            c = decision.control
            cmd = tuple(c.cmd) if c.mode == 'CUT_IN' else ZERO
            reason = c.reason
            mode = c.mode
            if mode != 'STOP':
                try:
                    check_lane_motion(robot, self.cut, cmd, c.target, world_x=rx)
                except ValueError as exc:
                    mode, cmd, reason = 'STOP', ZERO, str(exc)
            if mode == 'RELEASE':
                cmd, reason = ZERO, 'risk_cleared_stop_no_return'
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
            if mode == 'RELEASE':
                self.done = True
            row = dict(t=t, selected_id=wid, distance=d, zone=zone, move=move,
                       enter_prob=prob, worker_x=rx+lx, worker_y=ly,
                       robot_x=rx, robot_y=ry, target_x=None if target is None else target[0],
                       target_y=None if target is None else target[1], mode=mode,
                       pwm_x=cmd[0], pwm_y=cmd[1], pwm_z=cmd[2], reason=reason,
                       tracking_error=error, worker_gap=worker_gap, road_gap=road_gap,
                       lane_clearance=lane_clearance(ry, envelope))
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
            'Both detected lane edges respected': bool(rows and all(
                r['lane_clearance'] >= -1e-9 for r in rows)),
            'RELEASE after HOLD': bool(holds and releases and holds[-1]<releases[-1]),
            'Release stops without return': bool(releases and self.done and all(
                r['mode']=='RELEASE' and r['pwm_x']==r['pwm_y']==r['pwm_z']==0
                for r in rows[releases[0]:])),
            'No unexpected STOP': not self.fault,
            'Longitudinal only': bool(rows and all(r['pwm_z']==0 and r['pwm_y']==0 and abs(r['robot_y']-rows[0]['robot_y'])<1e-9 for r in rows)),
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
    rx,ry = .45,test.line-test.side*cfg.SIM_GUARD_DEPTH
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
            # Manual test: independently measured lane geometry, not camera.
            geometry = dict(ok=True, lane_mode='both', lane_width=cfg.LANE_WIDTH,
                            y=ry, psi_deg=0.)
            check_lane_motion(geometry, cut, world_x=rx)
            if min(gap,road)<margin+allowance:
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
            if mode != 'STOP':
                check_lane_motion(geometry, cut, cmd, c.target, world_x=rx)
            reason = 'risk_cleared_stop_no_return' if mode=='RELEASE' else c.reason
            print(f'{mode} | d={100*d:.1f}cm | target={target} | PWM={cmd} | {reason}')
            rows.append(dict(t=time.monotonic()-t0,robot_x=rx,robot_y=ry,worker_x=wx,worker_y=wy,
                             distance=d,move=move,mode=mode,pwm_x=cmd[0],pwm_y=cmd[1],
                             target_x=None if target is None else target[0],target_y=None if target is None else target[1],
                             worker_gap=gap,road_gap=road,reason=reason,executed=0))
            if mode=='STOP': raise ValueError(c.reason)
            if mode=='HOLD':
                held=True
                if first_hold_x is None: first_hold_x=rx
                if rx-first_hold_x>.03: followed=True
            if mode=='RELEASE':
                motor.stop()
                print('Risk cleared: stopped at current position; no return.')
                outcome='PASS' if first_move and held and followed else 'INCOMPLETE'
                fault=False
                break
            if cmd!=ZERO:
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
    if hasattr(c,'capture_array'):
        frame=c.capture_array('main')
    else:
        ok,frame=c.read()
        if not ok: raise RuntimeError('camera read failed')
    # This is the local frame-receipt time, not the sensor exposure timestamp.
    t=time.monotonic()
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
# Both calibration files live in coordinate/.


def resolve_test_calibration(which, override=None):
    """Find exactly the named camera file; never use a front file for rear."""
    if which not in ("front", "rear"):
        raise ValueError("unknown calibration camera")
    filename = cfg.FRONT_CALIBRATION if which == "front" else cfg.REAR_CALIBRATION
    if override is not None:
        path = Path(override).expanduser()
        candidates = [path] if path.is_absolute() else [REPO_ROOT / path, Path.cwd() / path]
        if not path.is_absolute() and len(path.parts) == 1:
            candidates.extend([REPO_ROOT / "coordinate" / path, ALGORITHM_DIR / path])
            if which == "rear":
                candidates.append(REPO_ROOT / "auto" / "avoidance_rear" / path)
    else:
        name = Path(filename)
        if name.is_absolute():
            candidates = [name]
        elif len(name.parts) > 1:
            candidates = [REPO_ROOT / name]
        else:
            candidates = [
                REPO_ROOT / "coordinate" / name,
                ALGORITHM_DIR / name,
            ]
            if which == "rear":
                candidates.append(REPO_ROOT / "auto" / "avoidance_rear" / name)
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
                               imgsz=args.imgsz, verbose=False)[0]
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
        print(
            f"YOLO model={args.weights} classes={model.names} "
            f"selected_class={args.person_class} conf={args.confidence} imgsz={args.imgsz}",
            flush=True,
        )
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


def select_local_cutin_worker(workers, line_y, trigger_distance):
    """Choose the measured in-lane worker nearest the protected tape, like cutin_test.pick."""
    danger = [
        worker for worker in workers
        if worker.src == "meas"
        and worker.in_lane
        and finite(worker.x) >= 0
        and finite(worker.x) <= 2.5
        and finite(line_y) - finite(worker.y) <= trigger_distance
    ]
    return max(danger, key=lambda worker: (worker.y, -worker.id), default=None)


@dataclass(frozen=True)
class LocalCutInCommand:
    target_x: float | None
    target_y: float | None
    speed: float


class FrontOnlyCutIn:
    """Minimal supervised front-camera CutIn controller; intentionally no reverse."""

    def __init__(self, side_offset, longitudinal_clearance, speed, pulse_s):
        self.side_offset = finite(side_offset)
        self.longitudinal_clearance = finite(longitudinal_clearance)
        self.speed = finite(speed)
        self.pulse_s = finite(pulse_s)
        if self.side_offset < 0 or self.longitudinal_clearance < 0:
            raise ValueError("CutIn clearances must be non-negative")
        if self.speed <= 0 or self.pulse_s <= 0:
            raise ValueError("CutIn speed and pulse duration must be positive")
        self.state = "IDLE"
        self.target_id = None

    @property
    def active(self):
        return self.state in ("CUTIN", "GUARD")

    def update(self, selected, measured_workers, lane_y, robot_y, robot_length,
               worker_radius):
        if self.state == "STOP":
            return None
        if self.state == "IDLE":
            if selected is None:
                return None
            self.target_id = selected.id
            self.state = "CUTIN"

        target = next(
            (worker for worker in measured_workers
             if worker.id == self.target_id and worker.src == "meas" and worker.in_lane),
            None,
        )
        if target is None:
            self.state = "STOP"
            return None

        robot_y = finite(robot_y)
        target_line = max(finite(lane_y), finite(target.y) + self.side_offset)
        if target_line - robot_y > 0.01:
            self.state = "CUTIN"
            return LocalCutInCommand(0.0, target_line, self.speed)

        remaining = (
            finite(target.x) - finite(robot_length) / 2
            - finite(worker_radius) - self.longitudinal_clearance
        )
        self.state = "GUARD"
        if remaining <= 0.005:
            return LocalCutInCommand(None, robot_y, 0.0)
        # Reduce the final pulses so the controller converges on, rather than
        # crossing, the measured longitudinal standoff.
        approach_speed = min(self.speed, remaining / (2 * self.pulse_s))
        return LocalCutInCommand(remaining, robot_y, approach_speed)


def worker_rectangle_clearance(worker_x, worker_y, robot_y, length, width, radius):
    qx = abs(finite(worker_x)) - finite(length) / 2
    qy = abs(finite(worker_y) - finite(robot_y)) - finite(width) / 2
    return math.hypot(max(qx, 0.0), max(qy, 0.0)) + min(max(qx, qy), 0.0) - finite(radius)


def check_cutin_pulse(command, robot, workers, cut, worker_radius, pulse_s):
    """Validate a CutIn command over one short pulse against both tapes and workers."""
    envelope = lane_envelope(robot, cut)
    robot_y = finite(robot["y"])
    require_in_lane(None, robot_y, envelope, "current_outside_detected_lane")
    if command is None or command.speed <= 0 or command.target_y is None:
        return
    target_x = 0.30 if command.target_x is None else finite(command.target_x)
    if target_x < 0:
        raise ValueError("cutin_reverse_requires_rear_safety; no pulse")
    target_y = finite(command.target_y)
    require_in_lane(None, target_y, envelope, "cutin_target_outside_detected_lane")
    lateral = target_y - robot_y
    norm = math.hypot(target_x, lateral)
    if norm <= 1e-9:
        return
    vx = finite(command.speed) * target_x / norm
    vy = finite(command.speed) * lateral / norm
    required = 0.10 + finite(cut.margin) + finite(cut.allowance)
    for step in range(6):
        elapsed = finite(pulse_s) * step / 5
        projected_y = robot_y + vy * elapsed
        require_in_lane(None, projected_y, envelope, "cutin_pulse_crosses_lane_edge")
        for worker in workers:
            wx = finite(worker.x) + finite(worker.vx) * elapsed - vx * elapsed
            wy = finite(worker.y) + finite(worker.vy) * elapsed
            gap = worker_rectangle_clearance(
                wx, wy, projected_y, cut.length, cut.width, worker_radius
            )
            if gap < required - 1e-9:
                raise ValueError("worker_clearance_below_10cm")


def scale_cutin_pwm(values, limit=10):
    peak = max((abs(value) for value in values), default=0)
    if peak <= limit:
        return tuple(int(value) for value in values)
    scale = limit / peak
    return tuple(round(value * scale) for value in values)


def local_cutin_motor_values(command, robot_y, pulse_limit):
    if command is None or command.speed <= 0 or command.target_y is None:
        return (0, 0, 0, 0)
    target_x = 0.30 if command.target_x is None else finite(command.target_x)
    if target_x < 0:
        raise ValueError("cutin_reverse_requires_rear_safety; no pulse")
    lateral = finite(command.target_y) - finite(robot_y)
    norm = math.hypot(target_x, lateral)
    if norm <= 1e-9:
        return (0, 0, 0, 0)
    vx = command.speed * target_x / norm
    vy = command.speed * lateral / norm
    wheel_speeds = (vx - vy, vx + vy, vx + vy, vx - vy)
    reference = finite(cfg.GUARD_SPEED_REFERENCE)
    if reference <= 0:
        raise ValueError("GUARD_SPEED_REFERENCE must be positive")
    return scale_cutin_pwm(
        tuple(value * pulse_limit / reference for value in wheel_speeds),
        pulse_limit,
    )


def cutin_camera_drive(args):
    """Run a bounded, front-only CutIn controller through supervised short pulses."""
    import cv2
    from cutin_side import RightUltrasonicSensor
    from ultralytics import YOLO

    if not robot_launch_environment():
        raise ValueError("--cutin-drive is available only on the robot")
    if not args.guided_setup or not args.right_ultrasonic:
        raise ValueError("--cutin-drive requires --guided-setup and --right-ultrasonic")
    if args.motor_ids is None and args.wheel_signs is None:
        args.motor_ids = list(CONTROL_WHEEL_IDS)
        args.wheel_signs = list(CONTROL_WHEEL_SIGNS)
        print("Using main/control.py wheel order FL, RL, FR, RR: IDs 0 1 2 3, signs +1 +1 +1 +1", flush=True)
    elif args.motor_ids is None or args.wheel_signs is None:
        args.motor_ids, args.wheel_signs = read_wheel_map(args)

    guided_guard_setup()
    if cfg.ROAD_SIDE != 1 or not SideGuard._physical_guard_verified():
        raise ValueError("verified left-side physical guard setup required")
    if not 0 < cfg.DT <= 0.1:
        raise ValueError("CutIn pulse duration must be in (0, 0.1] seconds")

    provider = load_coordinate_provider()
    path = resolve_test_calibration("front", args.coordinate_calib)
    if path != resolve_test_calibration("front"):
        raise ValueError("physical trial must use the active front calibration")
    H, size = calibration_inspect(path)
    if size != (args.width, args.height):
        raise ValueError("camera dimensions must match the active front calibration")
    if (not math.isclose(provider.BOARD_WIDTH, cfg.BOARD_WIDTH, abs_tol=1e-9)
            or not math.isclose(provider.LANE_WIDTH, cfg.LANE_WIDTH, abs_tol=1e-9)):
        raise ValueError("coordinate.py and guard lane geometry mismatch")
    weights = resolve_local_person_weights(args.weights) if args.weights else default_person_weights()
    if weights is None:
        raise ValueError("local person-detection model not found; pass --weights")
    model = YOLO(str(weights))
    processor = provider.CoordinateProcessor(H=H, img_size=size)
    print(f"CutIn model={weights} classes={model.names}; PWM<=10, pulse<={cfg.DT:.2f}s", flush=True)

    pulse_limit = min(10, cfg.MOTOR_COMMAND_LIMIT)
    clearance = 0.10 + cfg.MIN_MARGIN + cfg.PATH_ALLOWANCE
    side_offset = cfg.ROBOT_WIDTH / 2 + cfg.WORKER_RADIUS + clearance
    motor = sensor = camera = guard = cut = None
    try:
        if input("Dummy only, verified wheel map/stopping distance, clear corridor and cutoff observer ready? Type READY: ").strip() != "READY":
            return 2
        motor = DirectMotor(args.motor_ids, args.wheel_signs)
        sensor = RightUltrasonicSensor()
        guard = SideGuard()
        cut = FrontOnlyCutIn(
            side_offset, clearance, cfg.GUARD_SPEED_REFERENCE, cfg.DT
        )
        camera = open_camera("front", args)
        tape_line_y = cfg.LEFT_TAPE_CENTER_Y
        max_heading = math.radians(min(2.0, cfg.COORDINATE_MAX_ALIGNMENT_DEG))
        plan_half_width = (
            abs(math.sin(max_heading)) * cfg.ROBOT_LENGTH / 2
            + abs(math.cos(max_heading)) * cfg.ROBOT_WIDTH / 2
            + cfg.MIN_MARGIN + cfg.PATH_ALLOWANCE
        )
        plan_line_y = cfg.LEFT_TAPE_OUTER_Y - plan_half_width
        if plan_line_y <= 0:
            raise ValueError("no lane space remains for the guarded robot footprint")
        print("CutIn live trial: q/Esc stops; reverse and normal-drive handoff are disabled.", flush=True)

        while True:
            frame, frame_t = read_camera(camera)
            if (frame.shape[1], frame.shape[0]) != size:
                raise ValueError("front image size does not match calibration")
            result = model.predict(
                frame, classes=[args.person_class], conf=args.confidence,
                imgsz=args.imgsz, verbose=False
            )[0]
            detections = provider.from_ultralytics(result)
            coordinate = processor.process(frame, detections, t=frame_t)
            robot = coordinate.robot
            if time.monotonic() - frame_t > cfg.MAX_AGE:
                raise ValueError("expired camera frame; no CutIn pulse")
            if abs(finite(robot["psi_deg"])) > min(2.0, finite(cfg.COORDINATE_MAX_ALIGNMENT_DEG)):
                raise ValueError("heading exceeds fixed-axis guard limit")

            side_cm = sensor.read_cm()
            if side_cm is None:
                motor.stop()
                raise ValueError("right ultrasonic invalid; physical trial stopped")
            if side_cm <= 5.0:
                motor.stop()
                motor.bot.Ctrl_WQ2812_ALL(1, 0)
                print("STOP: right ultrasonic <=5 cm; restart requires a new supervised run.", flush=True)
                break

            safety_cut = guard.cut
            envelope = check_lane_motion(robot, safety_cut)
            measured = [
                worker for worker in coordinate.workers
                if worker.src == "meas"
                and worker.in_lane
                and finite(worker.x) <= 2.5
                and all(math.isfinite(finite(value)) for value in (worker.x, worker.y))
            ]
            selected = select_local_cutin_worker(
                measured, tape_line_y, cfg.GUARD_TRIGGER_DISTANCE
            )
            all_tracked = [
                worker for worker in coordinate.workers
                if all(math.isfinite(finite(value)) for value in (worker.x, worker.y))
            ]
            command = cut.update(
                selected, measured, plan_line_y, robot["y"],
                safety_cut.length, cfg.WORKER_RADIUS,
            )

            if cut.state == "STOP":
                motor.stop()
                print("STOP: selected worker is no longer measured; no handoff.", flush=True)
                break
            if command is not None and command.speed > 0 and command.target_y is not None:
                if command.target_x is not None and command.target_x < 0:
                    motor.stop()
                    print("STOP: CutIn requested reverse; rear safety is not enabled.", flush=True)
                    break
                command_y = finite(command.target_y)
                try:
                    require_in_lane(
                        None, command_y, envelope,
                        "cutin_target_outside_detected_lane"
                    )
                except ValueError:
                    target = next(
                        (worker for worker in all_tracked
                         if worker.id == cut.target_id), selected
                    )
                    if target is None:
                        raise
                    standoff = (
                        finite(target.x) - safety_cut.length / 2
                        - cfg.WORKER_RADIUS - clearance
                    )
                    if standoff <= 0:
                        motor.stop()
                        print("STOP: no safe lateral or 10 cm longitudinal standoff fits.", flush=True)
                        break
                    command = LocalCutInCommand(
                        standoff, finite(robot["y"]),
                        min(cfg.GUARD_SPEED_REFERENCE, standoff / (2 * cfg.DT)),
                    )
                try:
                    check_cutin_pulse(
                        command, robot, all_tracked, safety_cut,
                        cfg.WORKER_RADIUS, cfg.DT
                    )
                except ValueError as exc:
                    if str(exc) != "worker_clearance_below_10cm":
                        raise
                    motor.stop()
                    print("STOP: next pulse would cross the 10 cm worker clearance.", flush=True)
                    break

            visual = provider.draw_on_image(frame.copy(), coordinate.lane, processor.H,
                                            lane_debug=True)
            for detection in detections:
                cv2.rectangle(
                    visual, (int(detection.x1), int(detection.y1)),
                    (int(detection.x2), int(detection.y2)), (0, 255, 0), 2
                )
            cv2.imshow("front-only supervised CutIn", visual)
            if cv2.waitKey(1) & 255 in (ord("q"), 27):
                motor.stop()
                break

            pwm = (0, 0, 0, 0)
            if command is not None and cut.active:
                pwm = local_cutin_motor_values(command, robot["y"], pulse_limit)
                if any(pwm):
                    if time.monotonic() - frame_t > cfg.MAX_AGE:
                        raise ValueError("expired camera frame; no CutIn pulse")
                    motor.pulse(pwm, cfg.DT)
            else:
                motor.stop()
            nearest_gap = min(
                (tape_line_y - worker.y for worker in measured), default=None
            )
            print(
                f"state={cut.state} target={cut.target_id} "
                f"worker_line_cm={None if nearest_gap is None else round(nearest_gap * 100, 1)} "
                f"right_cm={side_cm:.1f} pwm={list(pwm)} active={cut.active}",
                flush=True,
            )
        return 0
    finally:
        try:
            if motor is not None:
                motor.stop()
                motor.bot.Ctrl_WQ2812_ALL(0, 0)
        finally:
            if sensor is not None:
                sensor.close()
            if camera is not None:
                close_camera(camera)
            cv2.destroyAllWindows()


def sideguard_camera_drive(args):
    """Run short SideGuard pulses after one arm and fresh measured X inputs."""
    import cv2

    if not robot_launch_environment():
        raise ValueError("physical SideGuard drive is available only on the robot")
    if not args.manual_world_x:
        raise ValueError("--camera-drive requires --manual-world-x")
    if not args.right_ultrasonic:
        raise ValueError("--camera-drive requires --right-ultrasonic")
    if args.motor_ids is None and args.wheel_signs is None:
        args.motor_ids = list(CONTROL_WHEEL_IDS)
        args.wheel_signs = list(CONTROL_WHEEL_SIGNS)
        print(
            "Using main/control.py wheel order FL, RL, FR, RR: "
            "IDs 0 1 2 3, signs +1 +1 +1 +1",
            flush=True,
        )
    elif args.motor_ids is None or args.wheel_signs is None:
        args.motor_ids, args.wheel_signs = read_wheel_map(args)
    if args.guided_setup:
        guided_guard_setup()
    if cfg.ROAD_SIDE != 1:
        raise ValueError("SideGuard physical trial supports the configured left tape only")
    if not SideGuard._physical_guard_verified():
        raise ValueError("SideGuard physical verification is incomplete; no motor output")
    if not 0 < cfg.DT <= .1:
        raise ValueError("guard pulse duration must be in (0, 0.1] seconds")

    provider = load_coordinate_provider()
    path = resolve_test_calibration("front", args.coordinate_calib)
    if path != resolve_test_calibration("front"):
        raise ValueError("physical trial must use the active front calibration")
    H, size = calibration_inspect(path)
    if (args.width, args.height) != size:
        raise ValueError("camera dimensions must match the active front calibration")
    if (not math.isclose(provider.BOARD_WIDTH, cfg.BOARD_WIDTH, abs_tol=1e-9)
            or not math.isclose(provider.LANE_WIDTH, cfg.LANE_WIDTH, abs_tol=1e-9)):
        raise ValueError("coordinate.py and guard lane geometry mismatch")
    weights_path = (
        resolve_local_person_weights(args.weights)
        if args.weights else default_person_weights()
    )
    if weights_path is None:
        raise ValueError(
            "local person-detection model not found; place yolov8n.onnx in "
            "simulation/models or pass --weights"
        )
    from ultralytics import YOLO
    from cutin_side import RightUltrasonicSensor

    model = YOLO(str(weights_path))
    print(
        f"YOLO model={weights_path} classes={model.names} "
        f"selected_class={args.person_class} conf={args.confidence} imgsz={args.imgsz}",
        flush=True,
    )
    processor = provider.CoordinateProcessor(H=H, img_size=size)
    motor = sensor = camera = guard = None
    try:
        if input("Dummy only, verified stop distance, clear lane and cutoff observer ready? Type READY: ").strip() != "READY":
            return 2
        motor = DirectMotor(args.motor_ids, args.wheel_signs)
        sensor = RightUltrasonicSensor()
        guard = SideGuard(
            lambda on: motor.bot.Ctrl_WQ2812_ALL(int(on), 0),
            lambda on: motor.bot.Ctrl_BEEP_Switch(int(on)),
        )
        camera = open_camera("front", args)
        print("SideGuard live trial: short supervised pulses only; q/Q stops.", flush=True)

        while True:
            motor.stop()
            raw_x = input("Independently measured chassis X (cm), or Q: ").strip()
            if raw_x.upper() == "Q":
                break
            world_x = finite(raw_x) / 100.0

            frame, frame_t = read_camera(camera)
            if (frame.shape[1], frame.shape[0]) != size:
                raise ValueError("front image size does not match calibration")
            result = model.predict(
                frame, classes=[args.person_class], conf=args.confidence,
                imgsz=args.imgsz, verbose=False
            )[0]
            detections = provider.from_ultralytics(result)
            coordinate = processor.process(frame, detections, t=frame_t)
            side_cm = sensor.read_cm()
            if side_cm is None:
                motor.stop()
                raise ValueError("right ultrasonic invalid; physical trial stopped")

            payload = coordinate.to_dict()
            payload["t"] = frame_t
            robot = payload["robot"]
            if abs(finite(robot["psi_deg"])) > min(
                    2.0, finite(cfg.COORDINATE_MAX_ALIGNMENT_DEG)):
                raise ValueError("heading exceeds fixed-axis guard limit")
            check_lane_motion(robot, guard.cut, world_x=world_x)
            output = guard.step(
                payload, None, 1, side_cm / 100.0,
                side_t=time.monotonic(),
            )
            wheels = ZERO_WHEELS if output is None else tuple(output[0])
            if any(wheels):
                wheel_x, wheel_y = wheels[0], wheels[2]
                if wheels[0] == wheels[1] == wheels[2] == wheels[3]:
                    axis_cmd = (wheel_x, 0, 0)
                elif wheels[0] == wheels[1] and wheels[2] == wheels[3] == -wheels[0]:
                    axis_cmd = (0, wheel_y, 0)
                else:
                    raise ValueError("SideGuard produced an unsupported wheel pattern")
                check_lane_motion(
                    robot, guard.cut, axis_cmd, world_x=world_x
                )
                if time.monotonic() - frame_t > cfg.MAX_AGE:
                    raise ValueError("expired camera frame; no pulse")

            visual = provider.draw_on_image(frame.copy(), coordinate.lane, processor.H,
                                            lane_debug=True)
            for detection in detections:
                cv2.rectangle(
                    visual,
                    (int(detection.x1), int(detection.y1)),
                    (int(detection.x2), int(detection.y2)),
                    (0, 255, 0), 2,
                )
            cv2.imshow("SideGuard supervised trial", visual)
            if cv2.waitKey(1) & 255 in (ord("q"), 27):
                break

            seen = [
                worker for worker in payload["workers"]
                if worker["src"] == "meas" and worker["in_lane"]
            ]
            nearest = max(
                seen,
                key=lambda worker: cfg.LEFT_TAPE_OUTER_Y - worker["y"],
                default=None,
            )
            print(
                f"{guard.mode} | boxes={len(detections)} "
                f"measured_workers={len(seen)} | id={guard._target_worker_id} "
                f"| worker_line_cm="
                f"{None if nearest is None else round((cfg.LEFT_TAPE_OUTER_Y-nearest['y'])*100, 1)} "
                f"| right_cm={side_cm:.1f} | pwm={list(wheels)} | {guard.why}",
                flush=True,
            )
            if guard.mode == "STOP" and guard.cut.fault:
                motor.stop()
                break
            if any(wheels):
                if time.monotonic() - frame_t > cfg.MAX_AGE:
                    raise ValueError("expired frame; no pulse")
                motor.pulse(wheels, cfg.DT)
                if cfg.STOP_DELAY:
                    time.sleep(cfg.STOP_DELAY)
        return 0
    finally:
        try:
            if guard is not None:
                guard.reset()
        finally:
            try:
                if motor is not None:
                    motor.stop()
            finally:
                if sensor is not None:
                    sensor.close()
                if camera is not None:
                    close_camera(camera)
                cv2.destroyAllWindows()


def camera_run(args, drive=False):
    """Preview cameras or route physical pulses through the production guard.

    The preview path is read-only. Physical pulses use SideGuard and require
    verified configuration, an independent X measurement and one READY arm.
    """
    if drive:
        return sideguard_camera_drive(args)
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
        if not args.weights: raise ValueError('provide local YOLO weights with --weights')
        weights_path=resolve_local_person_weights(args.weights)
        model=YOLO(str(weights_path))
        print(
            f"YOLO model={weights_path} classes={model.names} "
            f"selected_class={args.person_class} conf={args.confidence} imgsz={args.imgsz}",
            flush=True,
        )
    else: model=None
    proc=provider.CoordinateProcessor(H=H,img_size=size)
    # Do not use upstream primary: our own selector evaluates all workers.
    if drive:
        trial=StationaryGuardTest(demo=False);cut=trial.cut
        if not cfg.COORDINATE_ORIGIN_VERIFIED or cfg.FRONT_ORIGIN_OFFSET_LANE is None:
            raise ValueError('measure and verify front camera origin offset relative to chassis')
        offset=tuple(cfg.FRONT_ORIGIN_OFFSET_LANE)
        if args.motor_ids is None or args.wheel_signs is None: raise ValueError('explicit motor IDs and signs required')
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
                result=model.predict(frame,classes=[args.person_class],conf=args.confidence,imgsz=args.imgsz,verbose=False)[0]
                boxes=provider.from_ultralytics(result)
            output=proc.process(frame,boxes if model is not None else None,t=t)
            visual=provider.draw_on_image(frame.copy(),output.lane,proc.H,lane_debug=True)
            for d in boxes:
                cv2.rectangle(visual,(int(d.x1),int(d.y1)),(int(d.x2),int(d.y2)),(0,255,0),2)
            cv2.imshow('Front coordinate.py',visual)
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
                envelope = check_lane_motion(robot, cut, world_x=rx)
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
                mode, reason = c.mode, c.reason
                if mode != 'STOP':
                    try:
                        check_lane_motion(robot, cut, cmd, c.target, world_x=rx)
                    except ValueError as exc:
                        mode, cmd, reason = 'STOP', ZERO, str(exc)
                if mode=='RELEASE':
                    cmd, reason = ZERO, 'risk_cleared_stop_no_return'
                row=dict(t=t,worker_id=selected.id,worker_relative_x=wx,worker_y=wy,distance=d,
                         robot_x=rx,robot_y=ry,psi_deg=robot['psi_deg'],zone=source['zone'],move=source['move'],
                         mode=mode,pwm_x=cmd[0],pwm_y=cmd[1],target_relative_x=None if c.target is None else c.target[0],
                         target_y=None if c.target is None else c.target[1],age=now-t,reason=reason,executed=0,
                         lane_clearance=lane_clearance(ry, envelope),
                         right_distance_cm=None if us is None else us.distance_cm,
                         right_sensor_valid=None if us is None else us.sensor_valid,
                         buzzer_on=None if us is None else us.buzzer_on,
                         red_led_on=None if us is None else us.red_led_on)
                rows.append(row);print(row,flush=True)
                if mode=='STOP':raise ValueError(reason)
                if mode=='RELEASE':
                    if motor: motor.stop()
                    finished=moved and held
                    print('Risk cleared: stopped at current position; no return/LKAS.')
                    if motor:
                        print('PHYSICAL GUARD TRIAL:', 'SEQUENCE COMPLETE' if finished else 'INCOMPLETE')
                    break
                if motor:
                    if mode=='HOLD': held=True
                    qx,qy=abs(wx)-cut.length/2,abs(wy-ry)-cut.width/2
                    gap=math.hypot(max(qx,0),max(qy,0))+min(max(qx,qy),0)-cut.radius
                    road=cut.side*(cut.line-ry)-cut.width/2
                    if min(gap,road)<cut.margin+cut.allowance:raise ValueError('current measured clearance invalid')
                    if cmd!=ZERO:
                        check_lane_motion(robot, cut, cmd, c.target, world_x=rx)
                        if time.monotonic()-t>cfg.MAX_AGE:raise ValueError('expired frame')
                        motor.axis(cmd,cfg.DT);rows[-1]['executed']=1;moved=True;time.sleep(cfg.STOP_DELAY)
            except (ValueError,TypeError,OverflowError) as exc:
                print('CAMERA STOP / no PWM:',exc,flush=True)
                if drive or active:
                    cut.fault=True
                    break
        # Preview never actuates. Its guard warnings stay visible, while the
        # separately armed physical path rechecks every live frame and pulse.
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
    for name in cfg.MQ_TRACKING_TOPIC_NAMES:
        print(name, getattr(topics,name,None), "FOUND" if hasattr(topics,name) else "MISSING")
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
        self.names=(*cfg.MQ_TRACKING_TOPIC_NAMES,"LANE","ULTRASONICS")
        self.topics={name:getattr(topics,name) for name in self.names}
        schema_check=topics.check
        self.mq=MQ(topics=tuple(self.topics.values()))
        self.reader=TeamMQReader(self.mq,{},recv,check_fn=schema_check)

    def close(self):
        self.mq.close()

    @staticmethod
    def sample_from_states(states, side, *, now_ts=None):
        now = time.monotonic() if now_ts is None else now_ts
        preview=tracking_payload_preview(states, now_ts=now,
                            line_y=side*cfg.BOARD_WIDTH/2, road_side=side)
        if not preview["valid"]:
            raise ValueError(preview["reason"])
        row=next(w for w in preview["workers"] if w["id"]==preview["selected"]["id"])
        def data(name):
            state=states.get(name,{})
            if state.get("fresh") is not True or state.get("schema_valid") is not True:
                raise ValueError("waiting for fresh/schema-valid "+name)
            return state["data"]
        lane=data("LANE")
        if lane.get("lane_detected") is not True:
            raise ValueError("lane not detected")
        ry=finite(lane.get("robot_y"))
        right=finite(data("ULTRASONICS").get("side_d"))
        if not 0 < right < 3.99:
            raise ValueError("right sensor unknown/out of range")
        return dict(row, robot_y=ry, right_cm=right*100,
                    risk_level=preview["selected"]["risk_level"],
                    worker_count=len(preview["workers"]))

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
        raise ValueError("new tracking MQ interface is diagnostic-only; physical synchronization and corridor verification required")


def mq_guard_test(args, *, drive=False):
    print("MQ GUARD TEST: no local calibration file; using team publishers.",flush=True)
    print("If no data arrives, start only verified sensor/vision publishers and broker.",flush=True)
    live=LiveGuardInputs(args)
    try:
        if drive:
            raise ValueError("new tracking MQ drive disabled; use --mq-guard-test for passive verification")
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
                state=("RIGHT 5cm / WARNING" if r["right_cm"]<=5 else
                       "CROSSED / STOP" if d<=0 else
                       "INSIDE 20cm / STOP" if d<=CUTIN_DISTANCE else
                       "APPROACH / proposed CUT_IN" if r["will_enter_20cm"] else "OBSERVE")
                print(f'{state} | ID={r["id"]} | workers={r["worker_count"]} | distance={d*100:.1f}cm | '
                      f'line_time={r["time_to_line"]}s | entry20={r["time_to_20cm"]}s | '
                      f'robot_y={r["robot_y"]:.3f}m | right={r["right_cm"]:.1f}cm | MOTOR=OFF',flush=True)
            except (ValueError,KeyError,TypeError) as exc:
                partial=team_payload_preview(states,line_y=live.line,road_side=live.side,now_ts=time.monotonic())
                print(f"WAIT {time.monotonic()-start:.1f}s: {exc} | MOTOR=OFF "
                      f"| tracking={partial['tracking']} | right_cm={partial['right_reported_distance_cm']}",flush=True)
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
            preview=team_payload_preview(states,line_y=cfg.LEFT_TAPE_OUTER_Y if args.side=="left" else cfg.RIGHT_TAPE_OUTER_Y,road_side=1 if args.side=="left" else -1,now_ts=time.monotonic())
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




def report_trial(test, csv_path, label):
    """Report the same checks for synthetic and recorded-input trials."""
    print(label)
    prev=None
    for r in test.rows:
        if r['mode']!=prev:
            print(f"{r['t']:5.1f}s | {r['mode']:7} | distance={r['distance']:.3f} m | {r['reason']}")
            prev=r['mode']
    if test.stop_reason:
        print('STOP reason:', test.stop_reason)
    checks=test.checks()
    for key,value in checks.items():
        print(f"{key:45} {'PASS' if value else 'FAIL'}")
    if test.rows:
        path=Path(csv_path)
        path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=list(test.rows[0]))
            w.writeheader()
            w.writerows(test.rows)
    overall=all(checks.values())
    print('OVERALL:', 'PASS' if overall else 'FAIL')
    print('No motor output. Not a physical safety certification.')
    return 0 if overall else 1


def auto_cutin(csv_path='results/stationary_guard.csv'):
    """Run our independent synthetic guard trial, never drive hardware.

    Uses StationaryGuardTest -> CoordinateResultBridge -> PredictionSide
    and CutinSide (including target generation), with demo_frames supplying
    synthetic poses and cmd_speed updating the ideal plant.
    """
    test=StationaryGuardTest(demo=True)
    demo_frames(test)
    return report_trial(test, csv_path, 'SYNTHETIC DEMO')


def has_module(name):
    """Discovery only: importing the motor driver could touch hardware."""
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError):
        return False


def robot_launch_environment():
    # On a PC, preserve the read-only default. A robot launch still does not
    # authorize motion; VNC requires a display and an explicit operator.
    return sys.platform.startswith("linux") and has_module("Raspbot_Lib")


def resolve_local_person_weights(value):
    """Only an existing local model; do not download or guess a model class."""
    p = Path(value).expanduser()
    candidates = (p,) if p.is_absolute() else (REPO_ROOT / p, Path.cwd() / p)
    for candidate in candidates:
        if candidate.is_file() and candidate.suffix.lower() in (".pt", ".onnx"):
            return candidate.resolve()
    raise ValueError("사람 인식용 로컬 .pt/.onnx 모델 파일을 찾을 수 없습니다: " + str(value))


def default_person_weights():
    directories = (
        REPO_ROOT,
        REPO_ROOT / "simulation" / "models",
        REPO_ROOT / "dataset",
        REPO_ROOT / "models",
        HERE,
        Path.cwd(),
        Path.home(),
    )
    for filename in ("yolov8n_cone81_640.onnx", "yolov8n.pt", "yolov8n.onnx"):
        for directory in directories:
            p = directory / filename
            if p.is_file():
                return p.resolve()
    return None


def read_wheel_map(args):
    """Require the operator's verified FL RL FR RR mapping; no default signs."""
    ids = args.motor_ids
    signs = args.wheel_signs
    if ids is None:
        ids = [int(v) for v in input(
            "검증한 모터 ID 4개 (좌전 좌후 우전 우후, 공백 구분): ").split()]
    if signs is None:
        signs = [int(v) for v in input(
            "검증한 전진 모터 극성 4개 (+1/-1, 같은 순서): ").split()]
    if len(ids)!=4 or sorted(ids) not in ([0,1,2,3],[1,2,3,4]):
        raise ValueError("모터 ID 4개가 서로 달라야 합니다 (0~3 또는 1~4).")
    if len(signs)!=4 or any(v not in (-1,1) for v in signs):
        raise ValueError("모터 극성은 각 바퀴에 +1 또는 -1이어야 합니다.")
    return list(ids), list(signs)


def vnc_guard_launch(args):
    """Direct supervised physical launch; there is no separate preview phase."""
    import os
    print("\n=== RASPBOT V2 / VNC 방호 테스트 ===", flush=True)
    if not robot_launch_environment():
        raise ValueError("Raspbot_Lib가 있는 로봇 Linux 환경에서 실행하세요. PC는 --sim 또는 --preflight.")
    if args.front_only:
        print("전방 카메라 단독 모드: 후방 진단 영상 없이 감독형 펄스 시험을 진행합니다.", flush=True)
    missing = [name for name in ("cv2", "numpy", "ultralytics", "gpiozero")
               if not has_module(name)]
    if missing:
        raise ValueError("카메라/좌표 모듈 없음: " + ", ".join(missing))
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise ValueError("VNC 데스크톱에서 실행하세요. 화면 연결 없음.")
    if args.lane_only:
        raise ValueError("--vnc requires person detection; remove --lane-only")
    weights = (
        resolve_local_person_weights(args.weights)
        if args.weights else default_person_weights()
    )
    if weights is None:
        raise ValueError(
            "local person-detection model not found; place yolov8n.onnx in "
            "simulation/models or pass --weights"
        )
    print("다른 모터 제어 프로그램(main.py, cutin_test.py 등)을 모두 종료하고, "
          "모형 작업자만 사용하고 시험 구역을 비우세요.", flush=True)
    drive_args = copy(args)
    drive_args.weights = str(weights)
    drive_args.camera, drive_args.camera_drive = False, True
    drive_args.lane_only = False
    drive_args.manual_world_x = drive_args.guided_setup = True
    drive_args.right_ultrasonic = True
    print("별도 미리보기 없이 실측 설정 후 SideGuard 구동 경로로 진입합니다.", flush=True)
    return camera_run(drive_args, drive=True)


# ---------- Team simulation/sim connection (virtual motor only) ----------
class TeamSimulationGuard:
    """Adapter for simulation/messages.py, not the physical MQ or GPIO API.

    The simulator measures x from the track origin, y from the shared
    centre boundary. Tracker x is front-camera-relative and its y is
    chassis-relative. Only the adapter reconciles those two conventions.
    """
    def __init__(self, settings):
        self.settings = settings
        self.side = 1 if settings["WORK_LANE"] == 2 else -1
        if settings["WORK_LANE"] not in (1, 2):
            raise ValueError("WORK_LANE must be 1 or 2")
        self.board = finite(settings["BOARD_WIDTH"])
        self.length = finite(settings["TRACK_LENGTH"])
        self.cam_x = finite(settings["FRONT_CAM_X"])
        self.max_age = min(finite(settings["MSG_MAX_AGE"]), .3)
        if self.max_age <= 0:
            raise ValueError("invalid simulator message age")
        # Virtual test values only: never written to avoidance_side/config.py.
        self.pred = PredictionSide(0., self.side, cfg.CLEAR_DISTANCE,
                                   cfg.CLEAR_HOLD, self.max_age)
        self.cut = CutinSide(
            line_y=0., road_side=self.side,
            robot_length=finite(settings["ROBOT_LENGTH"]),
            robot_width=finite(settings["ROBOT_WIDTH"]),
            worker_radius=finite(settings["SIM"]["WORKER_RADIUS"]),
            margin=.005, allowance=.002, dt=cfg.DT)
        self.done = self.fault = False
        self.selected = None

    def _result(self, mode, reason, *, speed=(0., 0.), target=None, distance=None):
        return dict(mode=mode, reason=reason, speed=speed, target=target,
                    selected_id=self.selected, distance=distance)

    def stop(self, reason, *, latch=False):
        if latch or self.cut.active:
            self.fault = self.cut.fault = True
        return self._result("STOP", reason)

    def _in_bounds(self, x, y, yaw):
        # Outer tape edge: the shared board boundary at y=0; far edge
        # at +/- BOARD_WIDTH. Include the rotated rectangular footprint.
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        pad = self.cut.margin + self.cut.allowance
        hx = c*self.cut.length/2 + s*self.cut.width/2 + pad
        hy = s*self.cut.length/2 + c*self.cut.width/2 + pad
        depth = -self.side*y
        return (hx-1e-9 <= x <= self.length-hx+1e-9 and
                hy-1e-9 <= depth <= self.board-hy+1e-9)

    def _fresh(self, packet, now):
        if not isinstance(packet, dict):
            return False
        age = now-finite(packet["t"])
        return -0.01 <= age <= self.max_age

    def step(self, packets, now):
        if self.done:
            return self._result("RELEASE", "risk_cleared_stop_no_return")
        if self.fault:
            return self._result("STOP", "latched_stop")
        try:
            for channel in ("workers", "odom", "ultrasonic"):
                if not self._fresh(packets.get(channel), now):
                    return self.stop("missing_or_stale_" + channel)
            wmsg, pose, sonar = (packets[k] for k in ("workers", "odom", "ultrasonic"))
            t = finite(wmsg["t"])
            if abs(t-finite(pose["t"])) > self.max_age:
                return self.stop("unsynchronized_odom")
            rx, ry, yaw = (finite(pose[k]) for k in ("x", "y", "yaw"))
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            # Fixed-heading CutinSide is not a steering controller.
            if abs(yaw) > math.radians(2):
                return self.stop("robot_not_aligned")
            if not self._in_bounds(rx, ry, yaw):
                return self.stop("current_outside_work_lane")
            right = sonar.get("right")
            if right is not None and not 0 <= finite(right):
                return self.stop("invalid_ultrasonic")
            warning = self.cut.update_right_warning(
                None if right is None else float(right)*100, now_ts=now)
            if warning.proximity_detected or (right is not None and float(right) <= .05):
                return self.stop("right_5cm")
            front = sonar.get("front")
            if front is not None and not 0 <= finite(front):
                return self.stop("invalid_front_ultrasonic")

            from prediction_side import select_most_dangerous, entry_time_20cm
            c, s = math.cos(yaw), math.sin(yaw)
            observations, unseen, obstacles = [], [], []
            ids = set()
            for w in wmsg["workers"]:
                wid = w["id"]
                if type(wid) is not int or wid in ids or type(w["visible"]) is not bool:
                    return self.stop("invalid_worker_id_or_visibility")
                ids.add(wid)
                x, y = finite(w["x"])+self.cam_x, finite(w["y"])
                lx, ly = c*x-s*y, ry+s*x+c*y
                raw_d = finite(w["dist_to_line"])
                geometric_d = -self.side*ly
                if raw_d < 0 or abs(abs(geometric_d)-raw_d) > .08:
                    return self.stop("worker_coordinate_mismatch")
                # The tracker reports absolute line distance. Retain its
                # crossing sign from world coordinates; don't hide crossings.
                distance = min(raw_d, geometric_d)
                line_time = w.get("time_to_line")
                if line_time is not None:
                    line_time = finite(line_time)
                eta = entry_time_20cm(distance, line_time)
                forecast = (
                    (w.get("zone") == "approach" and w.get("move") == "to_line"
                     and distance <= APPROACH_DISTANCE)
                    or (eta is not None and eta <= 1.0 and distance <= APPROACH_DISTANCE)
                )
                row = dict(t=t, id=wid, x=lx, y=ly, distance=distance,
                           will_enter_20cm=bool(forecast), valid=True, src="meas")
                if w["visible"]:
                    observations.append(row)
                else:
                    unseen.append(row)
            # Conservatively keep unobserved people as path obstacles; don't
            # start or switch a guard target based only on extrapolated data.
            if any(w["id"] == self.selected or w["distance"] <= CUTIN_DISTANCE
                   or w["will_enter_20cm"] for w in unseen):
                return self.stop("dangerous_worker_not_visible")
            if not observations:
                return self.stop("worker_lost") if self.cut.active else self._result("NORMAL", "waiting_for_visible_worker")
            best, all_ = select_most_dangerous(
                observations, now_ts=max(t, now), max_age=self.max_age, snapshot_t=t)
            if self.selected != best.id:
                if self.cut.active:
                    return self.stop("active_target_changed")
                self.pred.reset()
            if self.pred.last_t is not None:
                if t <= self.pred.last_t:
                    # Never execute another movement from a duplicate snapshot.
                    return self._result("HOLD" if self.cut.active else "NORMAL", "waiting_for_new_workers")
                if t-self.pred.last_t > self.max_age and not self.cut.active:
                    self.pred.reset()
            self.selected = best.id
            q = self.pred.update((best.x, best.y), t, best.id, max(t, now),
                                 distance=best.distance, will_enter_20cm=best.will_enter_20cm)
            if best.distance <= CUTIN_DISTANCE and not self.cut.active:
                return self.stop("already_in_20cm_stop", latch=True)
            obstacles.extend((w.x, w.y) for w in all_ if w.id != best.id)
            obstacles.extend((w["x"], w["y"]) for w in unseen)
            # Simulated cones use the same front-camera-relative convention.
            for cone in wmsg.get("cones", ()):
                x, y = finite(cone["x"])+self.cam_x, finite(cone["y"])
                obstacles.append((c*x-s*y, ry+s*x+c*y))
            control = self.cut.update(q, (0., ry), robot_valid=True,
                                      area_clear=True, other_workers=obstacles)
            if control.mode == "STOP":
                return self.stop(control.reason, latch=True)
            if control.mode == "RELEASE":
                self.done = True
                return self._result("RELEASE", "risk_cleared_stop_no_return",
                                    distance=best.distance)
            speed = cmd_speed(control.cmd) if control.mode == "CUT_IN" else (0., 0.)
            target = control.target
            if target is not None and not self._in_bounds(rx+target[0], target[1], yaw):
                return self.stop("target_outside_work_lane")
            vx, vy = speed
            # Include one timeout interval: if the publisher stops, the
            # virtual motor may retain its last command until CMD_TIMEOUT.
            horizon = max(cfg.DT, finite(self.settings["CMD_TIMEOUT"]))
            if not self._in_bounds(rx+(c*vx-s*vy)*horizon,
                                   ry+(s*vx+c*vy)*horizon, yaw):
                # Virtual cmd is in m/s (not a hardware PWM). Reduce it
                # near an edge instead of allowing a watchdog-sized step
                # outside the board. This is simulation-only saturation.
                lo, hi = 0., 1.
                for _ in range(24):
                    k = (lo+hi)/2
                    if self._in_bounds(rx+(c*vx-s*vy)*horizon*k,
                                       ry+(s*vx+c*vy)*horizon*k, yaw):
                        lo = k
                    else:
                        hi = k
                if lo <= 1e-6:
                    return self.stop("next_step_outside_work_lane")
                vx, vy = vx*lo, vy*lo
                speed = (vx, vy)
            if vx > 0 and front is not None and float(front) <= .05:
                return self.stop("front_obstacle_5cm")
            return self._result(control.mode, control.reason, speed=speed,
                                target=target, distance=best.distance)
        except (KeyError, ValueError, TypeError, OverflowError, AttributeError) as exc:
            return self.stop("invalid_sim_input: " + str(exc))


# Run the actual tracker core in a separate interpreter with simulation/
# as cwd. Avoid the team's physical TeamSender and same-name config modules.
_TEAM_SIM_TRACKER = r"""
import time
from config import load_config
from bus import Publisher, Subscriber
import messages
from worker_tracker.core import WorkerTrackerCore
cfg = load_config()
core = WorkerTrackerCore(cfg)
pub = Publisher(cfg, "worker_tracker")
sub = Subscriber(cfg, ("odom", "line_state", "ultrasonic", "detections"))
period = 1 / cfg["WORKER_TRACKER"]["HZ"]
try:
    due = time.monotonic()
    while True:
        due = max(due + period, time.monotonic())
        while (left := due - time.monotonic()) > 0:
            for channel, msg in sub.poll(left):
                if not messages.validate(channel, msg):
                    getattr(core, "on_" + channel)(msg, time.time())
        out = core.update(time.time())
        if out is not None:
            pub.send("workers", out)
except KeyboardInterrupt:
    pass
finally:
    sub.close()
    pub.close()
"""


def run_team_sim(args):
    """Launch the team's simulator and connect our algorithms via its bus."""
    import subprocess
    import yaml
    if not math.isfinite(args.team_sim_seconds) or args.team_sim_seconds < 0:
        raise ValueError("--team-sim-seconds must be nonnegative")
    sim_dir = REPO_ROOT / "simulation"
    for file in ("config.yaml", "sim/__main__.py", "worker_tracker/core.py", "bus.py", "messages.py"):
        if not (sim_dir / file).is_file():
            raise FileNotFoundError(f"team simulator file missing: {sim_dir / file}")
    settings = yaml.safe_load((sim_dir / "config.yaml").read_text(encoding="utf-8"))
    # Refuse nonlocal destinations: this option is strictly simulation only.
    if settings["HOST"] not in ("127.0.0.1", "localhost", "::1"):
        raise ValueError("team simulation requires a loopback HOST")
    from simulation.bus import Publisher, Subscriber
    from simulation import messages
    guard = TeamSimulationGuard(settings)
    channels = ("workers", "odom", "ultrasonic", "line_state")
    pub = sub = None
    children = []
    deadline = None
    last = None
    try:
        # Reserve the command port before spawning anything, preventing two
        # active behavior managers from silently competing for the robot.
        pub = Publisher(settings, "behavior_manager")
        sub = Subscriber(settings, channels)
        cmd = [sys.executable, "-u", "-m", "sim", "--real",
               "worker_tracker,behavior_manager", "--no-keyboard",
               "--view", args.team_sim_view]
        if args.team_sim_headless:
            cmd += ["--headless"]
        if args.team_sim_seconds:
            cmd += ["--seconds", str(args.team_sim_seconds)]
            deadline = time.monotonic()+args.team_sim_seconds+15
        children.append(subprocess.Popen(cmd, cwd=sim_dir))
        children.append(subprocess.Popen([sys.executable, "-u", "-c", _TEAM_SIM_TRACKER], cwd=sim_dir))
        print("[team-sim] Virtual robot only | workers -> prediction -> cutin -> cmd/state", flush=True)
        print("[team-sim] Wait for tracking. Ctrl+C or close simulator to stop.", flush=True)
        print(f"[team-sim] lane={settings['WORK_LANE']} board={guard.board:.2f} m "
              f"length={guard.length:.2f} m worker radius={guard.cut.radius:.2f} m", flush=True)
        packets = {}
        due = time.monotonic()
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                break
            if (code := children[0].poll()) is not None:
                return int(code != 0)
            if children[1].poll() is not None:
                raise RuntimeError("simulation worker_tracker exited")
            due = max(due+cfg.DT, time.monotonic())
            while (left := due-time.monotonic()) > 0:
                for channel, msg in sub.poll(left):
                    if not messages.validate(channel, msg):
                        packets[channel] = msg
                    else:
                        packets.pop(channel, None)
            result = guard.step(packets, time.time())
            vx, vy = result["speed"]
            if abs(vy) > 1e-9:
                result = guard.stop("non_longitudinal_command", latch=True)
                vx = vy = 0.0
            # The simulation bus has no dedicated LED field. Log the virtual
            # LED phase instead of inventing a new state message schema.
            led = guard_warning_led(result["mode"], time.time())
            mode = {"NORMAL": "idle", "CUT_IN": "intercept", "HOLD": "block",
                    "STOP": "stop", "RELEASE": "stop"}[result["mode"]]
            pub.send("cmd", messages.make_cmd(vx, vy, 0.0))
            pub.send("state", messages.make_state(mode,
                "backward" if vx < 0 else "forward", result["selected_id"]))
            label = result["mode"], result["reason"], result["selected_id"], led
            if label != last:
                d = result["distance"]
                line = packets.get("line_state", {}).get("valid", False)
                print(f"[team-sim] {label[0]} id={label[2]} d={d} "
                      f"vx={vx:.3f} vy={vy:.3f} LED={'ON' if led else 'OFF'} line_valid={line} | {label[1]}", flush=True)
                last = label
    except KeyboardInterrupt:
        pass
    finally:
        if pub is not None:
            try:
                pub.send("cmd", messages.make_cmd(0., 0., 0.))
                pub.send("state", messages.make_state("stop", "forward"))
            except Exception:
                pass
        # Only children owned by this test are terminated.
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
        for child in reversed(children):
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        if sub is not None:
            sub.close()
        if pub is not None:
            pub.close()
    return 0


def main():
    p=argparse.ArgumentParser(description=__doc__)
    group=p.add_mutually_exclusive_group()
    group.add_argument('--team-sim',action='store_true',help='Launch team simulation/sim and our virtual-only guard controller')
    p.add_argument('--team-sim-view',choices=('2d','3d'),default='3d')
    p.add_argument('--team-sim-headless',action='store_true')
    p.add_argument('--team-sim-seconds',type=float,default=0.,help='Virtual test duration; zero means until closed')
    group.add_argument('--preflight',action='store_true',help='Inspect configuration and dependencies without motion')
    group.add_argument('--vnc',action='store_true',help='Direct supervised SideGuard setup on the robot')
    group.add_argument('--axis-check',action='store_true',help='Single supervised empty-area calibrated axis pulse')
    group.add_argument('--demo','--sim',dest='demo',action='store_true',help='Independent synthetic protection trial; no hardware')
    group.add_argument('--motor-check',action='store_true',help='Supervised lifted-wheel direction check')
    group.add_argument('--hardware',action='store_true',help='Supervised manual measured-position pulse test')
    group.add_argument('--camera-view',action='store_true',help='Show dual camera video only, no motor')
    group.add_argument('--rear-camera',action='store_true',help='Rear calibration diagnostic, optional YOLO, no motor')
    group.add_argument('--inspect-calib',action='store_true',help='Validate provided calibration files, no camera')
    group.add_argument('--camera',action='store_true',help='Front coordinate.py YOLO + rear visual monitoring, no motor')
    group.add_argument('--camera-drive','--guard-drive',dest='camera_drive',action='store_true',
                       help='Actual supervised camera-based guard pulse with independently measured chassis X')
    group.add_argument('--cutin-drive',action='store_true',
                       help='Run the local front-only CutIn controller with supervised short pulses')
    group.add_argument('--ultrasonic-test',action='store_true',help='BCM 23/24 sensor warning diagnostic, no motor')
    group.add_argument('--mq-guard-test',action='store_true',help='Live stationary approach diagnostic, no motor')
    group.add_argument('--mq-guard-drive',action='store_true',help='Disabled until new tracking frame and synchronization are verified')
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
    p.add_argument('--coordinate-calib',help='Front calibration path override; searches coordinate/ first')
    p.add_argument('--lane-only',action='store_true',help='Preview red tape lane without YOLO')
    p.add_argument('--front-only',action='store_true',help='Use front camera only; skip rear diagnostics')
    p.add_argument('--manual-world-x',action='store_true',help='Supervised camera-drive: independently measure chassis X before each pulse')
    p.add_argument('--weights',help='Local installed YOLO detection model path')
    p.add_argument('--person-class',type=int,default=0)
    p.add_argument('--confidence',type=float,default=.25)
    p.add_argument(
        '--imgsz',
        type=int,
        default=320,
        help='YOLO inference size; smaller values reduce latency, verify worker detection',
    )
    p.add_argument('--side',choices=('left','right'),default='left',help='Preview traffic side only; drive uses real config')
    p.add_argument('--motor-ids',nargs=4,type=int,metavar=('FL','RL','FR','RR'),help='Confirmed motor IDs in wheel order')
    p.add_argument('--wheel-signs',nargs=4,type=int,metavar=('FL','RL','FR','RR'),help='Confirmed forward polarity per wheel')
    group.add_argument('--input',help='Recorded JSONL frames; - for stdin. Replay, no motor output.')
    p.add_argument('--csv',default='results/stationary_guard.csv')
    args=p.parse_args()
    if args.team_sim:
        try:
            return run_team_sim(args)
        except (ImportError, OSError, RuntimeError, ValueError, TypeError, KeyError) as exc:
            print("TEAM SIM STOP:", exc, file=sys.stderr, flush=True)
            return 2
    if args.demo_geometry and not args.mq_replay:
        p.error("--demo-geometry applies only to --mq-replay")
    explicit_mode = any((args.preflight, args.vnc, args.demo, args.motor_check,
                         args.axis_check, args.hardware, args.camera_view,
                         args.rear_camera, args.inspect_calib, args.camera,
                         args.camera_drive, args.cutin_drive, args.input, args.ultrasonic_test,
                         args.mq_guard_test, args.mq_guard_drive, args.mq_monitor,
                         args.mq_check, args.mq_replay))
    if args.vnc or (not explicit_mode and robot_launch_environment()):
        try:
            return vnc_guard_launch(args)
        except (ValueError, TypeError, KeyError, ImportError, RuntimeError,
                OSError, KeyboardInterrupt, EOFError) as exc:
            print("VNC TEST STOP:", repr(exc), file=sys.stderr, flush=True)
            return 2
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
    if args.guided_setup and not (args.camera_drive or args.cutin_drive):
        p.error("--guided-setup applies only to --guard-drive or --cutin-drive")
    if args.right_ultrasonic and not (args.camera or args.camera_drive or args.cutin_drive):
        p.error("--right-ultrasonic applies only to --camera or a physical drive mode")
    if args.ultrasonic_test:
        try:
            from cutin_side import test_right_ultrasonic
            return test_right_ultrasonic()
        except (ImportError, RuntimeError, OSError, ValueError) as exc:
            print("ULTRASONIC TEST STOP:", exc, file=sys.stderr)
            return 2
    if args.preflight or not any((args.demo,args.motor_check,args.axis_check,args.hardware,args.camera_view,args.rear_camera,args.inspect_calib,args.camera,args.camera_drive,args.cutin_drive,args.input)):
        print("Read-only preflight. On the robot, F5 or --vnc starts supervised SideGuard setup.",flush=True)
        return preflight(args)
    if args.cutin_drive:
        try:
            return cutin_camera_drive(args)
        except (ValueError,TypeError,KeyError,ImportError,RuntimeError,OSError,KeyboardInterrupt,EOFError) as exc:
            print('CUTIN DRIVE STOP:', repr(exc), file=sys.stderr, flush=True)
            return 2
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
        if args.demo:
            return auto_cutin(args.csv)
        test=StationaryGuardTest(demo=False)
    except (TypeError,ValueError) as exc:
        print('CONFIGURATION STOP:',exc,file=sys.stderr)
        return 2
    source=sys.stdin if args.input=='-' else open(args.input,encoding='utf-8')
    try:
        for line in source:
            if not line.strip():
                continue
            try:
                f=json.loads(line)
                # Use recorded reception time in the source acquisition clock.
                q=test.step(f,now_ts=f['received_t'])
            except (ValueError,TypeError,KeyError) as exc:
                q=test._stop(str(exc))
            print(q)
            if q['mode']=='STOP' or test.done:
                break
    finally:
        if source is not sys.stdin:
            source.close()
    return report_trial(test, args.csv, 'RECORDED DATA REPLAY (no motor output)')


if __name__=='__main__':
    # Allows normal Python cleanup on SIGTERM; not a motor-board watchdog.
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    raise SystemExit(main())
