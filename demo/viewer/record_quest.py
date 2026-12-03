"""Quest・V-Sido・グローブ・物理リーダーでカメラ映像と関節角を収録する。"""
import argparse
from contextlib import ExitStack
import csv
from datetime import datetime
import json
from pathlib import Path
from queue import SimpleQueue
import sys
import time
import threading
import tkinter as tk
from tkinter import ttk

from draccus.utils import DecodingError
import yaml

from topoarm_recording.config import camera_devices, device_arguments, read_config, settings
from topoarm_recording.episodes import Episodes
from topoarm_recording.inputs import QuestReader, calibrated_input, inputs, quest_configuration
from topoarm_recording.vsido import VsidoReceiver
from topoarm_recording import ROOT
from topoarm_sdk import Device
from camera_window import CAMERA_TITLES, CameraWindow

DISPLAY_FPS = 20
POSITION_FIRST_HZ = 50
INPUT_LABELS = {"vsido": "Leader (V-Sido)", "quest": "Quest", "glove": "Glove",
                "leader": "Leader (U2D2)"}
INPUT_KEYS = {"vsido": "vsido", "quest": "quest", "glove": "glove", "u2d2": "leader", "leader": "leader"}


def run(config, destination, hardware, cameras, read_profile=None, *, position_first=True,
        ik_hz=POSITION_FIRST_HZ, task_name=None, input_mode="quest", leader=None, vsido=None,
        backend="hardware"):
    simulated = backend == "mujoco"
    devices = camera_devices(cameras, Path.cwd())
    camera_sides = tuple(side for side in CAMERA_TITLES if side in devices)
    connection = hardware if isinstance(hardware, dict) else {"path": hardware}
    if simulated:
        from topoarm_recording.mujoco_backend import MujocoBackend, RECORD_HZ

        robot = MujocoBackend(connection["path"])
        robot.camera_views(camera_sides)
        fps = ik_hz = RECORD_HZ
    else:
        robot = Device(**connection, role="follower", read_profile=read_profile)
        fps = 100
    ik_period = 1 / ik_hz
    target_label = "MuJoCo" if simulated else "実機"
    input_label = INPUT_LABELS[input_mode]
    is_quest = input_mode == "quest"
    is_vsido = input_mode == "vsido"
    is_glove = input_mode == "glove"
    teleop_config = direct_quest_pose = None
    view = CameraWindow(f"{target_label}・LeRobot収録 | {input_label}", camera_sides)
    window, controls, status = view.root, view.controls, view.status
    panels, titles = view.panels, view.titles
    default_task = "Pack the black box into the box"
    task = tk.StringVar(value=task_name or default_task)
    ttk.Entry(controls,textvariable=task,width=44).pack(side="left")
    events = SimpleQueue()
    world_check = tk.BooleanVar(master=window, value=False)
    # Tkはメインスレッド専用。
    latest_status = ""
    task_text = task.get()
    def update_task(*_):
        nonlocal task_text
        task_text = task.get()
    task.trace_add("write", update_task)
    def set_status(message):
        nonlocal latest_status
        latest_status = message


    with ExitStack() as cleanup:
        import cv2
        from topoarm_recording.mac_cameras import CameraStreams
        if is_quest:
            print(f"{target_label} IK: " + (f"位置優先・{ik_hz} Hz設定" if position_first else "位置・姿勢"), flush=True)
        streams = robot if simulated else cleanup.enter_context(CameraStreams(devices))
        follower = cleanup.enter_context(ExitStack())
        window.update_idletasks()
        episodes = None
        if is_vsido:
            destination.mkdir(parents=True)
        else:
            episodes = Episodes(destination, robot.joints, fps=fps, hardware_timing=not simulated,
                                bam=not simulated and robot.cfg.options.read_profile == "bam",
                                camera_sides=camera_sides)
            cleanup.callback(episodes.close)
        udp = cleanup.enter_context(ExitStack())
        receiver = None
        packets = []
        conn = ExitStack()
        cleanup.callback(conn.close)
        def connect_input():
            if input_mode == "leader":
                return inputs("leader", None, conn, None, list(robot.joints), robot.hardware, leader,
                              follower_port=None if simulated else robot.cfg.port)
            if is_glove:
                return inputs("glove", teleop_config, conn, held, list(robot.joints), robot.hardware, None)
            return inputs("meta", teleop_config, conn, None, list(robot.joints), robot.hardware, None,
                          button_event=lambda _, key: events.put(key),
                          position_first=position_first, direct_quest_pose=direct_quest_pose,
                          measure_ik_error=True, ik_period=ik_period if position_first else None)
        read = None
        retry = start = 0.
        next_ik = 0.
        held = {}
        discard_title = "B 棄却／箱を再配置" if simulated else "B 棄却"
        for key,title in (("A","A 開始／採用"),("B",discard_title)):
            ttk.Button(controls,text=title,command=lambda k=key: events.put(k)).pack(side="left")
        if is_quest:
            ttk.Checkbutton(controls, text="ワールド座標", variable=world_check,
                            command=lambda: events.put(world_check.get())).pack(side="left")
        world_requested = False

        camera_paused = False
        floor_limited = (False, False)
        connected = False
        next_probe = 0.
        read_gap_since = None
        last_report = 0.
        sync_misses = {}
        camera_errors = {}
        timing = cleanup.enter_context((destination/"control-timing.csv").open("w", buffering=1))
        timing.write("command_time,camera_gui_ms,prepare_ms,read_ms,quest_ms,write_ms,input_ok,"
                     "left_active,right_active,left_delta_rad,right_delta_rad,recording,left_ik_hold,right_ik_hold,"
                     "quest_updated,left_position_error_mm,left_rotation_error_deg,right_position_error_mm,"
                     "right_rotation_error_deg,left_ik_stalled,right_ik_stalled,pose_frame,input_mode,"
                     "left_floor_limited,right_floor_limited,left_pad_requested_mm,right_pad_requested_mm,"
                     "left_pad_applied_mm,right_pad_applied_mm\n")
        pose_log = csv.writer(cleanup.enter_context((destination / "ik-pose.csv").open("w", buffering=1, newline="")))
        pose_log.writerow(("quest_time_s", "state_time_s", "command_time_s", "side",
                           "target_x_m", "target_y_m", "target_z_m", "actual_x_m", "actual_y_m", "actual_z_m"))
        previous_action = None
        last_result = ""
        cached_stamps = {}
        resized = {}

        def handle_buttons():
            nonlocal start, last_result, world_requested, held, previous_action
            while not events.empty():
                key = events.get()
                if isinstance(key, bool):
                    world_requested = key
                    continue
                if episodes is None:
                    continue
                idle = episodes.task is None
                frames = episodes.frames
                if not idle and key == "A" and frames:
                    set_status(f"{frames}フレームを保存中")
                finished = episodes.button(key,task_text)
                began = idle and episodes.task is not None
                if finished:
                    if is_vsido:
                        if key == "A":
                            journal = episodes.root / "udp-packets.jsonl"
                            with journal.open("a") as file:
                                for sample in packets:
                                    file.write(json.dumps({
                                        "episode_index": episodes.accepted - 1,
                                        "received_monotonic_s": sample.received,
                                        "leader_rad": sample.leader_rad,
                                        "packet": sample.raw,
                                    }, ensure_ascii=False) + "\n")
                        packets.clear()
                    last_result = (f"保存済み {episodes.accepted} 件・直近 {frames} フレーム"
                                   if key == "A" else f"棄却 {frames} フレーム")
                    print(f"収録{key}: {last_result} ({episodes.root})", flush=True)
                    set_status(last_result)
                if began:
                    start = time.monotonic()
                    print("収録A: 開始", flush=True)
                if simulated and (key == "B" or finished or began):
                    held = robot.reset_pose()
                    previous_action = held.copy()
                    print("MuJoCo 初期姿勢へ復帰", flush=True)
                    if is_quest and read is not None:
                        read.reset_pose(held, wait_for_grip=not began)
                    if key == "B" or finished:
                        try:
                            x, y, yaw = robot.reset_box()
                            placement = "箱を再配置"
                            print(f"MuJoCo {placement}: x={x:.3f} m, y={y:.3f} m, yaw={yaw:.1f}°", flush=True)
                        except RuntimeError as exc:
                            placement = str(exc)
                        last_result = f"{last_result}・{placement}" if finished else placement
                    set_status(f"{last_result}・初期姿勢へ復帰" if not began else "初期姿勢から収録開始")
                    return True
                if finished:
                    # 保存中に届いた次の操作は、新しいカメラ時刻で処理する。
                    return True
            return False

        def record_vsido(now, stamps, valid):
            nonlocal receiver, retry, episodes
            if receiver is None and now >= retry:
                try:
                    follower_ids = {joint.name: joint.id for joint in robot.cfg.joints}
                    leader_hw = yaml.safe_load((ROOT.parent / "config/hardware/leader.yaml").read_text())
                    leader_joints = {**leader_hw["joints"], **leader_hw.get("pan_tilt", {}).get("joints", {})}
                    leader_ids = {name: joint["id"] for name, joint in leader_joints.items()}
                    receiver = udp.enter_context(VsidoReceiver(vsido, follower_ids, leader_ids))
                except (ValueError, OSError, yaml.YAMLError) as exc:
                    set_status(f"UDP受信: {exc}")
                    retry = now + 1.
                else:
                    episodes = Episodes(destination / "vsido", receiver.follower_ids, fps=receiver.fps,
                                        hardware_timing=True, camera_sides=camera_sides)
                    cleanup.callback(episodes.close)
                    print(f"V-Sido UDP受信開始 ポート {receiver.port}、フォロワー {len(receiver.follower_ids)} 軸",
                          flush=True)
            if receiver is None:
                return .05
            sample = receiver.poll()
            if sample and episodes.task is not None and all(valid.values()):
                camera_times = tuple(stamps[side] for side in camera_sides)
                if all(abs(sample.received - stamp) <= .06 for stamp in camera_times):
                    host_times = (sample.received, sample.received, *camera_times)
                    episodes.frame(resized, sample.position, sample.goal, host_times=host_times,
                                   camera_valid=[valid[side] for side in camera_sides])
                    packets.append(sample)
            record_state = (f"収録中 {episodes.frames}フレーム" if episodes.task else (last_result or "待機中"))
            if receiver.error:
                record_state += f"　{receiver.error}"
            set_status(record_state)
            return 1 / receiver.fps

        def tick():
            nonlocal floor_limited
            nonlocal camera_paused, read, receiver, retry, held, connected, next_probe, last_report
            nonlocal previous_action, cached_stamps, resized, next_ik
            nonlocal read_gap_since, teleop_config, direct_quest_pose
            now = time.monotonic()
            try:
                if simulated:
                    robot.update()
                else:
                    streams.reconnect_stale()
                raw, stamps, valid = streams.latest_per_camera()
                fresh = all(valid.values())
                for side, frame in raw.items():
                    if cached_stamps.get(side) != stamps[side]:
                        resized[side] = cv2.resize(frame, (320,240), interpolation=cv2.INTER_AREA)
                        cached_stamps[side] = stamps[side]
                for side, is_valid in valid.items():
                    if not is_valid:
                        sync_misses[side] = sync_misses.get(side, 0) + 1
                if now-last_report > 5:
                    print(f"{target_label} カメラHz" if simulated else "実カメラHz",
                          streams.frame_rates(),flush=True)
                    if sync_misses:
                        print("カメラ同期条件外の制御周期数", sync_misses, flush=True)
                        sync_misses.clear()
                    for side, diag in streams.diagnostics().items():
                        error = diag.get("last_error")
                        if error and camera_errors.get(side) != (diag["opens"], error):
                            print(f"{side} カメラ状態 {diag['state']}、オープン {diag['opens']} 回"
                                  f"、直近のエラー {error}", flush=True)
                            camera_errors[side] = (diag["opens"], error)
                    last_report = now
                if handle_buttons():
                    return 1 / fps
                if is_vsido:
                    return record_vsido(now, stamps, valid)
                if (is_quest or is_glove) and teleop_config is None:
                    if now < next_probe:
                        return .05
                    if config is None:
                        set_status(f"{input_label}の接続・校正設定を指定してください")
                        next_probe = now + 3
                        return .05
                    try:
                        if is_quest:
                            calibration, direct_quest_pose = quest_configuration(config, robot.cfg)
                        else:
                            calibration = calibrated_input(config, robot.cfg)
                    except (DecodingError, KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as exc:
                        set_status(f"{input_label}の設定を読めません: {exc}")
                        next_probe = now + 3
                        return .05
                    teleop_config = calibration
                if not connected:
                    if not fresh:
                        set_status(f"{target_label} カメラ同期待ち" if simulated else "実カメラ同期待ち")
                    elif teleop_config is not None and not teleop_config.hardware_verified:
                        set_status(f"実カメラ表示中・{input_label}の実機校正が未確認")
                    elif now >= next_probe:
                        if input_mode == "leader" and read is None:
                            try:
                                read = connect_input()
                            except (ValueError, RuntimeError, OSError) as exc:
                                conn.close()
                                set_status(str(exc))
                                next_probe = now+1
                                return .05
                        try:
                            follower.enter_context(robot)
                        except RuntimeError as exc:
                            print(exc, flush=True)
                            set_status(str(exc))
                            next_probe = now+3
                        else:
                            robot.enable()
                            held = robot.read().position
                            connected = True
                            print(f"実機{len(robot.joints)}軸 接続・駆動開始", flush=True)
                    return .05
                if not fresh and not camera_paused:
                    held = robot.command(robot.read().position)
                    if is_quest and read:
                        read.pause(held)
                camera_paused = not fresh
                camera_done = time.monotonic()
                if read is None and now >= retry and not camera_paused:
                    try:
                        read = connect_input()
                    except (ValueError, RuntimeError, OSError) as exc:
                        print(f"{input_label}入力待機: {exc}",flush=True)
                        conn.close()
                        retry = time.monotonic()+1
                read_start = time.monotonic()
                state = robot.read().position
                read_done = time.monotonic()
                recovered = read_gap_since is not None
                if recovered:
                    held = state.copy()
                    if is_quest and read:
                        read.pause(held)
                    elif is_glove and read:
                        conn.close()
                        read = None
                    next_ik = 0.
                    read_gap_since = None
                    print("関節角の再受信・現在位置から再開", flush=True)
                quest_updated = False
                input_updated = False
                if not recovered and read and (simulated or read_start >= next_ik) and not camera_paused:
                    if is_quest and position_first and not simulated:
                        if not next_ik:
                            next_ik = read_start
                        # バス周期の揺れで位相をずらさず、間に合わなかった周期はスキップする。
                        next_ik += (int((read_start - next_ik) / ik_period) + 1) * ik_period
                    try:
                        if is_quest:
                            was_world = read.step.world_mode
                            held = read(0, state, world_requested=world_requested)
                            if was_world != read.step.world_mode:
                                label = "ワールド座標" if read.step.world_mode else "ヘッド相対"
                                print(f"Quest操作座標を切り替えました（{label}）", flush=True)
                            quest_updated = True
                        else:
                            held = read(0, state)
                        input_updated = True
                    except (ValueError, RuntimeError, OSError) as exc:
                        print(f"{input_label}入力待機: {exc}",flush=True)
                        conn.close()
                        read = None
                        retry = now+1
                        held = state.copy()
                solve_done = time.monotonic()
                applied = robot.command(held)
                sent = time.monotonic()
                deltas = [max((abs(applied[n]-previous_action[n]) for n in applied
                               if n.startswith(prefix)), default=0.) if previous_action else 0.
                          for prefix in ("L_joint","R_joint")]
                stamps = (now,camera_done,read_start,read_done,solve_done,sent)
                intervals = [(b-a)*1000 for a,b in zip(stamps,stamps[1:])]
                quest = read if is_quest else None
                active = [int(bool(quest and quest.step.active[side])) for side in ("left","right")]
                holds = [int(bool(quest and quest.step.ik_hold[side])) for side in ("left","right")]
                errors = read.step.ik_error if quest_updated else {}
                left_error = errors.get("left", ("", ""))
                right_error = errors.get("right", ("", ""))
                stalled = [int(read.step.stalls[side] > 0) if side in errors else "" for side in ("left", "right")]
                pose_frame = ("world" if quest.step.world_mode else "head_relative") if quest else ""
                floor = robot.floor_result
                if floor is not None:
                    floor_limited = tuple(f < 1. - 1e-7 for f in reversed(floor.fraction))
                    # 床面の高さを0 mmとする。SDKの並びは右・左、ログは左・右。
                    pad_height = tuple(distance * 1000 for distance in (*reversed(floor.before), *reversed(floor.after)))
                else:
                    floor_limited, pad_height = (False, False), ("",) * 4
                timing.write(",".join(map(str,[sent,*intervals,int(read is not None),*active,*deltas,
                                              int(episodes.task is not None),*holds,int(quest_updated),
                                              *left_error,*right_error,*stalled,pose_frame,input_mode,
                                              *map(int, floor_limited),*pad_height]))+"\n")
                if errors:
                    for side, positions in read.step.ik_positions.items():
                        pose_log.writerow((read.tracking["received"], read_done, sent, side, *positions))
                previous_action = applied
                if quest:
                    quest.accepted(applied)
                if position_first:
                    held = applied.copy()
                if now-last_report < .001 and quest:
                    print("Quest入力・SDK指令受理",flush=True)
                host_times = (read_done, sent, *(cached_stamps[s] for s in camera_sides))
                if (is_quest or input_updated) and (not simulated or (fresh and input_updated)):
                    episodes.frame(resized,state,applied,robot.last_states,host_times,[valid[s] for s in camera_sides])
                mode = f"収録中 {max(0., now-start):.1f}秒" if episodes.task else (last_result or "待機中")
                count = "" if last_result and not episodes.task else f"　採用 {episodes.accepted} 件"
                if camera_paused:
                    mode += "　腕保持・カメラ同期待ち"
                set_status(f"{mode}{count}")
            except Exception as exc:
                if isinstance(exc, RuntimeError) and str(exc).endswith(
                    ("読出し周期が欠落しました", "IDまたは項目が欠落しました")
                ):
                    if read_gap_since is None:
                        read_gap_since = time.monotonic()
                        print(f"実機読取を再試行: {exc}", flush=True)
                    set_status("関節角の再受信中")
                    if not connected or time.monotonic() - read_gap_since >= 1.:
                        # 収録バッファとカメラは開いたまま、フォロワーのポートだけを開き直す。
                        connected = False
                        try:
                            follower.close()
                        except RuntimeError as close_error:
                            print(f"フォロワー切断時: {close_error}", flush=True)
                        next_probe = time.monotonic() + 1.
                        previous_action = None
                        camera_paused = False
                        set_status("フォロワー再接続中")
                        print("フォロワー再接続中", flush=True)
                    return .02
                set_status(f"停止: {exc}")
                connected, read, receiver = False, None, None
                import traceback
                traceback.print_exc()
                return None
            return 1 / fps

        stop = threading.Event()
        def run_ticks():
            deadline = time.monotonic()
            while not stop.is_set():
                period = tick()
                if period is None:
                    return
                deadline += period
                now = time.monotonic()
                if deadline < now - period:
                    deadline = now
                stop.wait(max(0., deadline - now))

        def control_loop():
            nonlocal held, connected
            if not simulated:
                run_ticks()
                return
            try:
                # 描画コンテキストの生成・利用・破棄は同じスレッドで行う。
                with robot:
                    robot.enable()
                    held = robot.read().position
                    connected = True
                    print(f"MuJoCo {len(robot.joints)}軸 起動", flush=True)
                    run_ticks()
            except (ValueError, RuntimeError, OSError) as exc:
                connected = False
                set_status(f"MuJoCoの起動に失敗: {exc}")
                print(f"MuJoCoの起動に失敗: {exc}", flush=True)

        displayed_stamps = {}

        def update_headers(now):
            rates = streams.frame_rates()
            reader = read
            reader = reader if isinstance(reader, QuestReader) else None
            tracking = reader.tracking if reader is not None else {}
            live = (is_quest and teleop_config is not None
                    and 0 <= now - tracking.get("received", -1e9) <= teleop_config.input_timeout_s)
            limited = dict(zip(("left", "right"), floor_limited, strict=True)) if connected else {}
            for side, title in titles.items():
                box = panels[side].master
                rate = rates.get(side)
                label = f"{title}　取得 {rate:.1f} fps" if rate is not None else f"{title}　0 fps　カメラ LOST"
                if rate is None and side in displayed_stamps:
                    label += "・最終画像"
                if is_quest and (not live or (side != "front" and not tracking.get(side))):
                    label += "　Quest LOST"
                elif is_quest and reader is not None and side != "front" and reader.step.ik_hold[side]:
                    label += "　IK保持"
                if limited.get(side):
                    label += "　床制限"
                if box.cget("text") != label:
                    box.configure(text=label)

        refresh_deadline = time.monotonic()

        def refresh():
            nonlocal refresh_deadline
            # 表示はカメラごとの鮮度で更新する。同期やQuest再接続の待ち時間はここに持ち込まない。
            images, stamps, valid = streams.latest_per_camera(max_skew=float("inf"))
            updates = {}
            for side, available in valid.items():
                if available and displayed_stamps.get(side) != stamps[side]:
                    updates[side] = cv2.resize(images[side], (320, 240), interpolation=cv2.INTER_AREA)
                    displayed_stamps[side] = stamps[side]
            view.display(updates, keep_missing=True)
            reader, udp_receiver = read, receiver
            now = time.monotonic()
            if is_vsido:
                follower_online = udp_receiver is not None and now - udp_receiver.last_received <= .15
                input_online = udp_receiver is not None and now - udp_receiver.last_leader_received <= .15
            else:
                follower_online = connected and read_gap_since is None
                input_online = reader is not None
            follower_status = "接続" if follower_online else "未接続"
            input_status = "接続" if input_online else "未接続"
            labels = [f"{'MuJoCo' if simulated else 'Follower'}: {follower_status}", f"{input_label}: {input_status}"]
            if latest_status:
                labels.append(latest_status)
            if is_quest:
                world_active = isinstance(reader, QuestReader) and reader.step.world_mode
                label = "ワールド座標" if world_active else "ヘッド相対"
                if world_check.get() != world_active:
                    target = "ワールド座標" if world_check.get() else "ヘッド相対"
                    label += f" → {target}（両Grip解放待ち）"
                labels.append(label)
                if isinstance(reader, QuestReader) and reader.waiting_for_grip:
                    labels.append("両Grip解放待ち")
            status.set("　".join(labels))
            update_headers(now)
            refresh_deadline = max(refresh_deadline + 1 / DISPLAY_FPS, time.monotonic())
            window.after(max(1, round((refresh_deadline - time.monotonic()) * 1000)), refresh)

        worker = threading.Thread(target=control_loop, name="teleop-control")
        worker.start()
        try:
            window.after(1,refresh)
            window.mainloop()
        finally:
            stop.set()
            worker.join()


def recording_config(path, input_config=None, *, backend="hardware"):
    config, folder = read_config(path)
    cfg = settings(config, "record")
    profile, input_folder = read_config(input_config) if input_config is not None else ({}, folder)
    if input_config is not None:
        selected = profile.get("input")
        if not isinstance(selected, str) or selected not in INPUT_KEYS:
            raise ValueError("入力YAMLのinputにはquest・vsido・glove・u2d2を指定してください")
        key = INPUT_KEYS[selected]
        if key not in profile or profile.keys() - {"input", "root", key}:
            raise ValueError(f"入力YAMLにはinputと{key}を指定してください。rootも設定できます")
        cfg.update(profile)
    required = {"root", "task", "robot", "cameras"}
    optional = {"quest", "leader", "vsido", "glove", "input"}
    if not required <= cfg.keys() or not cfg.keys() <= required | optional:
        raise ValueError("収録設定にはroot・task・robot・camerasを指定します")
    if any(not isinstance(cfg[key], str) or not cfg[key].strip()
           for key in cfg.keys() & {"root", "task", "input"}):
        raise ValueError("収録設定の保存先・入力・タスクには空でない文字列を指定してください")
    selected = cfg.get("input", "quest")
    if not isinstance(selected, str) or selected not in INPUT_KEYS:
        raise ValueError("inputにはquest・vsido・glove・u2d2を指定してください")
    mode = INPUT_KEYS[selected]
    if backend == "mujoco" and mode == "vsido":
        raise ValueError("V-Sido収録には --backend hardware を指定してください")
    root_folder = input_folder if "root" in profile else folder
    root = (root_folder / cfg["root"]).resolve()
    if root.exists():
        raise ValueError(f"未使用の収録先を指定してください: {root}")

    hardware = device_arguments(cfg["robot"], folder)
    source_folder = input_folder if mode in profile else folder
    source = cfg.get(mode)
    leader = device_arguments(source, source_folder) if mode == "leader" and source is not None else None
    if isinstance(source, str) and mode != "leader":
        source = (source_folder / source).resolve()
    files = {"robot": hardware["path"]}
    if leader is not None:
        files["leader"] = leader["path"]
    for key, file in files.items():
        if not file.is_file():
            raise ValueError(f"{key}の設定ファイルがありません: {file}")
    return dict(config=source if mode in ("quest", "glove") else None, destination=root, hardware=hardware,
                cameras=camera_devices(cfg["cameras"], folder), task_name=cfg["task"].strip(),
                input_mode=mode, leader=leader, vsido=source if mode == "vsido" else None,
                backend=backend)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--config",type=Path)
    parser.add_argument("--root",type=Path)
    parser.add_argument("--hardware",type=Path)
    parser.add_argument("--cameras",type=Path)
    parser.add_argument("--read-profile", choices=("teleop", "bam"), help="実機SDKの読取プロファイル")
    parser.add_argument("--position-first", action=argparse.BooleanOptionalAction,
                        help="実機で位置優先IKを使う（既定で有効）")
    parser.add_argument("--ik-hz", type=int, choices=(20, POSITION_FIRST_HZ),
                        help=f"実機の位置優先IKの更新周波数（既定 {POSITION_FIRST_HZ} Hz）")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--record", type=Path, help="収録用YAML")
    modes.add_argument("--inference", type=Path, help="ACTまたはDiffusion Policyの推論用YAML")
    parser.add_argument("--input-config", type=Path, help="収録入力の設定YAML")
    parser.add_argument("--backend", choices=("hardware", "mujoco"), default="hardware")
    args = parser.parse_args()
    if args.input_config and not args.record:
        parser.error("--input-configには--recordが必要です")
    if args.record or args.inference:
        if args.hardware or args.cameras or args.root or args.position_first is not None or args.ik_hz or args.read_profile or args.config:
            parser.error("--recordまたは--inferenceでは設定をYAMLにまとめて指定してください")
        if args.record:
            try:
                recording = recording_config(args.record, args.input_config, backend=args.backend)
            except (ValueError, OSError, yaml.YAMLError) as exc:
                parser.error(str(exc))
            run(**recording)
        else:
            from act_viewer import run_inference
            try:
                run_inference(args.inference, backend=args.backend)
            except (ValueError, OSError, yaml.YAMLError) as exc:
                parser.exit(2, f"推論を起動できません: {exc}\n")
        sys.exit(0)
    args.config = args.config or {}
    args.root = args.root or ROOT/"data"/datetime.now().strftime("quest-gui-%Y%m%d-%H%M%S")
    if args.ik_hz is not None and args.position_first is False:
        parser.error("--ik-hz には実機の位置優先IKが必要です")
    if not args.hardware or not args.cameras:
        parser.error("実機収録には--hardwareと--camerasが必要です")
    run(args.config,args.root,args.hardware,args.cameras,args.read_profile,
        position_first=args.position_first is not False, ik_hz=args.ik_hz or POSITION_FIRST_HZ,
        backend=args.backend)
