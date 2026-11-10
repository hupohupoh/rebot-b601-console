# reBot Teaching Console Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement task-by-task.

**Goal:** Deliver a Chinese teaching console and test it on the Nano over SSH without changing existing robotics environments.

**Architecture:** Loopback Python HTTP server serves a static browser console. A state machine supervises control, camera capture and recording. Real control uses a separate SDK worker; recorded data is validated and exported through installed LeRobot APIs.

**Tech Stack:** Python 3.12 stdlib, HTML/CSS/JavaScript, optional existing OpenCV/LeRobot, unittest.

## Task 1 — Storage and export

- [ ] Write failing tests in tests/test_storage.py and tests/test_exporter.py for finite 7-vector validation, atomic episode finishing, review, future labels, image/time checks, split lineage isolation and mock-only export location.
- [ ] Run `python -m unittest discover -s tests -p "test_storage.py" -v`; confirm missing-module failure, then implement rebot_console/storage.py and exporter.py.
- [ ] Run those tests and on Nano exercise real LeRobot export/load with clearly marked synthetic data.

Storage contract: EpisodeStore(root), start(task,provenance)->id, append(id,frame,images), finish(id,success=None), review(id,success,note=''), list(), get(id), read_frames(id). Frame contains timestamp,state,action,gripper_target,feedback_valid,mode,camera_timestamps; image byte payloads are stored with the frame and returned as relative image paths.

Exporter contract: validate_episode(store,id)->report with valid/errors/warnings/frame_count; plan_split(store,ids,val_fraction=0.2)->train/validation IDs grouped by source_demo_id; export_dataset(store,ids,output_root,repo_id,split='train',allow_simulation=False)->summary. No imports of heavy libraries until export executes.

## Task 2 — Browser console

- [ ] Implement static/index.html, styles.css, app.js around the design and API contract.
- [ ] Ensure all actions use POST /api/command with JSON {action,...payload} and header X-Rebot-Token from meta[name=rebot-token]. Poll GET /api/status; list GET /api/episodes. Cameras use /api/camera/front and /api/camera/wrist.
- [ ] Support commands connect(mode), disconnect, teach, hold, gripper(value), record_start(task), record_stop, review(id,success,note), replay(id), export(ids,split), mock_pose(joints), demo, configure(config).
- [ ] Browser test actual flows; no decorative fake state.

Status contract: {mode:'mock'|'hardware',connected,state:'disconnected'|'hold'|'teaching'|'replaying'|'fault',recording:null|{id,frames,elapsed},joints:[7],gripper_target,feedback_valid,cameras:{front:{connected,simulated},wrist:{...}},episodes_count,notices:[],hardware:{ready,missing:[]},last_error,export_result,control_hz,record_fps,task}. API response {ok:true,status:...} or {ok:false,error:string}.

## Task 3 — Control, camera and API

- [ ] Write and run failing tests for state transitions, no auto enable, stop-recording preserves mode, replay bounds, heartbeat hold, real preflight and HTTP token validation.
- [ ] Implement mock controller, SDK subprocess protocol, camera hub, app state and server command dispatcher.
- [ ] Use periodic worker for snapshots and recording; serialize commands and keep CAN ownership inside SDK worker.
- [ ] Validate tests with `python -m unittest discover -s tests -v`.

## Task 4 — Deployment and evidence

- [ ] Produce user README, Chinese operator guide, sources/provenance and exact SSH start scripts.
- [ ] Transfer only this application to /home/isaac/rebot_console, use existing venv, bind loopback, create SSH local port forward.
- [ ] Run remote tests and simulate record/review/replay/export/load; mark artifacts simulation.
- [ ] Review source for incomplete safety gates, verify UI with browser, fix findings, save screenshots and test report. Keep startup manual or explicitly launched helper; no autostart motor movement.
