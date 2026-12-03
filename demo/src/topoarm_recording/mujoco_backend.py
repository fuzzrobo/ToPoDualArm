"""収録・推論GUIへMuJoCoの関節状態とカメラ画像を渡す。"""
from pathlib import Path
import runpy
import time
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from topoarm_sdk import OfflineLimiter, load_config
from topoarm_sdk._session import PositionSession
import yaml

from topoarm_recording import ROOT
from topoarm_recording.hand_collision import GRASP_FRICTION, add_hand_pads


RECORD_HZ = 20
CAMERA_HZ = 20
MODEL_DIR = ROOT.parent / "models/300mm/mujoco"
# 実機の箱詰め収録で、右の把持と左の解放をしたときの手先座標を基準にする。
BOX_CENTER_XY = (.31, -.23)
BOX_RANDOM_XY = (.03, .035)
GOAL_CENTER_XY = (.31, .24)
TABLE_HALF_HEIGHT = .02
BOX_HALF_SIZE = .025
WRIST_MOUNT = Rotation.from_euler("y", 90, degrees=True)
OPTICAL_TO_MUJOCO = Rotation.from_euler("x", 180, degrees=True)


def add_cameras(xml, sides):
    mounts = yaml.safe_load((MODEL_DIR / "cameras.yaml").read_text())
    for side in sides:
        mount = mounts[side]
        body = xml.find(f".//body[@name='{mount['parent']}']")
        if body is None:
            raise ValueError(f"{side}カメラにはパンチルト付きの機体設定が必要です")
        if side == "front":
            position, quat, fovy = mount["position_m"], mount["quat_wxyz"], mount["fovy_deg"]
        else:
            lens = yaml.safe_load((MODEL_DIR / mount["lens_file"]).read_text())
            wrist = lens["wrist"][side]
            prefix = side[0].upper()
            pivots = [np.fromstring(body.find(f"./body[@name='{prefix}_finger_{finger}']").get("pos"), sep=" ")
                      for finger in ("left", "right")]
            optical = Rotation.from_quat(wrist["mount"]["q_xyzw"]).inv()
            correction = wrist.get("correction", {})
            # 旧デモと同じ指ピボット基準の取付姿勢を使う。投影はピンホール近似。
            origin = np.mean(pivots, axis=0)
            position = origin + WRIST_MOUNT.apply(
                np.asarray(lens["camera_link_m"]) - lens["finger_pivot_midpoint_m"]
                + wrist["mount"]["t"] + optical.apply(correction.get("xyz_m", (0, 0, 0))))
            rotation = WRIST_MOUNT * optical * Rotation.from_euler(
                "xyz", correction.get("rpy_deg", (0, 0, 0)), degrees=True) * OPTICAL_TO_MUJOCO
            quat = rotation.as_quat()[[3, 0, 1, 2]]
            fovy = np.degrees(lens["resolution"][1] / wrist["f"])
        ET.SubElement(body, "camera", name=side, pos=" ".join(map(str, position)),
                      quat=" ".join(map(str, quat)), fovy=str(fovy))


class MujocoBackend(PositionSession):
    def __init__(self, path):
        self.hardware = Path(path).resolve()
        self.cfg = load_config(str(self.hardware))
        self.modules = ("pan_tilt",) if self.cfg.options.robot_model_fragment else ()
        self.last_states = ()
        self.physics_hz = RECORD_HZ
        self.model = self.data = self.renderer = None
        self._frames = ({}, {}, {})
        self._rate = None
        self.sides = ()
        self.limiter = OfflineLimiter(self.cfg)
        self.rng = np.random.default_rng()
        super().__init__([joint.name for joint in self.cfg.joints], "follower", .25)

    def camera_views(self, sides):
        self.sides = tuple(sides)
        if "front" in self.sides and not self.modules:
            raise ValueError("frontカメラには modules: [pan_tilt] が必要です")

    def _scene(self, xml, reference):
        xml.find("option").attrib.update(cone="elliptic", impratio="10")
        plane = xml.find("./worldbody/geom[@name='floor']")
        floor = self.cfg.options.floor_z_m
        plane.set("pos", f"0 0 {floor}")
        world = xml.find("worldbody")
        ET.SubElement(world, "geom", name="table", type="box", pos=f".50 0 {floor}",
                      size=f".35 .48 {TABLE_HALF_HEIGHT}", rgba=".55 .48 .38 1")
        table_top = floor + TABLE_HALF_HEIGHT
        goal_x, goal_y = GOAL_CENTER_XY
        ET.SubElement(world, "geom", name="task_goal", type="box",
                      pos=f"{goal_x} {goal_y} {table_top + .0005}",
                      size=".045 .045 .0005", rgba=".1 .78 .2 1", contype="0", conaffinity="0")
        box_x, box_y = BOX_CENTER_XY
        box = ET.SubElement(world, "body", name="task_box",
                            pos=f"{box_x} {box_y} {table_top + BOX_HALF_SIZE + .001}")
        ET.SubElement(box, "freejoint", name="task_box_free")
        ET.SubElement(box, "inertial", pos="0 0 0", mass=".08", diaginertia=".0000333 .0000333 .0000333")
        ET.SubElement(box, "geom", name="task_box_geom", type="box",
                      size=" ".join([str(BOX_HALF_SIZE)] * 3), rgba=".19 .25 .45 1",
                      friction=GRASP_FRICTION)
        for body in xml.findall(".//body"):
            if body is not box:
                body.set("gravcomp", "1")
        for actuator in xml.findall("./actuator/position"):
            if actuator.get("joint") in ("L_gripper_joint", "R_gripper_joint"):
                actuator.attrib.update(kp="10", kv="1.2", forcerange="-.6 .6")
            else:
                actuator.attrib.update(kp="45", kv="3")
        add_hand_pads(xml, reference, ET.fromstring(self.cfg.options.robot_urdf()))
        add_cameras(xml, self.sides)

    def _connect(self):
        load_model = runpy.run_path(str(MODEL_DIR / "load_model.py"))["load_model"]
        reference = load_model(self.modules)
        self.model = load_model(self.modules, configure=lambda xml: self._scene(xml, reference))
        self.data = mujoco.MjData(self.model)
        self.qpos = [self.model.joint(name).qposadr[0] for name in self.joints]
        self.robot_dofs = [self.model.joint(name).dofadr[0]
                           for name in (*self.joints, "L_gripper_mimic", "R_gripper_mimic")]
        self.actuators = [self.model.actuator(name).id for name in self.joints]
        neutral = (0., 1., -.45, .35, .65, 1.05, 0.)
        limits = {joint.name: (joint.min, joint.max) for joint in self.cfg.joints}
        home = {name: 0. for name in self.joints}
        if "neck_tilt_joint" in home:
            home["neck_tilt_joint"] = -np.pi / 4
        for prefix, sign in (("L", -1), ("R", 1)):
            for index, angle in enumerate(neutral, 1):
                home[f"{prefix}_joint{index}"] = sign * angle
        self.home = {name: float(np.clip(home[name], *limits[name])) for name in self.joints}
        self.reset_pose()
        self.renderer = mujoco.Renderer(self.model, height=240, width=320)
        self.visual = mujoco.MjvOption()
        self.visual.geomgroup[3] = 0
        self._next_camera = 0.
        self._step_count = 0.

    def reset_pose(self):
        """箱をその場に保ち、ロボットだけを起動時の姿勢に戻す。"""
        positions = list(self.home.values())
        self.data.qpos[self.qpos] = positions
        self.data.ctrl[self.actuators] = positions
        for side in ("L", "R"):
            self.data.joint(f"{side}_gripper_mimic").qpos[:] = -self.home[f"{side}_gripper_joint"]
        self.data.qvel[self.robot_dofs] = 0.
        self.data.qacc_warmstart[self.robot_dofs] = 0.
        self.limiter.reset()
        mujoco.mj_forward(self.model, self.data)
        return self.home.copy()

    def reset_box(self):
        """現在の腕の位置を保ったまま、箱を机上へ置き直す。"""
        self._connected()
        joint = self.data.joint("task_box_free")
        box_geom = self.model.geom("task_box_geom").id
        previous = joint.qpos.copy()
        height = self.model.qpos0[self.model.joint("task_box_free").qposadr[0] + 2]
        extent = np.asarray(BOX_RANDOM_XY)
        for _ in range(40):
            x, y = BOX_CENTER_XY + self.rng.uniform(-extent, extent)
            yaw = self.rng.uniform(-np.pi, np.pi)
            joint.qpos[:] = (x, y, height, np.cos(yaw / 2), 0., 0., np.sin(yaw / 2))
            mujoco.mj_forward(self.model, self.data)
            if any(contact.dist < 0 and box_geom in (contact.geom1, contact.geom2) for contact in self.data.contact):
                continue
            joint.qvel[:] = 0.
            dof = self.model.joint("task_box_free").dofadr[0]
            self.data.qacc_warmstart[dof:dof + 6] = 0.
            return x, y, float(np.degrees(yaw))
        joint.qpos[:] = previous
        mujoco.mj_forward(self.model, self.data)
        raise RuntimeError("箱を置ける空きがありません")

    def update(self):
        """制御スレッドで物理を進め、同じ時刻の全視点をまとめて公開する。"""
        self._step_count += 1 / (self.physics_hz * self.model.opt.timestep)
        steps = int(self._step_count)
        if steps:
            mujoco.mj_step(self.model, self.data, nstep=steps)
            self._step_count -= steps
        now = time.monotonic()
        if self.physics_hz > CAMERA_HZ and now < self._next_camera:
            return
        # 最終サブステップ後の関節角を使って描画用の姿勢も更新する。
        mujoco.mj_forward(self.model, self.data)
        frames = {}
        for side in self.sides:
            self.renderer.update_scene(self.data, camera=side, scene_option=self.visual)
            self.renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            frames[side] = self.renderer.render()
        stamps = dict.fromkeys(frames, now)
        previous = next(iter(self._frames[1].values()), None)
        if previous is not None:
            self._rate = 1 / (now - previous)
        self._frames = (frames, stamps, dict.fromkeys(frames, True))
        self._next_camera = max(now, self._next_camera + 1 / CAMERA_HZ)

    def latest_per_camera(self, *, max_skew=None):
        return self._frames

    def frame_rates(self):
        return dict.fromkeys(self.sides, self._rate)

    def diagnostics(self):
        return {}

    def preview(self):
        return self._frames[0]

    def _read(self):
        return dict(zip(self.joints, self.data.qpos[self.qpos], strict=True)), time.monotonic_ns()

    def _command(self, targets):
        measured = self.data.qpos[self.qpos]
        applied = self.limiter.prepare(measured, list(targets.values()))
        self.data.ctrl[self.actuators] = applied
        self.limiter.commit()
        return dict(zip(self.joints, applied, strict=True))

    @property
    def floor_result(self):
        if self.cfg.options.floor_enabled:
            return self.limiter.floor_result()

    def _enable(self):
        pass

    def _disable(self):
        pass

    def _close(self):
        if self.renderer is not None:
            self.renderer.close()
        self.model = self.data = self.renderer = None
        self._frames = ({}, {}, {})
        self._rate = None
