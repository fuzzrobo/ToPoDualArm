"""旧MuJoCoデモと同じ平板パッドと基部の箱を、表示メッシュと慣性を保って組み立てる。"""
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


GRASP_FRICTION = "1 .005 .0001"


def xml_vector(values):
    return " ".join(format(float(value), ".17g") for value in values)


def mesh_vertices(model, geom_id):
    mesh_id = model.geom_dataid[geom_id]
    start, count = model.mesh_vertadr[mesh_id], model.mesh_vertnum[mesh_id]
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, model.geom_quat[geom_id])
    vertices = model.mesh_vert[start:start + count].astype(float)
    return np.einsum("ij,kj->ik", vertices, matrix.reshape(3, 3)) + model.geom_pos[geom_id]


def add_hand_pads(xml, reference, urdf):
    xml.find("compiler").set("inertiafromgeom", "auto")
    for side in ("L", "R"):
        for part in ("gripper_base", "finger_left", "finger_right"):
            name = f"{side}_{part}"
            body = xml.find(f".//body[@name='{name}']")
            body_id = reference.body(name).id
            collision_ids = [i for i in range(reference.ngeom) if reference.geom_bodyid[i] == body_id
                             and reference.geom_group[i] == 3]
            inertial = body.find("inertial")
            if inertial is not None:
                body.remove(inertial)
            ET.SubElement(body, "inertial", mass=str(reference.body_mass[body_id]),
                          pos=xml_vector(reference.body_ipos[body_id]),
                          quat=xml_vector(reference.body_iquat[body_id]),
                          diaginertia=xml_vector(reference.body_inertia[body_id]))
            if part == "gripper_base":
                vertices = np.concatenate([mesh_vertices(reference, i) for i in collision_ids])
                lo, hi = vertices.min(axis=0), vertices.max(axis=0)
                center, quat, size = (lo + hi) / 2, (1, 0, 0, 0), (hi - lo) / 2
            else:
                pad = urdf.find(f"./link[@name='{name}']/collision[@name='{name}_pad']")
                origin = pad.find("origin")
                center = np.fromstring(origin.get("xyz"), sep=" ")
                rpy = np.fromstring(origin.get("rpy"), sep=" ")
                quat = Rotation.from_euler("xyz", rpy).as_quat(scalar_first=True)
                size = np.fromstring(pad.find("geometry/box").get("size"), sep=" ") / 2
            for geom in body.findall("geom[@group='3']"):
                body.remove(geom)
            ET.SubElement(body, "geom", name=f"{name}_simple_collision", type="box",
                          pos=xml_vector(center), quat=xml_vector(quat), size=xml_vector(size),
                          group="3", density="0", contype="1", conaffinity="1",
                          rgba=".4 .6 .8 0", priority="1", friction=GRASP_FRICTION,
                          condim="4", solref=".003 1", solimp=".99 .999 .001")
