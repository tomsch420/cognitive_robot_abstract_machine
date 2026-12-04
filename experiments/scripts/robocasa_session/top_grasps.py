"""
Probe helper: replace an object's grasps by grasps from above.
"""

import numpy as np

from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from krrood_spatial_math.spatial_types import (
    Point3Dimensional,
    Pose3Dimensional,
    RotationMatrix,
    Vector3Dimensional,
)


def use_top_grasps(graspable, finger_axis_count=4, depth_below_top=0.03):
    body = graspable.root
    box = body.collision.bounding_box_collection_in_frame(
        reference_frame=body
    ).bounding_box()
    center_z = (box.z_interval.lower + box.z_interval.upper) / 2
    position = Point3Dimensional(
        (box.x_interval.lower + box.x_interval.upper) / 2,
        (box.y_interval.lower + box.y_interval.upper) / 2,
        max(center_z, box.z_interval.upper - depth_below_top),
        reference_frame=body,
    )
    grasps = [
        GraspCandidate(
            graspable=graspable,
            grasp_pose=Pose3Dimensional(
                position=position,
                orientation=RotationMatrix.from_vectors(
                    x=Vector3Dimensional.NEGATIVE_Z(),
                    y=Vector3Dimensional(np.cos(angle), np.sin(angle), 0.0),
                ).quaternion,
                reference_frame=body,
            ),
        )
        for angle in np.linspace(0, np.pi, finger_axis_count, endpoint=False)
    ]
    graspable.grasp_candidates = lambda: grasps
    return grasps
