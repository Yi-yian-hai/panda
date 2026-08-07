"""Schema-v2 additive metadata for Pilot single-target samples."""

from vision.workpiece_profile import profile_geometry_metadata, profile_identity_metadata
from .planning import plan_to_metadata
from .representation_geometry import representation_metadata


def build_pilot_metadata(plan,profile,geometry,pose_world,projection,artifact_paths):
    if profile.profile_role!="physical_product" or profile.workpiece_id!=plan.workpiece_id:
        raise ValueError("PILOT_PROFILE_INCOMPATIBLE")
    identity=profile_identity_metadata(profile)
    return {"schema_version":2,**plan_to_metadata(plan),**identity,
      "gazebo_model":profile.gazebo.model,
      "representation":representation_metadata(profile,geometry),
      "provenance":dict(profile.provenance),
      "nominal_geometry":profile_geometry_metadata(profile),
      "pose_world_gt":{"position":list(pose_world.position_world),"quaternion_xyzw":list(pose_world.quaternion_world),
                       "roll_rad":pose_world.roll_rad,"pitch_rad":pose_world.pitch_rad,"yaw_rad":pose_world.yaw_rad},
      "ground_truth_obb":{"class_id":profile.class_id,"corners_px":[list(p) for p in projection.obb_corners_pixel],
        "corners_normalized":[list(p) for p in projection.obb_corners_normalized],"center_px":list(projection.center_pixel),
        "long_side_px":projection.long_side_px,"short_side_px":projection.short_side_px,"angle_rad":projection.angle_rad,
        "projected_area_px":projection.projected_area_px},
      "artifacts":dict(artifact_paths)}
