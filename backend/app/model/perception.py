from pymongo import ASCENDING, IndexModel

PERCEPTION_COLLECTIONS: dict[str, dict] = {
    "world_reference": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "zone_id", "stamp", "T_world_base", "world_pose"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "zone_id": {"bsonType": "string", "maxLength": 64},
                    "stamp": {"bsonType": ["int", "long"]},
                    "T_world_base": {"bsonType": "object"},
                    "world_pose": {"bsonType": "object"},
                    "rosbag_uri": {"bsonType": ["string", "null"]},
                    "bag_time_ns": {"bsonType": ["int", "long", "null"]},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING), ("zone_id", ASCENDING), ("stamp", ASCENDING)], unique=True),
        ],
    },
    "capture": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["capture_id", "session_id", "zone_id", "pose_valid", "stamp"],
                "properties": {
                    "capture_id": {"bsonType": "string", "maxLength": 64},
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "zone_id": {"bsonType": "string", "maxLength": 64},
                    "image_file_id": {"bsonType": ["objectId", "null"]},
                    "depth_file_id": {"bsonType": ["objectId", "null"]},
                    "joint_state": {"bsonType": ["array", "null"], "items": {"bsonType": ["double", "int"]}},
                    "T_base_cam": {"bsonType": ["object", "null"]},
                    "pose_valid": {"bsonType": "bool"},
                    "rosbag_uri": {"bsonType": ["string", "null"]},
                    "bag_time_ns": {"bsonType": ["int", "long", "null"]},
                    "stamp": {"bsonType": ["int", "long"]},
                },
            }
        },
        "indexes": [
            IndexModel([("capture_id", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING), ("stamp", ASCENDING)]),
        ],
    },
    "detection": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["detection_id", "capture_id", "confidence"],
                "properties": {
                    "detection_id": {"bsonType": "string", "maxLength": 64},
                    "capture_id": {"bsonType": "string", "maxLength": 64},
                    "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "model_versions": {"bsonType": ["object", "null"]},
                    "bbox": {"bsonType": ["array", "null"], "items": {"bsonType": ["double", "int"]}},
                    "class": {"bsonType": ["string", "null"]},
                    "confidence": {"bsonType": ["double", "int"], "minimum": 0, "maximum": 1},
                    "ripeness": {"bsonType": ["double", "int", "string", "bool", "null"]},
                    "cut_uv_A": {"bsonType": ["array", "null"], "items": {"bsonType": ["double", "int"]}},
                    "cut_uv_B": {"bsonType": ["array", "null"], "items": {"bsonType": ["double", "int"]}},
                    "stem_valid": {"bsonType": ["bool", "null"]},
                    "mask_file_id": {"bsonType": ["objectId", "null"]},
                    "reject_reason": {"bsonType": ["string", "null"]},
                },
            }
        },
        "indexes": [
            IndexModel([("detection_id", ASCENDING)], unique=True),
            IndexModel([("capture_id", ASCENDING)]),
            IndexModel([("session_id", ASCENDING)]),
        ],
    },
    "strawberry": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["berry_id", "session_id", "zone_id", "status"],
                "properties": {
                    "berry_id": {"bsonType": "string", "maxLength": 64},
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "zone_id": {"bsonType": "string", "maxLength": 64},
                    "detection_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "capture_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "n_frames": {"bsonType": ["int", "long", "null"], "minimum": 0},
                    "sigma_mm": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "xyz_cam": {"bsonType": ["array", "null"], "minItems": 3, "maxItems": 3, "items": {"bsonType": ["double", "int"]}},
                    "xyz_base": {"bsonType": ["array", "null"], "minItems": 3, "maxItems": 3, "items": {"bsonType": ["double", "int"]}},
                    "xyz_world": {"bsonType": ["array", "null"], "minItems": 3, "maxItems": 3, "items": {"bsonType": ["double", "int"]}},
                    "status": {"bsonType": "string"},
                },
            }
        },
        "indexes": [
            IndexModel([("berry_id", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING), ("zone_id", ASCENDING)]),
            IndexModel([("session_id", ASCENDING), ("detection_id", ASCENDING)]),
        ],
    },
    "stem_targets": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["berry_id", "attempt", "target_pose", "confidence", "stamp"],
                "properties": {
                    "berry_id": {"bsonType": "string", "maxLength": 64},
                    "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "attempt": {"bsonType": ["int", "long"], "minimum": 0, "maximum": 3},
                    "target_pose": {"bsonType": "object"},
                    "confidence": {"bsonType": ["double", "int"], "minimum": 0, "maximum": 1},
                    "stamp": {"bsonType": ["int", "long"]},
                },
            }
        },
        "indexes": [
            IndexModel([("berry_id", ASCENDING), ("attempt", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING)]),
        ],
    },
    "perception_fault": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["capture_id", "error_code", "retry_count", "result"],
                "properties": {
                    "capture_id": {"bsonType": "string", "maxLength": 64},
                    "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "error_code": {"bsonType": "string", "maxLength": 64},
                    "retry_count": {"bsonType": ["int", "long"], "minimum": 0},
                    "result": {"bsonType": "string"},
                },
            }
        },
        "indexes": [
            IndexModel([("capture_id", ASCENDING), ("error_code", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING)]),
        ],
    },
}
