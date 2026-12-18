from pymongo import ASCENDING, IndexModel

NAVIGATION_COLLECTIONS: dict[str, dict] = {
    "sim_sessions": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "world_file", "start_time", "status"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "world_file": {"bsonType": "string"},
                    "start_time": {"bsonType": ["date", "int", "long"]},
                    "init_duration_ms": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "status": {"bsonType": "string"},
                    "error_code": {"bsonType": ["string", "null"]},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING)], unique=True),
        ],
    },
    # 세션 등록(sim_sessions)에 실패하고 기록만 남은 세션에도 메모를 달 수 있게 따로 둔다
    "session_memos": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "memo", "updated_at"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "memo": {"bsonType": "string", "maxLength": 200},
                    "updated_at": {"bsonType": "date"},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING)], unique=True),
        ],
    },
    "nav_logs": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "timestamp", "robot_x", "robot_y", "yaw", "linear_vel", "nav_state_code"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "robot_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "timestamp": {"bsonType": ["int", "long", "date"]},
                    "robot_x": {"bsonType": ["double", "int"]},
                    "robot_y": {"bsonType": ["double", "int"]},
                    "yaw": {"bsonType": ["double", "int"]},
                    "linear_vel": {"bsonType": ["double", "int"]},
                    "cte_m": {"bsonType": ["double", "int", "null"]},
                    "nav_state_code": {"bsonType": "string"},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING), ("timestamp", ASCENDING)]),
            IndexModel([("session_id", ASCENDING), ("robot_id", ASCENDING), ("timestamp", ASCENDING)]),
        ],
    },
    "zone_events": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "zone_id", "enter_time"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "zone_id": {"bsonType": "string", "maxLength": 64},
                    "enter_time": {"bsonType": ["int", "long", "date"]},
                    "exit_time": {"bsonType": ["int", "long", "date", "null"]},
                    "frame_count": {"bsonType": ["int", "long", "null"], "minimum": 0},
                    "dropped_frames": {"bsonType": ["int", "long", "null"], "minimum": 0},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING), ("zone_id", ASCENDING), ("enter_time", ASCENDING)], unique=True),
        ],
    },
    "detection_events": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "zone_id", "timestamp", "detected"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "zone_id": {"bsonType": "string", "maxLength": 64},
                    "timestamp": {"bsonType": ["int", "long", "date"]},
                    "detected": {"bsonType": "bool"},
                    "is_ripe": {"bsonType": ["bool", "null"]},
                    "in_robot_workspace": {"bsonType": ["bool", "null"]},
                    "confidence": {"bsonType": ["double", "int", "null"], "minimum": 0, "maximum": 1},
                    "bbox_xywh": {
                        "bsonType": ["array", "null"],
                        "minItems": 4,
                        "maxItems": 4,
                        "items": {"bsonType": ["double", "int"]},
                    },
                    "k_of_n_passed": {"bsonType": ["bool", "null"]},
                    "inference_ms": {"bsonType": ["double", "int", "null"], "minimum": 0},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING), ("timestamp", ASCENDING)]),
        ],
    },
    "stop_pose_logs": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "zone_id", "timestamp", "stop_x", "stop_y", "stop_yaw", "is_reachable", "status"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "zone_id": {"bsonType": "string", "maxLength": 64},
                    "timestamp": {"bsonType": ["int", "long", "date"]},
                    "stop_x": {"bsonType": ["double", "int"]},
                    "stop_y": {"bsonType": ["double", "int"]},
                    "stop_yaw": {"bsonType": ["double", "int"]},
                    "target_depth_m": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "stop_error_mm": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "is_reachable": {"bsonType": "bool"},
                    "status": {"bsonType": "string"},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING), ("timestamp", ASCENDING)]),
        ],
    },
    "arm_logs": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["session_id", "timestamp", "joint_positions"],
                "properties": {
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "robot_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "timestamp": {"bsonType": ["int", "long", "date"]},
                    "joint_names": {
                        "bsonType": ["array", "null"],
                        "items": {"bsonType": "string"},
                    },
                    "joint_positions": {
                        "bsonType": "array",
                        "minItems": 6,
                        "maxItems": 8,
                        "items": {"bsonType": ["double", "int"]},
                    },
                    "joint_velocities": {
                        "bsonType": ["array", "null"],
                        "items": {"bsonType": ["double", "int"]},
                    },
                    "gripper_rad": {"bsonType": ["double", "int", "null"]},
                    "zone_id": {"bsonType": ["string", "null"], "maxLength": 64},
                },
            }
        },
        "indexes": [
            IndexModel([("session_id", ASCENDING), ("timestamp", ASCENDING)]),
        ],
    },
}
