from pymongo import ASCENDING, IndexModel

HARVEST_COLLECTIONS: dict[str, dict] = {
    "processed_events": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": [
                    "event_id", "schema_version", "event_type", "session_id", "source_id",
                    "source_seq", "event_stamp_ns", "simulated_time", "payload_hash",
                    "payload", "received_at", "processed_at",
                ],
                "properties": {
                    "event_id": {"bsonType": "string", "maxLength": 64},
                    "schema_version": {"enum": [1]},
                    "event_type": {"bsonType": "string", "maxLength": 64},
                    "session_id": {"bsonType": "string", "maxLength": 64},
                    "source_id": {"bsonType": "string", "maxLength": 128},
                    "source_seq": {"bsonType": ["int", "long"], "minimum": 0},
                    "event_stamp_ns": {"bsonType": ["int", "long"]},
                    "simulated_time": {"bsonType": "bool"},
                    "task_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "mission_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "payload_hash": {"bsonType": "string", "minLength": 64, "maxLength": 64},
                    "payload": {"bsonType": "object"},
                    "received_at": {"bsonType": "date"},
                    "processed_at": {"bsonType": "date"},
                },
            }
        },
        "indexes": [
            IndexModel([("event_id", ASCENDING)], unique=True),
            IndexModel([("source_id", ASCENDING), ("source_seq", ASCENDING)], unique=True),
        ],
    },
    "robots": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": [
                    "robot_id", "state", "stopped", "motion_locked",
                    "arm_clear", "healthy", "comm_ok", "state_version", "updated_at",
                ],
                "properties": {
                    "robot_id": {"bsonType": "string", "maxLength": 64},
                    "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "robot_type": {"bsonType": ["string", "null"]},
                    "formation_position": {"enum": ["FRONT", "REAR", None]},
                    "assigned_slot": {"enum": ["front", "back", None]},
                    "state": {
                        "enum": [
                            "READY", "FOLLOW", "LOADING", "FULL", "GO_STATION",
                            "WAIT_STATION", "DOCK", "TRANSFER", "UNDOCK", "RETURN", "ERROR",
                        ]
                    },
                    "pose": {"bsonType": ["object", "null"]},
                    "twist": {"bsonType": ["object", "null"]},
                    "stopped": {"bsonType": "bool"},
                    "motion_locked": {"bsonType": "bool"},
                    "lock_owner": {"bsonType": ["string", "null"]},
                    "arm_clear": {"bsonType": "bool"},
                    "healthy": {"bsonType": "bool"},
                    "comm_ok": {"bsonType": "bool"},
                    "active_crate_id": {"bsonType": ["string", "null"]},
                    "state_version": {"bsonType": ["int", "long"], "minimum": -1},
                    "updated_at": {"bsonType": "date"},
                },
            }
        },
        "indexes": [
            IndexModel([("robot_id", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING), ("robot_id", ASCENDING)]),
        ],
    },
    "crates": {
        "validator": {
            "$and": [
                {
                    "$jsonSchema": {
                        "bsonType": "object",
                        "required": [
                            "crate_id", "status", "capacity", "loaded_count", "damaged_count",
                            "reserved_count", "quarantined_count", "remaining_slots",
                            "is_locked", "state_version",
                        ],
                        "properties": {
                            "crate_id": {"bsonType": "string", "maxLength": 64},
                            "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                            "robot_id": {"bsonType": ["string", "null"]},
                            "status": {"enum": ["EMPTY", "ACTIVE", "FULL", "AT_STATION", "QUARANTINED"]},
                            "capacity": {"bsonType": "int", "minimum": 1, "maximum": 65535},
                            "loaded_count": {"bsonType": "int", "minimum": 0},
                            "damaged_count": {"bsonType": "int", "minimum": 0},
                            "reserved_count": {"bsonType": "int", "minimum": 0},
                            "quarantined_count": {"bsonType": "int", "minimum": 0},
                            "remaining_slots": {"bsonType": "int", "minimum": 0},
                            "is_locked": {"bsonType": "bool"},
                            "state_version": {"bsonType": ["int", "long"], "minimum": -1},
                        },
                    }
                },
                {"$expr": {"$lte": ["$damaged_count", "$loaded_count"]}},
                {
                    "$expr": {
                        "$eq": [
                            {"$add": ["$loaded_count", "$reserved_count", "$quarantined_count", "$remaining_slots"]},
                            "$capacity",
                        ]
                    }
                },
            ]
        },
        "indexes": [
            IndexModel([("crate_id", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING), ("status", ASCENDING)]),
            IndexModel(
                [("robot_id", ASCENDING)],
                unique=True,
                partialFilterExpression={"robot_id": {"$type": "string"}},
            ),
        ],
    },
    "work_items": {
        "validator": {
            "$and": [
                {
                    "$jsonSchema": {
                        "bsonType": "object",
                        "required": [
                            "work_id", "work_type", "session_id", "status",
                            "attempt_count", "state_version", "updated_at",
                        ],
                        "properties": {
                            "work_id": {"bsonType": "string", "maxLength": 64},
                            "work_type": {"enum": ["PLACE", "EXCHANGE"]},
                            "session_id": {"bsonType": "string"},
                            "robot_id": {"bsonType": ["string", "null"]},
                            "status": {"enum": ["PENDING", "IN_PROGRESS", "WAITING", "RETRYING", "SUCCESS", "FAILED", "CANCELLED"]},
                            "success": {"bsonType": ["bool", "null"]},
                            "current_stage": {"bsonType": ["string", "null"]},
                            "progress_ratio": {"bsonType": ["double", "int", "null"], "minimum": 0, "maximum": 1},
                            "attempt_count": {"bsonType": "int", "minimum": 0},
                            "error_code": {"bsonType": ["string", "null"]},
                            "state_version": {"bsonType": ["int", "long"], "minimum": -1},
                            "updated_at": {"bsonType": "date"},
                        },
                    }
                },
                {
                    "$or": [
                        {"status": "SUCCESS", "success": True},
                        {"status": "FAILED", "success": False},
                        {"status": {"$in": ["PENDING", "IN_PROGRESS", "WAITING", "RETRYING", "CANCELLED"]}, "success": None},
                    ]
                },
            ]
        },
        "indexes": [
            IndexModel([("work_id", ASCENDING)], unique=True),
        ],
    },
    "harvest_logs": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": [
                    "session_id", "berry_id", "reapproach_count",
                    "shake_retry_count", "recompute_count", "quality_status",
                ],
                "properties": {
                    "session_id": {"bsonType": "string"},
                    "berry_id": {"bsonType": "string", "maxLength": 64},
                    "zone_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "ripeness": {"bsonType": ["double", "int", "null"], "minimum": 0, "maximum": 1},
                    "confidence": {"bsonType": ["double", "int", "null"], "minimum": 0, "maximum": 1},
                    "bbox": {
                        "bsonType": ["array", "null"],
                        "minItems": 4,
                        "maxItems": 4,
                        "items": {"bsonType": ["double", "int"]},
                    },
                    "target_image_ref": {"bsonType": ["objectId", "null"]},
                    "stem_pose_cam": {"bsonType": ["object", "null"]},
                    "stem_pose_base": {"bsonType": ["object", "null"]},
                    "planned_joints": {
                        "bsonType": ["array", "null"],
                        "minItems": 6,
                        "maxItems": 6,
                        "items": {"bsonType": ["double", "int"]},
                    },
                    "bbox_offset_px": {
                        "bsonType": ["array", "null"],
                        "minItems": 2,
                        "maxItems": 2,
                        "items": {"bsonType": ["double", "int"]},
                    },
                    "reapproach_count": {"bsonType": "int", "minimum": 0},
                    "shake_retry_count": {"bsonType": "int", "minimum": 0},
                    "recompute_count": {"bsonType": "int", "minimum": 0, "maximum": 3},
                    "status": {"enum": ["SUCCESS", "FAIL", None]},
                    "fail_reason": {"bsonType": ["string", "null"]},
                    "cycle_time_sec": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "cut_success": {"bsonType": ["bool", "null"]},
                    "place_success": {"bsonType": ["bool", "null"]},
                    "quality_status": {"enum": ["OK", "DAMAGED", "UNKNOWN"]},
                    "damage_type": {"enum": ["BRUISE", "CRUSH", "CUT_MARK", "DROP", "NONE", "UNKNOWN", None]},
                    "damage_source": {"enum": ["GRIP", "CUT", "PLACE", "UNKNOWN", None]},
                    "grip_force_n": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "grip_force_valid": {"bsonType": ["bool", "null"]},
                    "damage_label_by": {"enum": ["SENSOR", "VISION", "HUMAN", None]},
                    "approach_mode": {"enum": ["wedge", "bottom_up", "straight", None]},
                    "cut_retry_count": {"bsonType": ["int", "null"], "minimum": 0},
                    "in_transit_dropped": {"bsonType": ["bool", "null"]},
                    "loader_slot": {"enum": ["front", "back", None]},
                    "place_surface_z_m": {"bsonType": ["double", "int", "null"]},
                    "bed_wall_y_m": {"bsonType": ["double", "int", "null"]},
                },
            }
        },
        "indexes": [
            IndexModel([("berry_id", ASCENDING)], unique=True),
        ],
    },
    "harvest_results": {
        "validator": {
            "$and": [
                {
                    "$jsonSchema": {
                        "bsonType": "object",
                        "required": [
                            "task_id", "event_id", "berry_id", "success", "status",
                            "quality_status", "arm_clear", "slot_state", "duration_sec", "completed_stamp_ns",
                        ],
                        "properties": {
                            "task_id": {"bsonType": "string"},
                            "event_id": {"bsonType": "string"},
                            "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                            "berry_id": {"bsonType": "string"},
                            "robot_id": {"bsonType": ["string", "null"]},
                            "crate_id": {"bsonType": ["string", "null"]},
                            "slot_index": {"bsonType": ["int", "null"], "minimum": 0},
                            "success": {"bsonType": "bool"},
                            "status": {"enum": ["SUCCESS", "FAILED", "CANCELLED"]},
                            "error_code": {"bsonType": ["string", "null"]},
                            "inside_crate": {"bsonType": ["bool", "null"]},
                            "quality_status": {"enum": ["OK", "DAMAGED", "UNKNOWN"]},
                            "damage_type": {"enum": ["BRUISE", "CRUSH", "CUT_MARK", "DROP", "NONE", "UNKNOWN", None]},
                            "damage_source": {"enum": ["GRIP", "CUT", "PLACE", "UNKNOWN", None]},
                            "drop_height_m": {"bsonType": ["double", "int", "null"], "minimum": 0},
                            "contact_force_n": {"bsonType": ["double", "int", "null"], "minimum": 0},
                            "grip_force_n": {"bsonType": ["double", "int", "null"], "minimum": 0},
                            "drop_height_valid": {"bsonType": "bool"},
                            "contact_force_valid": {"bsonType": "bool"},
                            "grip_force_valid": {"bsonType": "bool"},
                            "damage_label_by": {"enum": ["SENSOR", "VISION", "HUMAN", None]},
                            "post_place_image_ref": {"bsonType": ["objectId", "null"]},
                            "arm_clear": {"bsonType": "bool"},
                            "slot_state": {"enum": ["FREE", "OCCUPIED", "QUARANTINED", "NOT_RESERVED"]},
                            "duration_sec": {"bsonType": ["double", "int"], "minimum": 0},
                            "completed_stamp_ns": {"bsonType": ["int", "long"]},
                        },
                    }
                },
                {"$or": [{"success": True, "status": "SUCCESS"}, {"success": False, "status": {"$ne": "SUCCESS"}}]},
                {"$or": [{"success": False}, {"inside_crate": True, "arm_clear": True}]},
                {"$or": [{"slot_index": None}, {"slot_index": {"$exists": False}}, {"crate_id": {"$type": "string"}}]},
            ]
        },
        "indexes": [
            IndexModel([("task_id", ASCENDING)], unique=True),
            IndexModel([("event_id", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING), ("status", ASCENDING)]),
            IndexModel(
                [("berry_id", ASCENDING)],
                unique=True,
                partialFilterExpression={"inside_crate": True},
            ),
        ],
    },
    "crate_slots": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["crate_id", "slot_index", "slot_state", "quality_status", "updated_at"],
                "properties": {
                    "crate_id": {"bsonType": "string"},
                    "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "slot_index": {"bsonType": "int", "minimum": 0},
                    "slot_state": {"enum": ["FREE", "OCCUPIED", "QUARANTINED"]},
                    "task_id": {"bsonType": ["string", "null"]},
                    "berry_id": {"bsonType": ["string", "null"]},
                    "quality_status": {"enum": ["OK", "DAMAGED", "UNKNOWN"]},
                    "updated_at": {"bsonType": "date"},
                },
            }
        },
        "indexes": [
            IndexModel([("crate_id", ASCENDING), ("slot_index", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING), ("crate_id", ASCENDING)]),
        ],
    },
    "exchange_missions": {
        "validator": {
            "$and": [
                {
                    "$jsonSchema": {
                        "bsonType": "object",
                        "required": [
                            "mission_id", "event_id", "robot_id", "crate_id", "station_id",
                            "formation_position", "exit_direction", "success", "status",
                            "retry_count", "duration_sec", "travel_distance_m",
                            "final_transfer_phase", "completed_stamp_ns",
                        ],
                        "properties": {
                            "mission_id": {"bsonType": "string"},
                            "event_id": {"bsonType": "string"},
                            "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                            "robot_id": {"bsonType": "string"},
                            "crate_id": {"bsonType": "string"},
                            "new_crate_id": {"bsonType": ["string", "null"]},
                            "station_id": {"bsonType": "string"},
                            "formation_position": {"enum": ["FRONT", "REAR"]},
                            "departed_slot": {"enum": ["front", "back", None]},
                            "assigned_slot": {"enum": ["front", "back", None]},
                            "exit_direction": {"enum": [-1, 1]},
                            "success": {"bsonType": "bool"},
                            "status": {"enum": ["SUCCESS", "FAILED", "CANCELLED"]},
                            "error_code": {"bsonType": ["string", "null"]},
                            "retry_count": {"bsonType": "int", "minimum": 0, "maximum": 3},
                            "duration_sec": {"bsonType": ["double", "int"], "minimum": 0},
                            "travel_distance_m": {"bsonType": ["double", "int"], "minimum": 0},
                            "docking_error_x_m": {"bsonType": ["double", "int", "null"]},
                            "docking_error_y_m": {"bsonType": ["double", "int", "null"]},
                            "docking_error_yaw_rad": {"bsonType": ["double", "int", "null"]},
                            "final_transfer_phase": {
                                "enum": ["IDLE", "UNLOADING", "FULL_RECEIVED", "LOADING_EMPTY", "EMPTY_LOCKED", "FAULT"]
                            },
                            "completed_stamp_ns": {"bsonType": ["int", "long"]},
                        },
                    }
                },
                {"$or": [{"success": True, "status": "SUCCESS"}, {"success": False, "status": {"$ne": "SUCCESS"}}]},
                {"$or": [{"success": False}, {"new_crate_id": {"$type": "string"}}]},
                {"$expr": {"$ne": ["$new_crate_id", "$crate_id"]}},
            ]
        },
        "indexes": [
            IndexModel([("mission_id", ASCENDING)], unique=True),
            IndexModel([("event_id", ASCENDING)], unique=True),
            IndexModel([("session_id", ASCENDING), ("robot_id", ASCENDING)]),
        ],
    },
    "error_logs": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": [
                    "error_id", "last_event_id", "session_id", "error_code", "severity",
                    "description", "resolved", "first_stamp_ns", "last_stamp_ns",
                    "last_source_seq", "updated_at",
                ],
                "properties": {
                    "error_id": {"bsonType": "string"},
                    "last_event_id": {"bsonType": "string"},
                    "session_id": {"bsonType": "string"},
                    "robot_id": {"bsonType": ["string", "null"]},
                    "task_id": {"bsonType": ["string", "null"]},
                    "mission_id": {"bsonType": ["string", "null"]},
                    "error_code": {"bsonType": "string"},
                    "severity": {"enum": ["INFO", "WARN", "ERROR", "FATAL"]},
                    "description": {"bsonType": "string"},
                    "resolved": {"bsonType": "bool"},
                    "first_stamp_ns": {"bsonType": ["int", "long"]},
                    "last_stamp_ns": {"bsonType": ["int", "long"]},
                    "last_source_seq": {"bsonType": ["int", "long"], "minimum": 0},
                    "updated_at": {"bsonType": "date"},
                },
            }
        },
        "indexes": [
            IndexModel([("error_id", ASCENDING)], unique=True),
            IndexModel(
                [("robot_id", ASCENDING), ("error_code", ASCENDING)],
                partialFilterExpression={"resolved": False},
            ),
        ],
    },
}
