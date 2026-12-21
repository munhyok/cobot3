from pymongo import ASCENDING, IndexModel

MLOPS_COLLECTIONS: dict[str, dict] = {
    "calibration": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["calibration_id", "method", "T_tcp_cam", "valid", "created_at"],
                "properties": {
                    "calibration_id": {"bsonType": "string", "maxLength": 64},
                    "method": {"bsonType": "string"},
                    "T_tcp_cam": {"bsonType": "object"},
                    "rmse_mm": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "residual_mm": {"bsonType": ["double", "int", "null"], "minimum": 0},
                    "valid": {"bsonType": "bool"},
                    "created_at": {"bsonType": "date"},
                },
            }
        },
        "indexes": [
            IndexModel([("calibration_id", ASCENDING)], unique=True),
        ],
    },
    "train_images": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["sample_id", "file_id", "source", "model_target", "sha256", "status"],
                "properties": {
                    "sample_id": {"bsonType": "string", "maxLength": 64},
                    "file_id": {"bsonType": "objectId"},
                    "capture_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "source": {"bsonType": "string"},
                    "model_target": {"enum": ["FAR", "DETAIL", "STEM"]},
                    "sha256": {"bsonType": "string", "minLength": 64, "maxLength": 64},
                    "status": {"enum": ["OK", "DUPLICATE", "CORRUPT"]},
                },
            }
        },
        "indexes": [
            IndexModel([("sample_id", ASCENDING)], unique=True),
            IndexModel([("sha256", ASCENDING)]),
        ],
    },
    "annotations": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["sample_id", "annotation_id", "class_id", "reviewed"],
                "properties": {
                    "sample_id": {"bsonType": "string", "maxLength": 64},
                    "annotation_id": {"bsonType": "string", "maxLength": 64},
                    "class_id": {"bsonType": ["int", "long"]},
                    "bbox": {"bsonType": ["array", "null"], "items": {"bsonType": ["double", "int"]}},
                    "keypoints": {"bsonType": ["array", "null"]},
                    "mask_file_id": {"bsonType": ["objectId", "null"]},
                    "annotator": {"bsonType": ["string", "null"]},
                    "reviewed": {"bsonType": "bool"},
                },
            }
        },
        "indexes": [
            IndexModel([("sample_id", ASCENDING), ("annotation_id", ASCENDING)], unique=True),
        ],
    },
    "dataset_versions": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["dataset_version", "model_target", "split", "sample_ids"],
                "properties": {
                    "dataset_version": {"bsonType": "string", "maxLength": 64},
                    "model_target": {"enum": ["FAR", "DETAIL", "STEM"]},
                    "split": {"bsonType": "object"},
                    "sample_ids": {"bsonType": "array", "items": {"bsonType": "string"}},
                },
            }
        },
        "indexes": [
            IndexModel([("dataset_version", ASCENDING), ("model_target", ASCENDING)], unique=True),
        ],
    },
    "training_runs": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["run_id", "model_target", "epoch", "loss"],
                "properties": {
                    "run_id": {"bsonType": "string", "maxLength": 64},
                    "model_target": {"enum": ["FAR", "DETAIL", "STEM"]},
                    "epoch": {"bsonType": ["int", "long"], "minimum": 0},
                    "loss": {"bsonType": ["double", "int"], "minimum": 0},
                    "hyperparameters": {"bsonType": ["object", "null"]},
                    "checkpoint_file_id": {"bsonType": ["objectId", "null"]},
                },
            }
        },
        "indexes": [
            IndexModel([("run_id", ASCENDING)], unique=True),
        ],
    },
    "model_registry": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["model_version", "model_target", "artifact_file_id", "sha256", "approved"],
                "properties": {
                    "model_version": {"bsonType": "string", "maxLength": 64},
                    "model_target": {"enum": ["FAR", "DETAIL", "STEM"]},
                    "artifact_file_id": {"bsonType": "objectId"},
                    "sha256": {"bsonType": "string", "minLength": 64, "maxLength": 64},
                    "metrics": {"bsonType": ["object", "null"]},
                    "approved": {"bsonType": "bool"},
                    "active": {"bsonType": ["bool", "null"]},
                },
            }
        },
        "indexes": [
            IndexModel([("model_version", ASCENDING)], unique=True),
        ],
    },
    "metrics": {
        "validator": {
            "$jsonSchema": {
                "bsonType": "object",
                "required": ["metric_name", "period", "model_version", "metric_value"],
                "properties": {
                    "session_id": {"bsonType": ["string", "null"], "maxLength": 64},
                    "metric_name": {"bsonType": "string", "maxLength": 64},
                    "period": {"bsonType": "string", "maxLength": 64},
                    "model_version": {"bsonType": "string", "maxLength": 64},
                    "metric_value": {"bsonType": ["double", "int"]},
                    "numerator": {"bsonType": ["double", "int", "null"]},
                    "denominator": {"bsonType": ["double", "int", "null"]},
                    "unit": {"bsonType": ["string", "null"], "maxLength": 32},
                    "computed_at": {"bsonType": ["date", "null"]},
                },
            }
        },
        "indexes": [
            IndexModel(
                [("session_id", ASCENDING), ("metric_name", ASCENDING), ("period", ASCENDING), ("model_version", ASCENDING)],
                unique=True,
            ),
        ],
    },
}
