from pathlib import Path

from pydantic_settings import BaseSettings, SettingsConfigDict

BACKEND_ROOT = Path(__file__).resolve().parents[2]
REPO_ROOT = BACKEND_ROOT.parent


class Settings(BaseSettings):
    """Application settings loaded from environment variables or .env."""

    model_config = SettingsConfigDict(env_file=".env", env_file_encoding="utf-8", extra="ignore")

    APP_NAME: str = "Strawberry Robot DB Gateway & HMI"
    API_V1_PREFIX: str = "/api/v1"

    # MongoDB
    MONGO_URI: str = "mongodb://localhost:27017/?replicaSet=rs0"
    MONGO_DB_NAME: str = "strawberry_robot"
    GRIDFS_BUCKET_NAME: str = "images"
    INIT_COLLECTIONS_ON_STARTUP: bool = True
    REQUIRE_MONGO_ON_STARTUP: bool = False
    MONGO_CONNECT_TIMEOUT_MS: int = 2000

    # HMI / ROS 2 Bridge & Frontend Serving
    ENABLE_ROS_BRIDGE: bool = True
    ROS_NODE_NAME: str = "ui_bridge_node"
    ROS_EXTRA_SYS_PATHS: list[str] = ["/usr/lib/python3/dist-packages"]
    ROS_CONNECTED_TIMEOUT_SEC: float = 2.0
    TELEMETRY_PUSH_INTERVAL_SEC: float = 0.15
    MJPEG_POLL_INTERVAL_SEC: float = 0.08
    CAMERA_JPEG_QUALITY: int = 75
    OVERVIEW_JPEG_QUALITY: int = 80
    ENABLE_FRONTEND_SERVING: bool = True
    FRONTEND_DIR: Path = REPO_ROOT / "frontend"


settings = Settings()
