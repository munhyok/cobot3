from pydantic_settings import BaseSettings, SettingsConfigDict


class Settings(BaseSettings):
    """Application settings loaded from environment variables or .env."""

    model_config = SettingsConfigDict(env_file=".env", env_file_encoding="utf-8", extra="ignore")

    APP_NAME: str = "Strawberry Robot DB Gateway"
    API_V1_PREFIX: str = "/api/v1"
    MONGO_URI: str = "mongodb://localhost:27017/?replicaSet=rs0"
    MONGO_DB_NAME: str = "strawberry_robot"
    GRIDFS_BUCKET_NAME: str = "images"
    INIT_COLLECTIONS_ON_STARTUP: bool = True


settings = Settings()
