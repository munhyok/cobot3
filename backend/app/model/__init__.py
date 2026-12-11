from app.model.harvest import HARVEST_COLLECTIONS
from app.model.mlops import MLOPS_COLLECTIONS
from app.model.navigation import NAVIGATION_COLLECTIONS
from app.model.perception import PERCEPTION_COLLECTIONS

ALL_COLLECTIONS: dict[str, dict] = {
    **NAVIGATION_COLLECTIONS,
    **PERCEPTION_COLLECTIONS,
    **HARVEST_COLLECTIONS,
    **MLOPS_COLLECTIONS,
}
