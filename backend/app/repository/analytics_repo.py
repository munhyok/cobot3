from typing import Any

from app.core.database import mongo_manager


class AnalyticsRepository:
    async def get_damage_rate(self, session_id: str | None = None) -> list[dict[str, Any]]:
        pipeline: list[dict[str, Any]] = [
            {"$match": {"inside_crate": True}},
            {
                "$lookup": {
                    "from": "harvest_logs",
                    "localField": "berry_id",
                    "foreignField": "berry_id",
                    "as": "h",
                }
            },
            {"$unwind": "$h"},
        ]
        if session_id:
            pipeline.append({"$match": {"h.session_id": session_id}})

        pipeline.extend(
            [
                {
                    "$group": {
                        "_id": {"session_id": "$h.session_id", "damage_source": "$damage_source"},
                        "loaded": {"$sum": 1},
                        "damaged": {"$sum": {"$cond": [{"$eq": ["$quality_status", "DAMAGED"]}, 1, 0]}},
                        "unknown": {"$sum": {"$cond": [{"$eq": ["$quality_status", "UNKNOWN"]}, 1, 0]}},
                    }
                },
                {
                    "$project": {
                        "_id": 0,
                        "session_id": "$_id.session_id",
                        "damage_source": "$_id.damage_source",
                        "loaded": 1,
                        "damaged": 1,
                        "unknown": 1,
                        "damage_rate": {
                            "$cond": [
                                {"$gt": ["$loaded", 0]},
                                {"$divide": ["$damaged", "$loaded"]},
                                0.0,
                            ]
                        },
                    }
                },
            ]
        )
        cursor = await mongo_manager.get_db()["harvest_results"].aggregate(pipeline)
        return [doc async for doc in cursor]


analytics_repo = AnalyticsRepository()
