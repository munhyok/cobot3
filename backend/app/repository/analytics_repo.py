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

    async def compute_session_metrics(
        self,
        session_id: str,
        model_version: str = "best.pt",
        save: bool = True,
    ) -> dict[str, Any]:
        from datetime import datetime, timezone
        from app.repository.mlops_repo import mlops_repo

        db = mongo_manager.get_db()
        h_logs = [d async for d in db["harvest_logs"].find({"session_id": session_id})]
        h_res = [
            d async for d in db["harvest_results"].find({"session_id": session_id})
        ]
        exchanges = [
            d async for d in db["exchange_missions"].find({"session_id": session_id})
        ]

        total_attempts = len(h_logs)
        cut_ok_cnt = sum(1 for d in h_logs if d.get("cut_success") is True)
        place_ok_cnt = sum(1 for d in h_logs if d.get("place_success") is True)
        harvest_ok_cnt = sum(1 for d in h_logs if d.get("status") == "SUCCESS")
        drop_cnt = sum(1 for d in h_logs if d.get("in_transit_dropped") is True)
        retry_cnt = sum(1 for d in h_logs if (d.get("reapproach_count") or 0) > 0)
        cycle_times = [float(d["cycle_time_sec"]) for d in h_logs if d.get("cycle_time_sec") is not None]

        loaded_cnt = sum(1 for d in h_res if d.get("inside_crate") is True)
        damaged_cnt = sum(
            1 for d in h_res if d.get("inside_crate") is True and d.get("quality_status") == "DAMAGED"
        )

        exch_total = len(exchanges)
        exch_ok_cnt = sum(1 for d in exchanges if d.get("success") is True)
        exch_times = [float(d["duration_sec"]) for d in exchanges if d.get("duration_sec") is not None]

        def _rate(num: int, den: int) -> float:
            return round(num / den, 4) if den > 0 else 0.0

        now = datetime.now(timezone.utc)
        metrics_list = [
            ("cut_success_rate", _rate(cut_ok_cnt, total_attempts), cut_ok_cnt, total_attempts, "ratio"),
            ("place_success_rate", _rate(place_ok_cnt, cut_ok_cnt), place_ok_cnt, cut_ok_cnt, "ratio"),
            ("harvest_success_rate", _rate(harvest_ok_cnt, total_attempts), harvest_ok_cnt, total_attempts, "ratio"),
            ("drop_rate", _rate(drop_cnt, cut_ok_cnt), drop_cnt, cut_ok_cnt, "ratio"),
            ("damage_rate", _rate(damaged_cnt, loaded_cnt), damaged_cnt, loaded_cnt, "ratio"),
            ("cut_retry_rate", _rate(retry_cnt, total_attempts), retry_cnt, total_attempts, "ratio"),
            (
                "avg_cycle_time_sec",
                round(sum(cycle_times) / len(cycle_times), 3) if cycle_times else 0.0,
                round(sum(cycle_times), 3),
                len(cycle_times),
                "sec",
            ),
            ("exchange_success_rate", _rate(exch_ok_cnt, exch_total), exch_ok_cnt, exch_total, "ratio"),
            (
                "avg_exchange_duration_sec",
                round(sum(exch_times) / len(exch_times), 3) if exch_times else 0.0,
                round(sum(exch_times), 3),
                len(exch_times),
                "sec",
            ),
        ]

        docs = []
        for name, val, num, den, unit in metrics_list:
            doc = {
                "session_id": session_id,
                "metric_name": name,
                "period": "session",
                "model_version": model_version,
                "metric_value": val,
                "numerator": num,
                "denominator": den,
                "unit": unit,
                "computed_at": now,
            }
            if save:
                await mlops_repo.upsert_metric(doc)
            doc_out = dict(doc)
            doc_out["computed_at"] = now.isoformat()
            docs.append(doc_out)

        return {
            "session_id": session_id,
            "model_version": model_version,
            "counts": {
                "total_attempts": total_attempts,
                "cut_success": cut_ok_cnt,
                "place_success": place_ok_cnt,
                "harvest_success": harvest_ok_cnt,
                "in_transit_dropped": drop_cnt,
                "loaded_in_crate": loaded_cnt,
                "damaged": damaged_cnt,
                "exchanges_total": exch_total,
                "exchanges_success": exch_ok_cnt,
            },
            "metrics": {d["metric_name"]: d["metric_value"] for d in docs},
            "details": docs,
        }

    async def compare_sessions(self, limit: int = 10) -> list[dict[str, Any]]:
        db = mongo_manager.get_db()
        sessions = [
            s async for s in db["sim_sessions"].find().sort("start_time", -1).limit(max(1, min(limit, 100)))
        ]
        out: list[dict[str, Any]] = []
        for s in sessions:
            sid = s["session_id"]
            m_docs = [m async for m in db["metrics"].find({"session_id": sid})]
            if not m_docs:
                computed = await self.compute_session_metrics(sid, save=False)
                metrics_map = computed["metrics"]
                counts = computed["counts"]
            else:
                by_name = {m["metric_name"]: m for m in m_docs}
                metrics_map = {name: m["metric_value"] for name, m in by_name.items()}
                counts = {
                    "total_attempts": int((by_name.get("harvest_success_rate") or {}).get("denominator") or 0),
                    "cut_success": int((by_name.get("cut_success_rate") or {}).get("numerator") or 0),
                    "place_success": int((by_name.get("place_success_rate") or {}).get("numerator") or 0),
                    "harvest_success": int((by_name.get("harvest_success_rate") or {}).get("numerator") or 0),
                    "in_transit_dropped": int((by_name.get("drop_rate") or {}).get("numerator") or 0),
                    "loaded_in_crate": int((by_name.get("damage_rate") or {}).get("denominator") or 0),
                    "damaged": int((by_name.get("damage_rate") or {}).get("numerator") or 0),
                    "exchanges_total": int((by_name.get("exchange_success_rate") or {}).get("denominator") or 0),
                    "exchanges_success": int((by_name.get("exchange_success_rate") or {}).get("numerator") or 0),
                }
            out.append({
                "session_id": sid,
                "world_file": s.get("world_file"),
                "status": s.get("status"),
                "start_time": s.get("start_time"),
                "metrics": metrics_map,
                "counts": counts,
            })
        return out

    async def get_session_crates_trace(self, session_id: str) -> list[dict[str, Any]]:
        """세션 내 모든 상자, 슬롯(0~8), 적재된 딸기(berry_id), 원산지(zone_id/베드), 숙성도(ripeness)를 결합 반환한다."""
        db = mongo_manager.get_db()
        crates = [c async for c in db["crates"].find({"session_id": session_id})]
        logs_by_berry = {
            d["berry_id"]: d
            async for d in db["harvest_logs"].find({"session_id": session_id})
            if d.get("berry_id")
        }
        res_by_berry = {
            d["berry_id"]: d
            async for d in db["harvest_results"].find({"session_id": session_id, "inside_crate": True})
            if d.get("berry_id")
        }
        berries_by_id = {
            d["berry_id"]: d
            async for d in db["strawberry"].find({"session_id": session_id})
            if d.get("berry_id")
        }

        out: list[dict[str, Any]] = []
        for c in crates:
            cid = c["crate_id"]
            slots = [
                s async for s in db["crate_slots"].find({"crate_id": cid}).sort("slot_index", 1)
            ]
            slot_items = []
            for sl in slots:
                bid = sl.get("berry_id")
                hlog = logs_by_berry.get(bid) if bid else None
                hres = res_by_berry.get(bid) if bid else None
                berry = berries_by_id.get(bid) if bid else None
                slot_items.append({
                    "slot_index": sl.get("slot_index"),
                    "slot_state": sl.get("slot_state"),
                    "berry_id": bid,
                    "detection_id": berry.get("detection_id") if berry else None,
                    "capture_id": berry.get("capture_id") if berry else None,
                    "quality_status": sl.get("quality_status"),
                    "zone_id": hlog.get("zone_id") if hlog else None,
                    "ripeness": hlog.get("ripeness") if hlog else None,
                    "confidence": hlog.get("confidence") if hlog else None,
                    "stem_pose_base": hlog.get("stem_pose_base") if hlog else None,
                    "bbox": hlog.get("bbox") if hlog else None,
                    "target_image_ref": (
                        str(hlog["target_image_ref"])
                        if (hlog and hlog.get("target_image_ref"))
                        else None
                    ),
                    "cycle_time_sec": hlog.get("cycle_time_sec") if hlog else None,
                    "post_place_image_ref": (
                        str(hres["post_place_image_ref"])
                        if (hres and hres.get("post_place_image_ref"))
                        else None
                    ),
                })
            out.append({
                "crate_id": cid,
                "robot_id": c.get("robot_id"),
                "status": c.get("status"),
                "capacity": c.get("capacity"),
                "loaded_count": c.get("loaded_count"),
                "damaged_count": c.get("damaged_count"),
                "remaining_slots": c.get("remaining_slots"),
                "slots": slot_items,
            })
        return out

    async def get_session_breakdown(self, session_id: str) -> dict[str, Any]:
        """세션 내 구역(zone_id)·숙성도·실패원인·접근방식별 세부 지표를 집계한다."""
        db = mongo_manager.get_db()
        h_logs = [d async for d in db["harvest_logs"].find({"session_id": session_id})]

        zone_acc: dict[str, dict[str, Any]] = {}
        ripeness_counts: dict[str, int] = {
            "c90": 0, "c80": 0, "c70": 0, "c60": 0, "c50": 0, "c40": 0, "u40": 0, "unknown": 0
        }
        fail_reasons: dict[str, int] = {}
        mode_acc: dict[str, dict[str, int]] = {}

        for d in h_logs:
            zid = str(d.get("zone_id") or "unknown")
            z = zone_acc.setdefault(zid, {
                "zone_id": zid,
                "total_attempts": 0,
                "cut_success": 0,
                "place_success": 0,
                "harvest_success": 0,
                "in_transit_dropped": 0,
                "cycle_times": [],
            })
            z["total_attempts"] += 1
            if d.get("cut_success") is True:
                z["cut_success"] += 1
            if d.get("place_success") is True:
                z["place_success"] += 1
            if d.get("status") == "SUCCESS":
                z["harvest_success"] += 1
            else:
                reason = str(d.get("fail_reason") or "UNKNOWN")
                fail_reasons[reason] = fail_reasons.get(reason, 0) + 1
            if d.get("in_transit_dropped") is True:
                z["in_transit_dropped"] += 1
            if d.get("cycle_time_sec") is not None:
                z["cycle_times"].append(float(d["cycle_time_sec"]))

            ripe = d.get("ripeness")
            if isinstance(ripe, (int, float)):
                if ripe >= 0.9:
                    stage = "c90"
                elif ripe >= 0.8:
                    stage = "c80"
                elif ripe >= 0.7:
                    stage = "c70"
                elif ripe >= 0.6:
                    stage = "c60"
                elif ripe >= 0.5:
                    stage = "c50"
                elif ripe >= 0.4:
                    stage = "c40"
                else:
                    stage = "u40"
            else:
                stage = "unknown"
            ripeness_counts[stage] += 1

            mode = str(d.get("approach_mode") or "unknown")
            m = mode_acc.setdefault(mode, {"total": 0, "success": 0})
            m["total"] += 1
            if d.get("status") == "SUCCESS":
                m["success"] += 1

        by_zone = []
        for zid in sorted(zone_acc.keys()):
            z = zone_acc[zid]
            tot = z["total_attempts"]
            cts = z.pop("cycle_times")
            z["cut_success_rate"] = round(z["cut_success"] / tot, 4) if tot > 0 else 0.0
            z["harvest_success_rate"] = round(z["harvest_success"] / tot, 4) if tot > 0 else 0.0
            z["avg_cycle_time_sec"] = round(sum(cts) / len(cts), 3) if cts else 0.0
            by_zone.append(z)

        by_approach_mode = {
            mode: {
                "total": vals["total"],
                "success": vals["success"],
                "success_rate": round(vals["success"] / vals["total"], 4) if vals["total"] > 0 else 0.0,
            }
            for mode, vals in mode_acc.items()
        }

        return {
            "session_id": session_id,
            "total_attempts": len(h_logs),
            "by_zone": by_zone,
            "by_ripeness": ripeness_counts,
            "by_fail_reason": fail_reasons,
            "by_approach_mode": by_approach_mode,
        }

    async def get_berry_trace(self, berry_id: str) -> dict[str, Any] | None:
        """berry_id 기준으로 strawberry -> detection -> capture -> harvest_logs/results 를 역추적한다."""
        from bson import ObjectId

        def _stringify(doc: dict[str, Any] | None) -> dict[str, Any] | None:
            if doc is None:
                return None
            return {k: (str(v) if isinstance(v, ObjectId) else v) for k, v in doc.items()}

        db = mongo_manager.get_db()
        berry = await db["strawberry"].find_one({"berry_id": berry_id})
        hlog = await db["harvest_logs"].find_one({"berry_id": berry_id})
        hres = await db["harvest_results"].find_one({"berry_id": berry_id})
        if berry is None and hlog is None and hres is None:
            return None

        det = None
        cap = None
        if berry and berry.get("detection_id"):
            det = await db["detection"].find_one({"detection_id": berry["detection_id"]})
        cap_id = (berry.get("capture_id") if berry else None) or (det.get("capture_id") if det else None)
        if cap_id:
            cap = await db["capture"].find_one({"capture_id": cap_id})

        return {
            "berry_id": berry_id,
            "strawberry": _stringify(berry),
            "detection": _stringify(det),
            "capture": _stringify(cap),
            "harvest_log": _stringify(hlog),
            "harvest_result": _stringify(hres),
        }


analytics_repo = AnalyticsRepository()
