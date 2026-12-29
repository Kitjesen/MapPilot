"""Pedestrian and bike-lane road graph for Shanghai Daxue Rd (daxuerd_forma).

Enforces real outdoor traffic rules structurally: motor lanes (|y| <= 3.6 m) are
excluded except at the signalized crosswalk (x = 71.0 m), curb transitions occur
only at the 6 built-in curb ramps, and Yen's k-shortest paths produce distinct
Amap-compatible alternatives (bike lane vs sidewalk) for blocked-corridor failover.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from itertools import pairwise
from typing import Any

from decision.semantic_navigation.route_provider import (
    GeoReference,
    format_lnglat,
)

# Real Shanghai Yangpu Daxue Rd origin (WGS-84) matching GnssConfig conventions.
DAXUERD_GEOREF = GeoReference(
    origin_lat_deg=31.304120,
    origin_lng_deg=121.508210,
    origin_alt_m=5.0,
    world_to_enu_yaw_deg=0.0,
    gcj02_enabled=True,
)


@dataclass(frozen=True)
class GraphNode:
    node_id: str
    xy: tuple[float, float]
    z_m: float
    road_name: str


@dataclass(frozen=True)
class GraphEdge:
    src: str
    dst: str
    road_name: str
    walk_type: str = "0"
    assistant_action: str = ""
    speed_mps: float = 1.2
    penalty_m: float = 0.0


@dataclass(frozen=True)
class GraphPOI:
    poi_id: str
    name: str
    aliases: tuple[str, ...]
    address: str
    xy: tuple[float, float]
    z_m: float
    type_name: str
    typecode: str
    nearest_node_id: str


def _heading_to_orientation_zh(dx: float, dy: float) -> str:
    ang = math.degrees(math.atan2(dy, dx)) % 360.0
    dirs = ("东", "东北", "北", "西北", "西", "西南", "南", "东南")
    return dirs[int((ang + 22.5) // 45.0) % 8]


def _turn_action_zh(prev_vec: tuple[float, float], next_vec: tuple[float, float]) -> str:
    dot = prev_vec[0] * next_vec[0] + prev_vec[1] * next_vec[1]
    cross = prev_vec[0] * next_vec[1] - prev_vec[1] * next_vec[0]
    ang = math.atan2(cross, dot)
    if abs(ang) < 0.35:
        return "直行"
    if abs(ang) > 2.45:
        return "掉头"
    if ang > 0.0:
        return "左转" if ang >= 0.85 else "向左前方行走"
    return "右转" if ang <= -0.85 else "向右前方行走"


class DaxueRdRoadGraph:
    """Directed walking/bike-lane graph emitting exact Amap v5/v3 JSON responses."""

    def __init__(
        self,
        nodes: dict[str, GraphNode],
        edges: list[GraphEdge],
        pois: list[GraphPOI],
        *,
        georef: GeoReference = DAXUERD_GEOREF,
    ) -> None:
        self.georef = georef
        self.nodes = dict(nodes)
        self.pois = list(pois)
        self.adj: dict[str, list[GraphEdge]] = {nid: [] for nid in self.nodes}
        for e in edges:
            self.adj[e.src].append(e)

    def _edge_cost(self, edge: GraphEdge) -> float:
        a = self.nodes[edge.src].xy
        b = self.nodes[edge.dst].xy
        return math.hypot(b[0] - a[0], b[1] - a[1]) + float(edge.penalty_m)

    def _edge_dist(self, edge: GraphEdge) -> float:
        a = self.nodes[edge.src].xy
        b = self.nodes[edge.dst].xy
        return math.hypot(b[0] - a[0], b[1] - a[1])

    def nearest_node(self, xy: tuple[float, float]) -> str:
        best_id = ""
        best_d = float("inf")
        for nid, node in self.nodes.items():
            d = math.hypot(node.xy[0] - xy[0], node.xy[1] - xy[1])
            if d < best_d:
                best_d = d
                best_id = nid
        return best_id

    def _dijkstra(
        self,
        start: str,
        goal: str,
        *,
        banned_edges: set[tuple[str, str]] | None = None,
        banned_nodes: set[str] | None = None,
    ) -> list[str] | None:
        b_edges = banned_edges or set()
        b_nodes = banned_nodes or set()
        if start in b_nodes or goal in b_nodes:
            return None
        pq: list[tuple[float, str]] = [(0.0, start)]
        dist: dict[str, float] = {start: 0.0}
        prev: dict[str, str] = {}
        while pq:
            cur_cost, u = heapq.heappop(pq)
            if u == goal:
                path = [u]
                while u in prev:
                    u = prev[u]
                    path.append(u)
                path.reverse()
                return path
            if cur_cost > dist.get(u, float("inf")) + 1e-9:
                continue
            for edge in self.adj.get(u, ()):
                if (edge.src, edge.dst) in b_edges or edge.dst in b_nodes:
                    continue
                nc = cur_cost + self._edge_cost(edge)
                if nc < dist.get(edge.dst, float("inf")) - 1e-9:
                    dist[edge.dst] = nc
                    prev[edge.dst] = u
                    heapq.heappush(pq, (nc, edge.dst))
        return None

    def _path_cost(self, node_ids: list[str]) -> float:
        total = 0.0
        for u, v in pairwise(node_ids):
            edge = self._find_edge(u, v)
            total += self._edge_cost(edge)
        return total

    def _find_edge(self, u: str, v: str) -> GraphEdge:
        for edge in self.adj[u]:
            if edge.dst == v:
                return edge
        raise KeyError(f"missing edge {u}->{v}")

    def k_shortest_paths(self, start: str, goal: str, k: int = 3) -> list[list[str]]:
        """Yen's algorithm returning up to k loop-free routes with distinct corridors."""
        first = self._dijkstra(start, goal)
        if first is None:
            return []
        found: list[list[str]] = [first]
        candidates: list[tuple[float, list[str]]] = []

        for _ in range(1, max(1, int(k))):
            prev_path = found[-1]
            for spur_idx in range(len(prev_path) - 1):
                spur_node = prev_path[spur_idx]
                root_path = prev_path[: spur_idx + 1]
                banned_edges: set[tuple[str, str]] = set()
                for p in found:
                    if len(p) > spur_idx + 1 and p[: spur_idx + 1] == root_path:
                        banned_edges.add((p[spur_idx], p[spur_idx + 1]))
                banned_nodes = set(root_path[:-1])
                spur_path = self._dijkstra(
                    spur_node, goal, banned_edges=banned_edges, banned_nodes=banned_nodes
                )
                if spur_path is not None:
                    full = root_path[:-1] + spur_path
                    if full not in found and all(full != c[1] for c in candidates):
                        heapq.heappush(candidates, (self._path_cost(full), full))
            if not candidates:
                break
            _, next_path = heapq.heappop(candidates)
            found.append(next_path)
        return found

    def search_pois_response(
        self,
        keywords: str = "",
        *,
        page_size: int = 10,
    ) -> dict[str, Any]:
        """Build exact ``GET /v5/place/text`` JSON response."""
        kw = str(keywords or "").strip().lower()
        scored: list[tuple[float, GraphPOI]] = []
        kw_bigrams = {kw[i : i + 2] for i in range(max(0, len(kw) - 1))} if len(kw) >= 2 else set()
        for poi in self.pois:
            hay = " ".join((poi.name, *poi.aliases, poi.address, poi.type_name)).lower()
            if not kw:
                scored.append((1.0, poi))
            elif kw in poi.name.lower():
                scored.append((4.0, poi))
            elif kw in hay or any(al.lower() in kw for al in poi.aliases if len(al) >= 2):
                scored.append((3.0, poi))
            elif kw_bigrams:
                hits = sum(1 for bg in kw_bigrams if bg in hay)
                ratio = hits / float(len(kw_bigrams))
                if ratio >= 0.45:
                    scored.append((1.0 + ratio, poi))
        scored.sort(key=lambda item: (-item[0], item[1].poi_id))
        chosen = [poi for _, poi in scored[: max(1, min(25, int(page_size)))]]

        pois_json = []
        for poi in chosen:
            lng, lat = self.georef.local_to_amap(poi.xy[0], poi.xy[1])
            pois_json.append(
                {
                    "id": poi.poi_id,
                    "name": poi.name,
                    "location": format_lnglat(lng, lat),
                    "address": poi.address,
                    "type": poi.type_name,
                    "typecode": poi.typecode,
                    "pcode": "310000",
                    "pname": "上海市",
                    "citycode": "021",
                    "cityname": "上海市",
                    "adcode": "310110",
                    "adname": "杨浦区",
                }
            )
        return {
            "status": "1",
            "info": "OK",
            "infocode": "10000",
            "count": str(len(pois_json)),
            "pois": pois_json,
        }

    def walking_response(
        self,
        origin_lnglat: tuple[float, float],
        dest_lnglat: tuple[float, float],
        *,
        destination_id: str | None = None,
        alternative_route: int = 1,
        show_fields: set[str] | None = None,
    ) -> dict[str, Any]:
        """Build exact ``GET /v5/direction/walking`` JSON response."""
        fields = show_fields if show_fields is not None else set()
        origin_xy = self.georef.amap_to_local(*origin_lnglat)
        dest_xy = self.georef.amap_to_local(*dest_lnglat)

        start_node = self.nearest_node(origin_xy)
        goal_node = None
        if destination_id:
            for poi in self.pois:
                if poi.poi_id == destination_id:
                    goal_node = poi.nearest_node_id
                    dest_xy = poi.xy
                    break
        if goal_node is None:
            goal_node = self.nearest_node(dest_xy)

        node_paths = self.k_shortest_paths(start_node, goal_node, k=max(1, min(3, int(alternative_route))))
        if not node_paths:
            return {
                "status": "0",
                "info": "NO_ROUTE",
                "infocode": "20803",
                "count": "0",
                "route": {},
            }

        paths_json = [
            self._serialize_path(origin_xy, dest_xy, nids, fields) for nids in node_paths
        ]
        return {
            "status": "1",
            "info": "ok",
            "infocode": "10000",
            "count": str(len(paths_json)),
            "route": {
                "origin": format_lnglat(*origin_lnglat),
                "destination": format_lnglat(*dest_lnglat),
                "paths": paths_json,
            },
        }

    def _serialize_path(
        self,
        origin_xy: tuple[float, float],
        dest_xy: tuple[float, float],
        node_ids: list[str],
        show_fields: set[str],
    ) -> dict[str, Any]:
        # Group consecutive edges sharing road_name and walk_type into realistic Amap steps.
        grouped: list[dict[str, Any]] = []
        for u, v in pairwise(node_ids):
            edge = self._find_edge(u, v)
            p_u = self.nodes[u].xy
            p_v = self.nodes[v].xy
            seg_d = self._edge_dist(edge)
            seg_t = seg_d / max(0.3, edge.speed_mps)
            if (
                grouped
                and grouped[-1]["road_name"] == edge.road_name
                and grouped[-1]["walk_type"] == edge.walk_type
                and grouped[-1]["assistant_action"] == edge.assistant_action
            ):
                grouped[-1]["pts"].append(p_v)
                grouped[-1]["distance"] += seg_d
                grouped[-1]["duration"] += seg_t
            else:
                grouped.append(
                    {
                        "road_name": edge.road_name,
                        "walk_type": edge.walk_type,
                        "assistant_action": edge.assistant_action,
                        "pts": [p_u, p_v],
                        "distance": seg_d,
                        "duration": seg_t,
                    }
                )

        if not grouped:
            # Origin and destination snapped to the same node.
            d = math.hypot(dest_xy[0] - origin_xy[0], dest_xy[1] - origin_xy[1])
            grouped.append(
                {
                    "road_name": self.nodes[node_ids[0]].road_name,
                    "walk_type": "0",
                    "assistant_action": "",
                    "pts": [origin_xy, dest_xy],
                    "distance": max(1.0, d),
                    "duration": max(1.0, d / 1.0),
                }
            )
        else:
            # Anchor start/end cleanly to exact requested origin & destination.
            if math.hypot(origin_xy[0] - grouped[0]["pts"][0][0], origin_xy[1] - grouped[0]["pts"][0][1]) > 0.25:
                grouped[0]["pts"].insert(0, origin_xy)
            if math.hypot(dest_xy[0] - grouped[-1]["pts"][-1][0], dest_xy[1] - grouped[-1]["pts"][-1][1]) > 0.25:
                grouped[-1]["pts"].append(dest_xy)

        steps_json: list[dict[str, Any]] = []
        total_dist = 0.0
        total_dur = 0.0
        for idx, grp in enumerate(grouped):
            pts: list[tuple[float, float]] = grp["pts"]
            dx = pts[-1][0] - pts[0][0]
            dy = pts[-1][1] - pts[0][1]
            orient = _heading_to_orientation_zh(dx, dy)
            if idx + 1 < len(grouped):
                nxt_pts = grouped[idx + 1]["pts"]
                action = _turn_action_zh(
                    (pts[-1][0] - pts[-2][0], pts[-1][1] - pts[-2][1]),
                    (nxt_pts[1][0] - nxt_pts[0][0], nxt_pts[1][1] - nxt_pts[0][1]),
                )
            else:
                action = "到达目的地"

            dist_m = max(1, int(round(grp["distance"])))
            dur_s = max(1, int(round(grp["duration"])))
            total_dist += dist_m
            total_dur += dur_s

            if grp["walk_type"] == "1":
                instr = f"通过人行横道向{orient}步行{dist_m}米{action}"
            elif grp["walk_type"] == "12":
                instr = f"通过{grp['road_name']}向{orient}步行{dist_m}米{action}"
            else:
                instr = f"沿{grp['road_name']}向{orient}步行{dist_m}米{action}"

            step_entry: dict[str, Any] = {
                "instruction": instr,
                "orientation": orient,
                "road": grp["road_name"],
                "road_name": grp["road_name"],
                "distance": str(dist_m),
                "step_distance": str(dist_m),
            }
            if "cost" in show_fields:
                step_entry["duration"] = str(dur_s)
                step_entry["cost"] = {"duration": str(dur_s)}
            if "navi" in show_fields:
                step_entry["action"] = action
                step_entry["assistant_action"] = grp["assistant_action"]
                step_entry["walk_type"] = grp["walk_type"]
                step_entry["navi"] = {
                    "action": action,
                    "assistant_action": grp["assistant_action"],
                    "walk_type": grp["walk_type"],
                }
            if "polyline" in show_fields:
                ll_strs = [
                    format_lnglat(*self.georef.local_to_amap(px, py)) for px, py in pts
                ]
                step_entry["polyline"] = ";".join(ll_strs)
            steps_json.append(step_entry)

        path_obj: dict[str, Any] = {
            "distance": str(int(round(total_dist))),
            "steps": steps_json,
        }
        if "cost" in show_fields:
            path_obj["duration"] = str(int(round(total_dur)))
            path_obj["cost"] = {"duration": str(int(round(total_dur)))}
        return path_obj

    def regeo_response(
        self,
        lnglat: tuple[float, float],
        *,
        extensions: str = "all",
    ) -> dict[str, Any]:
        """Build exact ``GET /v3/geocode/regeo`` JSON response."""
        xy = self.georef.amap_to_local(*lnglat)
        nid = self.nearest_node(xy)
        node = self.nodes[nid]
        dist_road = math.hypot(node.xy[0] - xy[0], node.xy[1] - xy[1])
        cross_d = math.hypot(71.0 - xy[0], 0.0 - xy[1])

        regeo: dict[str, Any] = {
            "formatted_address": f"上海市杨浦区{node.road_name}({int(round(xy[0]))}号附近)",
            "addressComponent": {
                "province": "上海市",
                "city": [],
                "district": "杨浦区",
                "township": "五角场街道",
            },
        }
        if extensions == "all":
            r_lng, r_lat = self.georef.local_to_amap(*node.xy)
            c_lng, c_lat = self.georef.local_to_amap(71.0, 0.0)
            regeo["roads"] = [
                {
                    "id": nid,
                    "name": node.road_name,
                    "distance": f"{dist_road:.1f}",
                    "direction": _heading_to_orientation_zh(node.xy[0] - xy[0], node.xy[1] - xy[1]),
                    "location": format_lnglat(r_lng, r_lat),
                }
            ]
            regeo["roadinters"] = [
                {
                    "distance": f"{cross_d:.1f}",
                    "direction": _heading_to_orientation_zh(71.0 - xy[0], -xy[1]),
                    "location": format_lnglat(c_lng, c_lat),
                    "first_id": "daxue_rd",
                    "first_name": "大学路",
                    "second_id": "zhixing_cw",
                    "second_name": "大学路人行横道",
                }
            ]
        return {
            "status": "1",
            "info": "OK",
            "infocode": "10000",
            "regeocode": regeo,
        }


def build_daxuerd_graph(georef: GeoReference = DAXUERD_GEOREF) -> DaxueRdRoadGraph:
    """Build the canonical Daxue Rd pedestrian/bike-lane graph aligned 1:1 with daxuerd_forma."""
    nodes_raw = [
        # South eastbound bike lane (y=-4.50, z=0.00)
        GraphNode("sb_0", (10.0, -4.50), 0.0, "大学路南侧非机动车道"),
        GraphNode("sb_spawn", (26.0, -4.50), 0.0, "大学路南侧非机动车道"),
        GraphNode("sb_mid", (48.0, -4.50), 0.0, "大学路南侧非机动车道"),
        GraphNode("sb_cw", (71.0, -4.50), 0.0, "大学路南侧非机动车道"),
        GraphNode("sb_east", (110.0, -4.50), 0.0, "大学路南侧非机动车道"),
        GraphNode("sb_czf", (151.0, -4.50), 0.0, "大学路南侧非机动车道"),
        # North bike lane (y=+4.50, z=0.00)
        GraphNode("nb_west", (16.0, 4.50), 0.0, "大学路北侧非机动车道"),
        GraphNode("nb_cw", (71.0, 4.50), 0.0, "大学路北侧非机动车道"),
        GraphNode("nb_mid1", (96.0, 4.50), 0.0, "大学路北侧非机动车道"),
        GraphNode("nb_mid2", (124.0, 4.50), 0.0, "大学路北侧非机动车道"),
        GraphNode("nb_czf", (149.0, 4.50), 0.0, "大学路北侧非机动车道"),
        # North sidewalk main corridor (y=+7.90, z=0.14 — clears trees@7.15, cafe@9.60, czf_booth@8.25)
        GraphNode("ns_west", (16.0, 7.90), 0.14, "大学路北侧人行道"),
        GraphNode("ns_cw", (71.0, 7.90), 0.14, "大学路北侧人行道"),
        GraphNode("ns_lele", (76.0, 7.90), 0.14, "大学路北侧人行道"),
        GraphNode("ns_sbux", (100.0, 7.90), 0.14, "大学路北侧人行道"),
        GraphNode("ns_mid", (126.0, 7.90), 0.14, "大学路北侧人行道"),
        GraphNode("ns_czf_ramp", (149.0, 7.20), 0.14, "创智坊入口广场"),
        GraphNode("ns_gate_approach", (152.80, 7.40), 0.14, "创智坊入口广场"),
        # Storefront pickup bays (clear of cafe tables at x=6,12,22,56,82,124)
        GraphNode("poi_lele", (76.0, 10.40), 0.14, "乐乐茶门前外摆区"),
        GraphNode("poi_sbux", (100.0, 10.40), 0.14, "星巴克门前外摆区"),
        GraphNode("poi_bookstore", (16.0, 10.40), 0.14, "复旦光华书店门前"),
        # Chuangzhifang gate portal (passes cleanly between czf_col_l@150.2 and czf_col_r@155.4)
        GraphNode("czf_portal_in", (152.80, 10.60), 0.14, "创智坊门禁通道"),
        GraphNode("czf_courtyard_e", (157.40, 10.60), 0.14, "创智坊内部步道"),
        GraphNode("czf_locker_turn", (157.40, 8.00), 0.14, "创智坊交付区"),
        GraphNode("czf_locker_2", (160.20, 8.00), 0.14, "创智坊2号智能交付柜"),
    ]
    nodes = {n.node_id: n for n in nodes_raw}

    edges: list[GraphEdge] = []

    def add_bi(
        u: str,
        v: str,
        road_name: str,
        *,
        walk_type: str = "0",
        assistant_action: str = "",
        speed_mps: float = 1.2,
        penalty_m: float = 0.0,
    ) -> None:
        edges.append(GraphEdge(u, v, road_name, walk_type, assistant_action, speed_mps, penalty_m))
        edges.append(GraphEdge(v, u, road_name, walk_type, assistant_action, speed_mps, penalty_m))

    # South bike lane chain
    for u, v in (("sb_0", "sb_spawn"), ("sb_spawn", "sb_mid"), ("sb_mid", "sb_cw"), ("sb_cw", "sb_east"), ("sb_east", "sb_czf")):
        add_bi(u, v, "大学路南侧非机动车道", speed_mps=1.3)

    # Signalized crosswalk at x=71.0 (only legal motorway crossing)
    add_bi("sb_cw", "nb_cw", "大学路人行横道", walk_type="1", assistant_action="通过人行横道", speed_mps=1.0)

    # North bike lane chain (slight speed preference over busy sidewalk so Path 0 uses bike lane, Path 1 uses sidewalk)
    for u, v in (("nb_west", "nb_cw"), ("nb_cw", "nb_mid1"), ("nb_mid1", "nb_mid2"), ("nb_mid2", "nb_czf")):
        add_bi(u, v, "大学路北侧非机动车道", speed_mps=1.35, penalty_m=0.0)

    # Curb ramps (exact legal 0.00m <-> 0.14m transitions)
    add_bi("nb_cw", "ns_cw", "大学路北侧无障碍坡道", speed_mps=0.9)
    add_bi("nb_czf", "ns_czf_ramp", "创智坊无障碍坡道", speed_mps=0.9)

    # North sidewalk chain (Path 0 direct along sidewalk; Path 1 via north bike lane)
    for u, v in (("ns_west", "ns_cw"), ("ns_cw", "ns_lele"), ("ns_lele", "ns_sbux"), ("ns_sbux", "ns_mid"), ("ns_mid", "ns_czf_ramp")):
        add_bi(u, v, "大学路北侧人行道", speed_mps=1.05, penalty_m=1.0)
    add_bi("ns_czf_ramp", "ns_gate_approach", "创智坊入口广场", speed_mps=1.0)

    # Storefront entrance spurs
    add_bi("ns_lele", "poi_lele", "乐乐茶入口通道", speed_mps=0.9)
    add_bi("ns_sbux", "poi_sbux", "星巴克入口通道", speed_mps=0.9)
    add_bi("ns_west", "poi_bookstore", "光华书店入口通道", speed_mps=0.9)

    # Chuangzhifang gate portal -> #2 Smart Delivery Locker
    add_bi("ns_gate_approach", "czf_portal_in", "创智坊门禁通道", walk_type="12", assistant_action="通过园区门禁", speed_mps=0.8)
    add_bi("czf_portal_in", "czf_courtyard_e", "创智坊内部步道", speed_mps=1.0)
    add_bi("czf_courtyard_e", "czf_locker_turn", "创智坊交付区", speed_mps=0.9)
    add_bi("czf_locker_turn", "czf_locker_2", "创智坊交付区", speed_mps=0.8)

    pois = [
        GraphPOI(
            poi_id="B0FFDXRD01",
            name="乐乐茶(大学路店)",
            aliases=("乐乐茶", "lelecha", "奶茶店"),
            address="上海市杨浦区大学路76号",
            xy=(76.0, 10.40),
            z_m=0.14,
            type_name="餐饮服务;饮品店;冷饮店",
            typecode="050500",
            nearest_node_id="poi_lele",
        ),
        GraphPOI(
            poi_id="B0FFDXRD02",
            name="创智坊2号智能交付柜",
            aliases=("2号交付柜", "2号智能柜", "智能交付柜", "创智坊交付柜", "locker"),
            address="上海市杨浦区大学路创智坊东区2号柜",
            xy=(160.20, 8.00),
            z_m=0.14,
            type_name="生活服务;物流速递;智能快递柜",
            typecode="070501",
            nearest_node_id="czf_locker_2",
        ),
        GraphPOI(
            poi_id="B0FFDXRD03",
            name="创智坊门禁",
            aliases=("创智坊东门", "创智坊入口", "门禁"),
            address="上海市杨浦区大学路创智坊南入口",
            xy=(152.80, 9.30),
            z_m=0.14,
            type_name="通行设施;建筑物门;小区门",
            typecode="991400",
            nearest_node_id="ns_gate_approach",
        ),
        GraphPOI(
            poi_id="B0FFDXRD04",
            name="星巴克(大学路店)",
            aliases=("星巴克", "starbucks", "咖啡店"),
            address="上海市杨浦区大学路100号",
            xy=(100.0, 10.40),
            z_m=0.14,
            type_name="餐饮服务;咖啡厅;星巴克咖啡",
            typecode="050501",
            nearest_node_id="poi_sbux",
        ),
        GraphPOI(
            poi_id="B0FFDXRD05",
            name="复旦光华书店",
            aliases=("书店", "光华书店"),
            address="上海市杨浦区大学路16号",
            xy=(16.0, 10.40),
            z_m=0.14,
            type_name="购物服务;文化用品店;书店",
            typecode="061100",
            nearest_node_id="poi_bookstore",
        ),
    ]
    return DaxueRdRoadGraph(nodes=nodes, edges=edges, pois=pois, georef=georef)
