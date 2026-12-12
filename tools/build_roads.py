#!/usr/bin/env python3
"""OpenStreetMap から車が通れる道路を取得し、回収カーの経路探索用の道路網 roads.js を生成する。

使い方（リポジトリのルートで）:
    python3 tools/build_roads.py            # Overpass API から取得して roads.js を書き出す
    python3 tools/build_roads.py --cache    # 前回取得した tools/.osm_cache.json を使う

座標変換の定数 GEO / MLAT / MLNG / M は index.html と一致させること。
道路データ: © OpenStreetMap contributors（ODbL）
"""
from __future__ import annotations

import argparse
import gzip
import http.client
import json
import math
import sys
import urllib.parse
import urllib.request
from collections import defaultdict
from pathlib import Path

# --- index.html と同じ座標系（北西角を原点、1単位 = 1.5m） ---
GEO = {"lat0": 35.0068, "lng0": 135.7655, "lat1": 34.9925, "lng1": 135.7835}
M = 1.5
MLAT = 110950
MLNG = 111320 * math.cos(35 * math.pi / 180)

OVERPASS_URL = "https://overpass-api.de/api/interpreter"
# 車が通れる道路だけ。歩道・階段・歩行者専用道は含めない
DRIVABLE = "primary|primary_link|secondary|secondary_link|tertiary|tertiary_link|unclassified|residential|living_street|service"
NO_ACCESS = "^(no|private)$"

ROOT = Path(__file__).resolve().parent.parent
CACHE = Path(__file__).resolve().parent / ".osm_cache.json"
OUT = ROOT / "roads.js"


def to_world(lat: float, lng: float) -> tuple[float, float]:
    return ((lng - GEO["lng0"]) * MLNG / M, (GEO["lat0"] - lat) * MLAT / M)


def inside(lat: float, lng: float) -> bool:
    return GEO["lat1"] <= lat <= GEO["lat0"] and GEO["lng0"] <= lng <= GEO["lng1"]


def fetch_osm() -> dict:
    bbox = f'{GEO["lat1"]},{GEO["lng0"]},{GEO["lat0"]},{GEO["lng1"]}'
    query = (
        "[out:json][timeout:90];"
        f'way["highway"~"^({DRIVABLE})$"]'
        f'["access"!~"{NO_ACCESS}"]["vehicle"!~"{NO_ACCESS}"]'
        f'["motor_vehicle"!~"{NO_ACCESS}"]["motorcar"!~"{NO_ACCESS}"]'
        f'["area"!="yes"]({bbox});'
        "out body;>;out skel qt;"
    )
    req = urllib.request.Request(
        OVERPASS_URL,
        data=urllib.parse.urlencode({"data": query}).encode(),
        headers={"User-Agent": "road-graph-builder/1.0", "Accept-Encoding": "gzip"},
    )
    last: Exception | None = None
    for _ in range(3):  # 公開サーバーは途中で切れることがあるので数回試す
        try:
            with urllib.request.urlopen(req, timeout=120) as res:
                raw = res.read()
                if res.headers.get("Content-Encoding") == "gzip":
                    raw = gzip.decompress(raw)
                return json.loads(raw)
        except (OSError, http.client.HTTPException, json.JSONDecodeError) as e:
            last = e
    sys.exit(f"Overpass API からの取得に失敗しました: {last!r}")


def oneway_dir(tags: dict) -> int:
    """1: 描画順のみ通行可, -1: 逆順のみ, 0: 双方向"""
    v = tags.get("oneway", "")
    if v in ("yes", "1", "true"):
        return 1
    if v == "-1":
        return -1
    if tags.get("junction") in ("roundabout", "circular") and v != "no":
        return 1
    return 0


def build(osm: dict) -> dict:
    coords = {e["id"]: (e["lat"], e["lon"]) for e in osm["elements"] if e["type"] == "node"}
    ways = [e for e in osm["elements"] if e["type"] == "way"]

    # 範囲外のノードで道を切り、範囲内の連続部分だけを残す
    runs: list[tuple[list[int], int]] = []
    for w in ways:
        d = oneway_dir(w.get("tags", {}))
        cur: list[int] = []
        for nid in w["nodes"]:
            if nid in coords and inside(*coords[nid]):
                cur.append(nid)
            else:
                if len(cur) >= 2:
                    runs.append((cur, d))
                cur = []
        if len(cur) >= 2:
            runs.append((cur, d))

    # 分岐点（複数の道で使われる点）と道の端点をグラフの頂点にする
    use = defaultdict(int)
    for nodes, _ in runs:
        for nid in nodes:
            use[nid] += 1
    vertex = set()
    for nodes, _ in runs:
        vertex.add(nodes[0])
        vertex.add(nodes[-1])
        vertex.update(n for n in nodes if use[n] >= 2)

    # 頂点間を1本の辺にする（途中の点は形状として保持）
    edges: list[tuple[int, int, int, list[int]]] = []
    for nodes, d in runs:
        start = 0
        for i in range(1, len(nodes)):
            if nodes[i] in vertex:
                seg = nodes[start : i + 1]
                if seg[0] != seg[-1]:
                    edges.append((seg[0], seg[-1], d, seg[1:-1]))
                start = i

    # 一方通行で出られなくなる部分を除くため、最大の強連結成分だけを残す
    out_adj = defaultdict(list)
    in_adj = defaultdict(list)
    for a, b, d, _ in edges:
        if d >= 0:
            out_adj[a].append(b)
            in_adj[b].append(a)
        if d <= 0:
            out_adj[b].append(a)
            in_adj[a].append(b)
    scc = largest_scc(vertex, out_adj, in_adj)
    edges = [e for e in edges if e[0] in scc and e[1] in scc]

    # 出力用に番号を振り直し、座標をシミュレーション座標（小数1桁）に変換
    index: dict[int, int] = {}
    nodes_out: list[float] = []
    for a, b, _, _ in edges:
        for nid in (a, b):
            if nid not in index:
                index[nid] = len(index)
                x, y = to_world(*coords[nid])
                nodes_out += [round(x, 1), round(y, 1)]

    edges_out = []
    for a, b, d, mid in edges:
        if d == -1:  # 逆向き一方通行は向きを揃えて「a→b のみ」にする
            a, b, mid = b, a, mid[::-1]
        pts: list[float] = []
        for nid in mid:
            x, y = to_world(*coords[nid])
            pts += [round(x, 1), round(y, 1)]
        edges_out.append([index[a], index[b], 1 if d else 0, pts])

    return {"n": nodes_out, "e": edges_out}


def largest_scc(vertex: set, out_adj: dict, in_adj: dict) -> set:
    """Kosaraju 法（再帰なし）で最大の強連結成分を求める"""
    order: list[int] = []
    seen: set = set()
    for s in vertex:
        if s in seen:
            continue
        seen.add(s)
        stack = [(s, iter(out_adj[s]))]
        while stack:
            v, it = stack[-1]
            nxt = next((w for w in it if w not in seen), None)
            if nxt is None:
                order.append(v)
                stack.pop()
            else:
                seen.add(nxt)
                stack.append((nxt, iter(out_adj[nxt])))
    comp: dict[int, int] = {}
    best, best_size, c = -1, 0, 0
    for s in reversed(order):
        if s in comp:
            continue
        size, stack = 0, [s]
        comp[s] = c
        while stack:
            v = stack.pop()
            size += 1
            for w in in_adj[v]:
                if w not in comp:
                    comp[w] = c
                    stack.append(w)
        if size > best_size:
            best, best_size = c, size
        c += 1
    return {v for v, k in comp.items() if k == best}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cache", action="store_true", help="tools/.osm_cache.json を使い、取得しない")
    args = ap.parse_args()

    if args.cache:
        if not CACHE.exists():
            sys.exit(f"キャッシュがありません: {CACHE}")
        osm = json.loads(CACHE.read_text())
    else:
        osm = fetch_osm()
        CACHE.write_text(json.dumps(osm))

    g = build(osm)
    body = json.dumps(g, separators=(",", ":"))
    OUT.write_text(
        "// 自動生成ファイル: python3 tools/build_roads.py で再生成する。手で編集しない\n"
        "// 道路データ © OpenStreetMap contributors（ODbL 1.0 https://opendatacommons.org/licenses/odbl/）\n"
        "// n: 頂点座標 [x0,y0,x1,y1,...]（1単位=1.5m）, e: [始点, 終点, 一方通行(1=始点→終点のみ), 途中の形状点]\n"
        f"const ROADS={body};\n"
    )
    print(f"{OUT.name}: 頂点 {len(g['n']) // 2}, 辺 {len(g['e'])}, {OUT.stat().st_size / 1024:.1f} KiB")


if __name__ == "__main__":
    main()
