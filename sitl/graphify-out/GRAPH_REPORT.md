# Graph Report - sitl  (2026-10-31)

## Corpus Check
- 11 files · ~5,536 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 1 file(s) not represented in the graph (top: .parm 1)

## Summary
- 87 nodes · 151 edges · 9 communities (4 shown, 5 thin omitted)
- Extraction: 99% EXTRACTED · 1% INFERRED · 0% AMBIGUOUS · INFERRED: 1 edges (avg confidence: 0.95)
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- scenarios.py
- common.py
- Bridge
- run.py
- math
- NoneRig
- front_along
- deploy.sh
- GATES.md

## God Nodes (most connected - your core abstractions)
1. `main()` - 18 edges
2. `Bridge` - 10 edges
3. `episode()` - 7 edges
4. `verify()` - 7 edges
5. `finish()` - 6 edges
6. `deploy()` - 5 edges
7. `guest()` - 5 edges
8. `NoneRig` - 5 edges
9. `front_along()` - 5 edges
10. `poly_dist()` - 5 edges

## Surprising Connections (you probably didn't know these)
- `sitl/ - ArduPilot Rover SITL drives the CARLA kart (leaf S)` --references--> `verify()`  [INFERRED]
  README.md → scenarios.py
- `main()` --calls--> `Bridge`  [EXTRACTED]
  run.py → bridge.py

## Import Cycles
- None detected.

## Communities (9 total, 5 thin omitted)

### Community 0 - "scenarios.py"
Cohesion: 0.13
Nodes (11): sitl/ - ArduPilot Rover SITL drives the CARLA kart (leaf S), box(), _cross(), footprint(), _inside(), lane_frame(), lane_point(), poly_dist() (+3 more)

### Community 1 - "common.py"
Cohesion: 0.22
Nodes (4): deploy(), episode(), finish(), guest()

### Community 3 - "run.py"
Cohesion: 0.26
Nodes (3): log(), main(), make_rig()

### Community 4 - "math"
Cohesion: 0.33
Nodes (3): ray_sectors(), to_latlon_e7(), wall_poly()

## Knowledge Gaps
- **5 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Bridge` connect `Bridge` to `run.py`?**
  _High betweenness centrality (0.202) - this node is a cross-community bridge._
- **Should `scenarios.py` be split into smaller, more focused modules?**
  _Cohesion score 0.12857142857142856 - nodes in this community are weakly interconnected._
- **Why does `main()` connect `run.py` to `common.py`, `Bridge`, `math`, `front_along`?**
  _High betweenness centrality (0.114) - this node is a cross-community bridge._
- **Should `Bridge` be split into smaller, more focused modules?**
  _Cohesion score 0.14705882352941177 - nodes in this community are weakly interconnected._
- **Why does `verify()` connect `scenarios.py` to `math`?**
  _High betweenness centrality (0.071) - this node is a cross-community bridge._