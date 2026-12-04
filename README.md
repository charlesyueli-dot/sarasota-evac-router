# Sarasota evacuation router (STEM Fair project)

A 9th-grade Sarasota County STEM Fair project. Compares a shortest-distance route with a
queue-aware route for leaving hurricane evacuation Zone C (Levels A-C) in western Sarasota,
using a SUMO traffic simulation. **Not an emergency service** - in a real evacuation, follow
Sarasota County Emergency Management and law enforcement.

This repository runs the route finder as an MCP connector for Claude (on Render).
Traffic levels available online: 1x, 2x, 4x, 5x, 6x (precomputed snapshots at 40 minutes).

Credits
- Code: MIT License, (c) 2026 Sam Li
- Road network: (c) OpenStreetMap contributors, available under the Open Database License (ODbL)
- Evacuation levels: Sarasota County Emergency Management
- Traffic counts: Florida Department of Transportation
- Address search: OpenStreetMap Nominatim
